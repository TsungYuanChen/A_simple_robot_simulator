"""End-effector inverse kinematics with mink.

This module only knows about MuJoCo and mink; it has no GUI code. It keeps
its own mink.Configuration (a copy of the robot's pose), moves that copy
toward the end-effector target each solve, and hands back joint positions
that the core uses as joint targets.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

import mink
import mujoco
import numpy as np

from model_loader import JointInfo

SOLVER = "daqp"
IK_DT = 0.01  # integration step for one IK iteration (s)
MAX_ITERS_PER_SOLVE = 10
POS_TOL = 1e-4  # m
ORI_TOL = 1e-3  # rad

# Name hints for picking a default end-effector, best first.
_EE_HINTS = ("end_effector", "endeffector", "eef", "ee", "tcp", "attachment", "tool",
             "pinch", "grip", "gripper", "flange", "hand", "wrist")


@dataclass(frozen=True)
class EEFrame:
    label: str  # shown in the GUI, e.g. "site: attachment_site"
    name: str
    frame_type: str  # "site" or "body"


class IKController:
    def __init__(self, model: mujoco.MjModel, joints: list[JointInfo]):
        self.model = model
        self.joints = joints
        self.config = mink.Configuration(model)
        self.frames = _candidate_frames(model, joints)
        self.limits = [mink.ConfigurationLimit(model)]
        # Weak pull toward the starting pose to settle redundant joints; at 1e-2
        # it already biases the end-effector away from its target.
        self.posture = mink.PostureTask(model, cost=1e-3)

        # Freeze every DOF the GUI cannot drive (free/ball joints, e.g. a
        # floating base), so the IK only moves the joints we can command.
        controllable = {j.dof_adr for j in joints}
        frozen = [i for i in range(model.nv) if i not in controllable]
        self.constraints = [mink.DofFreezingTask(model, frozen)] if frozen else []
        self._uncontrolled_qpos = _uncontrolled_qpos(model, joints)

        self._fk_data = mujoco.MjData(model)  # scratch data for pose_for_joints()
        self.frame: EEFrame | None = None
        self.track_orientation = False
        self.task: mink.FrameTask | None = None
        self._target: mink.SE3 | None = None
        if self.frames:
            self.set_frame(self.default_frame())

    # ---------- setup ----------

    def default_frame(self) -> EEFrame:
        def score(f: EEFrame) -> tuple:
            tokens = re.split(r"[^a-z0-9]+", f.name.lower())
            for rank, hint in enumerate(_EE_HINTS):
                if hint in tokens or (len(hint) > 3 and hint in f.name.lower()):
                    return (0, rank, f.frame_type != "site")
            return (1, 0, f.frame_type != "site")

        hinted = min(self.frames, key=score)
        if score(hinted)[0] == 0:
            return hinted
        # No hint: the deepest moving body is usually the tip of the chain.
        bodies = [f for f in self.frames if f.frame_type == "body"]
        return max(bodies, key=lambda f: _body_depth(self.model, self.model.body(f.name).id))

    def set_frame(self, frame: EEFrame) -> None:
        self.frame = frame
        # A full 6-D pose needs at least 6 joints between the base and the frame;
        # with fewer, also asking for orientation drags the position off target.
        self.track_orientation = self.chain_dofs(frame) >= 6
        self._rebuild_task()
        self.set_target_to_current()

    def set_track_orientation(self, enabled: bool) -> None:
        self.track_orientation = enabled
        self._rebuild_task()

    def _rebuild_task(self) -> None:
        if self.frame is None:
            return
        self.task = mink.FrameTask(
            self.frame.name, self.frame.frame_type,
            position_cost=1.0,
            orientation_cost=1.0 if self.track_orientation else 0.0,
            lm_damping=1.0,  # keeps the solve calm when the target is out of reach
        )
        if self._target is not None:
            self.task.set_target(self._target)

    # ---------- pose ----------

    def sync_from(self, qpos: np.ndarray) -> None:
        """Restart the IK from the robot's actual pose."""
        self.config.update(np.array(qpos, copy=True))
        self.posture.set_target_from_configuration(self.config)

    def current_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """End-effector (position, roll-pitch-yaw) in the IK's pose, world frame."""
        pose = self.config.get_transform_frame_to_world(self.frame.name, self.frame.frame_type)
        return pose.translation().copy(), np.array(pose.rotation().as_rpy_radians())

    def set_target(self, pos, rpy) -> None:
        self._target = mink.SE3.from_rotation_and_translation(
            mink.SO3.from_rpy_radians(*rpy), np.asarray(pos, dtype=float)
        )
        if self.task is not None:
            self.task.set_target(self._target)

    def set_target_to_current(self) -> tuple[np.ndarray, np.ndarray]:
        pos, rpy = self.current_pose()
        self.set_target(pos, rpy)
        return pos, rpy

    def set_target_quat(self, pos, quat_wxyz) -> None:
        self._target = mink.SE3.from_rotation_and_translation(
            mink.SO3(wxyz=np.asarray(quat_wxyz, dtype=float)), np.asarray(pos, dtype=float)
        )
        if self.task is not None:
            self.task.set_target(self._target)

    def target_pose(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Target (position, quaternion wxyz, roll-pitch-yaw)."""
        rot = self._target.rotation()
        return self._target.translation().copy(), rot.wxyz.copy(), np.array(rot.as_rpy_radians())

    def frame_for_body(self, body_id: int) -> EEFrame | None:
        """End-effector frame to use when the user grabs this body in the 3D view.

        The current end-effector is kept when the grabbed body is part of the
        hand (the end-effector's body or below it, e.g. gripper fingers) or the
        link right before it (at most one joint in between, the wrist). Small
        tool frames are often hidden behind the wrist, so this lets the user
        grab them. Any other moving body becomes the end-effector itself.
        """
        if self.frame is not None:
            ee_body = self._frame_body(self.frame)
            if self._is_ancestor(ee_body, body_id):
                return self.frame
            if self._is_ancestor(body_id, ee_body) and self._joints_between(body_id, ee_body) <= 1:
                return self.frame
        return next((f for f in self.frames
                     if f.frame_type == "body" and self._frame_body(f) == body_id), None)

    def _is_ancestor(self, ancestor: int, body: int) -> bool:
        """True if `ancestor` is `body` or one of its parents."""
        while body > 0:
            if body == ancestor:
                return True
            body = int(self.model.body_parentid[body])
        return ancestor == body

    def _joints_between(self, upper: int, lower: int) -> int:
        """Controllable joints on the bodies below `upper`, down to and including `lower`."""
        path, b = set(), lower
        while b > 0 and b != upper:
            path.add(b)
            b = int(self.model.body_parentid[b])
        return sum(1 for j in self.joints if self.model.jnt_bodyid[j.joint_id] in path)

    def chain_dofs(self, frame: EEFrame) -> int:
        """Number of controllable joints that move this frame."""
        ancestors, b = set(), self._frame_body(frame)
        while b > 0:
            ancestors.add(b)
            b = int(self.model.body_parentid[b])
        return sum(1 for j in self.joints if self.model.jnt_bodyid[j.joint_id] in ancestors)

    def pose_for_joints(self, qpos: np.ndarray, joint_values) -> tuple[np.ndarray, np.ndarray]:
        """End-effector (position, roll-pitch-yaw) in world frame if the joints were at
        `joint_values` (other DOFs, e.g. a floating base, taken from `qpos`).
        Uses scratch data, so the simulation is not touched."""
        d = self._fk_data
        d.qpos[:] = qpos
        for j, v in zip(self.joints, joint_values):
            d.qpos[j.qpos_adr] = v
        mujoco.mj_kinematics(self.model, d)
        if self.frame.frame_type == "site":
            pos, mat = d.site(self.frame.name).xpos, d.site(self.frame.name).xmat
        else:
            pos, mat = d.body(self.frame.name).xpos, d.body(self.frame.name).xmat
        rpy = mink.SO3.from_matrix(mat.reshape(3, 3)).as_rpy_radians()
        return pos.copy(), np.array(rpy)

    def frame_world_pos(self, data: mujoco.MjData, frame: EEFrame) -> np.ndarray:
        """Position of a frame in the simulation (not the IK's own pose)."""
        if frame.frame_type == "site":
            return data.site(frame.name).xpos.copy()
        return data.body(frame.name).xpos.copy()

    def _frame_body(self, frame: EEFrame) -> int:
        if frame.frame_type == "site":
            return int(self.model.site_bodyid[self.model.site(frame.name).id])
        return int(self.model.body(frame.name).id)

    def target_matrix(self) -> tuple[np.ndarray, np.ndarray]:
        """Target (position, 3x3 rotation), for drawing a marker."""
        return self._target.translation(), self._target.rotation().as_matrix()

    # ---------- solve ----------

    def solve(self, sim_qpos: np.ndarray | None = None) -> tuple[list[float], float, float]:
        """Move the IK pose toward the target.

        sim_qpos: the simulation's qpos. DOFs the IK does not control (such as
        a floating base) are copied from it so the target stays in world frame.

        Returns (joint positions in self.joints order, position error in m,
        orientation error in rad).
        """
        if self.task is None:
            return [float(self.config.q[j.qpos_adr]) for j in self.joints], 0.0, 0.0
        if sim_qpos is not None and len(self._uncontrolled_qpos):
            q = self.config.q.copy()
            q[self._uncontrolled_qpos] = sim_qpos[self._uncontrolled_qpos]
            self.config.update(q)

        for _ in range(MAX_ITERS_PER_SOLVE):
            pos_err, ori_err = self._errors()
            if pos_err < POS_TOL and (not self.track_orientation or ori_err < ORI_TOL):
                break
            vel = mink.solve_ik(
                self.config, [self.task, self.posture], IK_DT, SOLVER,
                damping=1e-3, limits=self.limits, constraints=self.constraints or None,
            )
            self.config.integrate_inplace(vel, IK_DT)
        pos_err, ori_err = self._errors()
        return [float(self.config.q[j.qpos_adr]) for j in self.joints], pos_err, ori_err

    def _errors(self) -> tuple[float, float]:
        err = self.task.compute_error(self.config)
        return float(np.linalg.norm(err[:3])), float(np.linalg.norm(err[3:]))


def _candidate_frames(model: mujoco.MjModel, joints: list[JointInfo]) -> list[EEFrame]:
    """Named sites and bodies that the controllable joints can move."""
    moving = _bodies_moved_by(model, {j.joint_id for j in joints})
    frames = []
    for sid in range(model.nsite):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_SITE, sid)
        if name and model.site_bodyid[sid] in moving:
            frames.append(EEFrame(f"site: {name}", name, "site"))
    for bid in sorted(moving):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid)
        if name:
            frames.append(EEFrame(f"body: {name}", name, "body"))
    return frames


def _bodies_moved_by(model: mujoco.MjModel, joint_ids: set[int]) -> set[int]:
    moved = set()
    for bid in range(1, model.nbody):
        b = bid
        while b > 0:
            start, n = model.body_jntadr[b], model.body_jntnum[b]
            if any(start + k in joint_ids for k in range(n)):
                moved.add(bid)
                break
            b = model.body_parentid[b]
    return moved


def _body_depth(model: mujoco.MjModel, bid: int) -> int:
    depth = 0
    while bid > 0:
        bid = model.body_parentid[bid]
        depth += 1
    return depth


def _uncontrolled_qpos(model: mujoco.MjModel, joints: list[JointInfo]) -> np.ndarray:
    controlled = {j.qpos_adr for j in joints}
    return np.array([i for i in range(model.nq) if i not in controlled], dtype=int)
