"""Simulator entry point: connects the model loader, the MuJoCo physics and the GUI.

Run:  python src/core.py [path/to/model.xml]
"""

from __future__ import annotations

import os
import sys

# Offscreen rendering backend; must be chosen before mujoco is imported.
# CGL on macOS avoids a second GLFW instance next to Dear PyGui's.
if sys.platform == "darwin":
    os.environ.setdefault("MUJOCO_GL", "cgl")
elif sys.platform == "linux":
    # Dear PyGui uses X11, including XWayland on a Wayland desktop.
    os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")

import time
from collections import deque
from pathlib import Path

import mujoco
import numpy as np

from gui import GuiCallbacks, SimulatorGUI
from ik_controller import IKController
from model_loader import LoadedModel, ModelLoader
from recorder import Player, Waypoint

PROJECT_ROOT = Path(__file__).resolve().parent.parent
MODEL_DIR = PROJECT_ROOT / "model"
RENDER_SIZE = (800, 600)  # width, height
MAX_STEP_WALL_TIME = 0.05  # s; caps catch-up stepping after a slow frame
TRAIL_MAX_POINTS = 1000  # oldest trail points are dropped beyond this
TRAIL_MIN_STEP = 0.002  # m; a new trail point is added after the EE moves this far
IK_RANGE_SCALE = 0.75  # IK position sliders span EE position +/- this * model extent

_DRAG_ACTIONS = {
    "move": mujoco.mjtMouse.mjMOUSE_MOVE_V,  # in the plane facing the camera
    "move_h": mujoco.mjtMouse.mjMOUSE_MOVE_H,  # in the horizontal plane
    "rotate": mujoco.mjtMouse.mjMOUSE_ROTATE_V,
}

_CAMERA_ACTIONS = {
    "rotate": mujoco.mjtMouse.mjMOUSE_ROTATE_V,
    "pan": mujoco.mjtMouse.mjMOUSE_MOVE_V,
    "zoom": mujoco.mjtMouse.mjMOUSE_ZOOM,
}


class SimulatorCore:
    def __init__(self):
        self.loader = ModelLoader()
        self.gui = SimulatorGUI(
            GuiCallbacks(
                on_load=self.load_model,
                on_run=self.run_sim,
                on_pause=self.pause_sim,
                on_reset=self.reset,
                on_exit=self.exit,
                on_joint_change=self.set_joint_target,
                on_camera=self.move_camera,
                on_view_press=self.grab_in_view,
                on_view_drag=self.drag_in_view,
                on_view_release=self.release_in_view,
                on_mode_toggle=self.toggle_mode,
                on_ik_frame=self.set_ik_frame,
                on_ik_orientation=self.set_ik_orientation,
                on_ik_target=self.set_ik_target,
                on_ik_snap=self.snap_ik_target,
                on_rec=self.record_waypoint,
                on_play=self.toggle_play,
                on_wp_delete=self.delete_waypoint,
                on_wp_clear=self.clear_waypoints,
                on_trail_toggle=self.toggle_trail,
                on_trail_clear=self.clear_trail,
            ),
            render_size=RENDER_SIZE,
            model_dir=MODEL_DIR,
        )
        self.sim: LoadedModel | None = None
        self.renderer: mujoco.Renderer | None = None
        self.camera = mujoco.MjvCamera()
        self.vis_option = mujoco.MjvOption()
        self._perturb: mujoco.MjvPerturb | None = None  # set while the robot is being dragged
        self.targets: list[float] = []  # one per joint in self.sim.joints
        self.running = False
        self._last_tick = time.perf_counter()
        self._sim_target = 0.0  # sim time the stepping loop is catching up to
        self._pending_load: str | None = None
        self._load_announced = False  # "Loading" status has been drawn once
        self._message = ""  # extra status line, e.g. the last load error
        self.ik: IKController | None = None
        self.ik_mode = False  # True: joint targets come from the IK, not the sliders
        self.waypoints: list[Waypoint] = []
        self.player: Player | None = None  # set while a recording plays back
        self._play_start = 0.0
        self._play_index = -1
        self.show_trail = False
        self.trail: deque[np.ndarray] = deque(maxlen=TRAIL_MAX_POINTS)  # EE positions, world frame

    # ---------- GUI actions ----------

    def load_model(self, path: str) -> None:
        """Queue a model load for the next tick, so the "Loading" status is
        drawn before the load blocks the loop."""
        self._pending_load = path
        self._load_announced = False
        self.running = False
        self.gui.set_status(f"Loading {Path(path).name} ...")

    def _load_now(self, path: str) -> None:
        try:
            sim = self.loader.load(path)
        except Exception as exc:  # show load errors in the GUI instead of crashing
            self._message = f"Failed to load {Path(path).name}:\n{exc}"
            self.gui.set_status(self._message)
            return
        self._message = ""

        self.running = False
        if self.renderer is not None:
            self.renderer.close()
        w, h = RENDER_SIZE
        vis = sim.model.vis.global_
        vis.offwidth, vis.offheight = max(vis.offwidth, w), max(vis.offheight, h)
        self.renderer = mujoco.Renderer(sim.model, height=h, width=w)
        mujoco.mjv_defaultFreeCamera(sim.model, self.camera)

        self.sim = sim
        self.ik_mode = False
        self._perturb = None
        self.player = None
        self.waypoints = []  # recorded joint positions only fit the model they came from
        self.trail.clear()
        self.gui.set_mode(False)
        self.gui.set_playing(False)
        self.gui.set_joints(sim.joints)
        self.gui.set_waypoints(self.waypoints)
        self._setup_ik()
        self.reset()

    def _setup_ik(self) -> None:
        try:
            self.ik = IKController(self.sim.model, self.sim.joints)
        except Exception as exc:  # IK is optional; joint mode still works
            self.ik = None
            self._message = f"IK unavailable: {exc}"
        if self.ik is None or self.ik.frame is None:
            self.ik = None
            self.gui.set_ik_frames([], None)
            return
        self.gui.set_ik_frames([f.label for f in self.ik.frames], self.ik.frame.label)
        self.gui.set_ik_orientation(self.ik.track_orientation)

    def run_sim(self) -> None:
        if self.sim is not None:
            self.running = True
            self._last_tick = time.perf_counter()
            self._sim_target = self.sim.data.time

    def pause_sim(self) -> None:
        self.running = False

    def reset(self) -> None:
        if self.sim is None:
            return
        if self.player is not None:
            self.stop_playback("Stopped by Reset.")
        m, d = self.sim.model, self.sim.data
        if m.nkey > 0:
            mujoco.mj_resetDataKeyframe(m, d, 0)
        else:
            mujoco.mj_resetData(m, d)
        self.targets = []
        for j in self.sim.joints:
            lo, hi = j.range
            self.targets.append(min(max(float(d.qpos[j.qpos_adr]), lo), hi))
        self._apply_targets(set_actuated_qpos=True)
        mujoco.mj_forward(m, d)
        self._sim_target = d.time
        self.gui.set_joint_values(self.targets)
        if self.ik_mode:
            self.snap_ik_target()

    def exit(self) -> None:
        self.gui.stop()

    def set_joint_target(self, index: int, value: float) -> None:
        if self.sim is None or self.ik_mode or self.player is not None:
            return
        self.targets[index] = value
        if not self.running:
            # While paused, move the robot so the change is visible right away.
            self._apply_targets(set_actuated_qpos=True)
            mujoco.mj_forward(self.sim.model, self.sim.data)

    def move_camera(self, action: str, dx: float, dy: float) -> None:
        if self.sim is None:
            return
        h = RENDER_SIZE[1]
        mujoco.mjv_moveCamera(self.sim.model, _CAMERA_ACTIONS[action], dx / h, dy / h, self.camera)

    # ---------- end-effector trail ----------

    def toggle_trail(self) -> None:
        if self.sim is None:
            return
        if not self.show_trail and self.ik is None:
            self._message = "The trail needs an end-effector (a body or site moved by the joints)."
            return
        if self._message.startswith("The trail needs"):
            self._message = ""
        self.show_trail = not self.show_trail
        self.gui.set_trail(self.show_trail)

    def clear_trail(self) -> None:
        self.trail.clear()

    def _update_trail(self) -> None:
        """Add the end-effector's actual position when it has moved far enough.
        Covers every way the robot moves: sliders, IK, dragging and playback."""
        pos = self.ik.frame_world_pos(self.sim.data, self.ik.frame)
        if not self.trail or np.linalg.norm(pos - self.trail[-1]) >= TRAIL_MIN_STEP:
            self.trail.append(pos)

    def _draw_trail(self) -> None:
        """Draw the trail as connected lines, older segments fainter."""
        scene = self.renderer.scene
        n = len(self.trail) - 1
        start = max(0, n - (scene.maxgeom - scene.ngeom - 8))  # leave room for the IK marker
        points = list(self.trail)
        for i in range(start, n):
            g = scene.geoms[scene.ngeom]
            alpha = 0.15 + 0.85 * (i + 1) / n
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_LINE, np.zeros(3), np.zeros(3),
                                np.eye(3).ravel(), np.array([1.0, 0.6, 0.0, alpha], dtype=np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_LINE, 3.0, points[i], points[i + 1])
            scene.ngeom += 1

    # ---------- record / play ----------

    def record_waypoint(self) -> None:
        """Store the current joint targets and the end-effector pose they give."""
        if self.sim is None or self.player is not None:
            return
        joints = tuple(float(v) for v in self.targets)
        if self.ik is not None:
            pos, rpy = self.ik.pose_for_joints(self.sim.data.qpos, joints)
            wp = Waypoint(joints, self.ik.frame.label, tuple(pos.tolist()), tuple(rpy.tolist()))
        else:
            wp = Waypoint(joints)
        self.waypoints.append(wp)
        self.gui.set_waypoints(self.waypoints)
        self.gui.highlight_waypoint(len(self.waypoints) - 1)

    def delete_waypoint(self, index: int) -> None:
        if self.player is None and 0 <= index < len(self.waypoints):
            del self.waypoints[index]
            self.gui.set_waypoints(self.waypoints)

    def clear_waypoints(self) -> None:
        if self.player is None:
            self.waypoints = []
            self.gui.set_waypoints(self.waypoints)

    def toggle_play(self, move_time: float, loop: bool) -> None:
        """Play button: start playback from the current pose, or stop it."""
        if self.sim is None:
            return
        if self.player is not None:
            self.stop_playback("Stopped.")
            return
        if not self.waypoints:
            self.gui.set_playing(False, "Record at least one waypoint first.")
            return
        self.player = Player(self.targets, self.waypoints, move_time, loop)
        self._play_start = time.perf_counter()
        self._play_index = -1
        self.gui.set_playing(True)

    def stop_playback(self, text: str) -> None:
        self.player = None
        self.gui.set_playing(False, text)
        if self.ik_mode:
            self.snap_ik_target(from_targets=True)  # continue IK from the last played pose

    def _update_playback(self) -> None:
        q, index, done = self.player.sample(time.perf_counter() - self._play_start)
        self.targets = [float(v) for v in q]
        if not self.running:
            self._apply_targets(set_actuated_qpos=True)
            mujoco.mj_forward(self.sim.model, self.sim.data)
        self.gui.set_joint_values(self.targets)
        if index != self._play_index:
            self._play_index = index
            self.gui.highlight_waypoint(index)
            loop = "  (loop)" if self.player.loop else ""
            self.gui.set_playing(True, f"Playing: moving to #{index + 1} of {len(self.waypoints)}{loop}")
        if done:
            self.stop_playback(f"Finished: played {len(self.waypoints)} waypoint(s).")

    # ---------- dragging the robot in the 3D view ----------

    def grab_in_view(self, button: str, relx: float, rely: float) -> bool:
        """Mouse press on the view. If it hits a body the IK can move, make that
        body the end-effector (entering IK mode if needed) and start a drag."""
        if self.sim is None or self.renderer is None or self.ik is None or self.player is not None:
            return False
        m, d = self.sim.model, self.sim.data
        w, h = RENDER_SIZE
        selpnt = np.zeros(3)
        geomid, flexid, skinid = (np.full(1, -1, dtype=np.int32) for _ in range(3))
        body = mujoco.mjv_select(m, d, self.vis_option, w / h, relx, rely,
                                 self.renderer.scene, selpnt, geomid, flexid, skinid)
        frame = self.ik.frame_for_body(body) if body > 0 else None
        if frame is None:  # background, floor or a fixed part: camera drag
            return False

        if not self.ik_mode:
            self.ik_mode = True
            self.gui.set_mode(True)
        if frame != self.ik.frame:
            self.ik.set_frame(frame)
            self.trail.clear()
            self.gui.set_ik_frames([f.label for f in self.ik.frames], frame.label)
            self.gui.set_ik_orientation(self.ik.track_orientation)
        self.snap_ik_target()

        pert = mujoco.MjvPerturb()
        pert.select = body
        pert.refselpos[:] = selpnt
        mujoco.mjv_initPerturb(m, d, self.renderer.scene, pert)  # sets the drag scale
        pos, quat, _ = self.ik.target_pose()
        pert.refpos[:] = pos
        pert.refquat[:] = quat
        self._perturb = pert
        return True

    def drag_in_view(self, action: str, dx: float, dy: float) -> None:
        if self._perturb is None or self.ik is None:
            return
        if action == "rotate" and not self.ik.track_orientation:
            return
        h = RENDER_SIZE[1]
        mujoco.mjv_movePerturb(self.sim.model, self.sim.data, _DRAG_ACTIONS[action],
                               dx / h, dy / h, self.renderer.scene, self._perturb)
        self.ik.set_target_quat(self._perturb.refpos, self._perturb.refquat)
        pos, _, rpy = self.ik.target_pose()
        self.gui.set_ik_target(pos, rpy)

    def release_in_view(self) -> None:
        self._perturb = None

    # ---------- IK mode ----------

    def toggle_mode(self) -> None:
        if self.sim is None:
            return
        if not self.ik_mode and self.ik is None:
            self._message = "IK mode needs a body or site moved by hinge/slide joints."
            return
        if self._message.startswith("IK mode needs"):
            self._message = ""
        self.ik_mode = not self.ik_mode
        self.gui.set_mode(self.ik_mode)
        if self.ik_mode:
            self.snap_ik_target()

    def snap_ik_target(self, from_targets: bool = False) -> None:
        """Restart the IK with the target on the end-effector.

        Starts from the robot's actual pose, or with from_targets from the
        commanded joint targets (while physics runs, the robot lags behind
        them, and snapping to the lagging pose would make it stop short).
        """
        if self.ik is None:
            return
        qpos = self.sim.data.qpos.copy()
        if from_targets:
            for j, v in zip(self.sim.joints, self.targets):
                qpos[j.qpos_adr] = v
        self.ik.sync_from(qpos)
        pos, rpy = self.ik.set_target_to_current()
        reach = IK_RANGE_SCALE * self.sim.model.stat.extent
        self.gui.set_ik_target(pos, rpy, [(p - reach, p + reach) for p in pos])

    def set_ik_frame(self, label: str) -> None:
        frame = next((f for f in self.ik.frames if f.label == label), None) if self.ik else None
        if frame is not None:
            self.ik.set_frame(frame)
            self.trail.clear()
            self.gui.set_ik_orientation(self.ik.track_orientation)
            self.snap_ik_target()

    def set_ik_orientation(self, enabled: bool) -> None:
        if self.ik is None:
            return
        self.ik.set_track_orientation(enabled)
        self.gui.set_ik_orientation(enabled)
        if enabled:
            # Start from the current hand orientation, keeping the target position.
            pos, _ = self.ik.target_matrix()
            _, rpy = self.ik.current_pose()
            self.ik.set_target(pos, rpy)
            self.gui.set_ik_target(pos, rpy)

    def set_ik_target(self, pos: list[float], rpy: list[float]) -> None:
        if self.ik is not None:
            self.ik.set_target(pos, rpy)

    def _update_ik(self) -> None:
        """Solve the IK and use its joint positions as the joint targets."""
        q, pos_err, ori_err = self.ik.solve(self.sim.data.qpos)
        for i, (j, v) in enumerate(zip(self.sim.joints, q)):
            self.targets[i] = min(max(v, j.range[0]), j.range[1]) if j.limited else v
        if not self.running:
            self._apply_targets(set_actuated_qpos=True)
            mujoco.mj_forward(self.sim.model, self.sim.data)
        self.gui.set_joint_values(self.targets)
        text = f"err {pos_err * 1000:.1f} mm"
        if self.ik.track_orientation:
            text += f", {np.degrees(ori_err):.1f} deg"
        if pos_err > 0.005 or (self.ik.track_orientation and ori_err > 0.05):
            text += "  (out of reach?)"
        self.gui.set_ik_status(text)

    def _draw_ik_marker(self) -> None:
        """Draw the IK target as a sphere with RGB axes into the rendered scene."""
        scene = self.renderer.scene
        if scene.ngeom + 4 > scene.maxgeom:
            return
        pos, rot = self.ik.target_matrix()
        size = 0.03 * self.sim.model.stat.extent
        g = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([size * 0.4, 0, 0]),
                            pos, np.eye(3).ravel(), np.array([1, 0.2, 0.8, 0.6], dtype=np.float32))
        scene.ngeom += 1
        if not self.ik.track_orientation:
            return
        for axis, rgba in enumerate(([1, 0, 0, 1], [0, 1, 0, 1], [0, 0, 1, 1])):
            g = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                                np.eye(3).ravel(), np.array(rgba, dtype=np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, size * 0.08,
                                 pos, pos + rot[:, axis] * size * 3)
            scene.ngeom += 1

    # ---------- simulation ----------

    def _apply_targets(self, set_actuated_qpos: bool = False) -> None:
        """Push slider targets into MuJoCo.

        Joints with a position actuator get the target as ctrl, so physics drives
        them. Joints without one are set directly (qpos, zero velocity).
        """
        d = self.sim.data
        for j, target in zip(self.sim.joints, self.targets):
            if j.actuated:
                d.ctrl[j.actuator_id] = target
                if not set_actuated_qpos:
                    continue
            d.qpos[j.qpos_adr] = target
            d.qvel[j.dof_adr] = 0.0

    def _step(self) -> None:
        """Advance simulated time to keep pace with wall-clock time.

        The target accumulates separately from data.time so the partial step
        overshoot of one frame is paid back in the next instead of adding up.
        """
        now = time.perf_counter()
        self._sim_target += min(now - self._last_tick, MAX_STEP_WALL_TIME)
        self._last_tick = now
        m, d = self.sim.model, self.sim.data
        while d.time < self._sim_target:
            self._apply_targets()
            mujoco.mj_step(m, d)

    def tick(self) -> None:
        if self._pending_load is not None:
            if not self._load_announced:
                # Skip this tick so one frame shows the "Loading" status.
                self._load_announced = True
                return
            path, self._pending_load = self._pending_load, None
            self._load_now(path)
        if self.sim is None:
            return
        if self.player is not None:
            self._update_playback()
        elif self.ik_mode:
            self._update_ik()
        if self.running:
            self._step()
        if self.show_trail and self.ik is not None:
            self._update_trail()
        self.renderer.update_scene(self.sim.data, camera=self.camera, scene_option=self.vis_option)
        if self.show_trail and self.ik is not None:
            self._draw_trail()
        if self.ik_mode and self.player is None:
            self._draw_ik_marker()
        self.gui.update_frame(self.renderer.render())
        state = "running" if self.running else "paused"
        mode = "IK" if self.ik_mode else "joint"
        self.gui.set_status(
            f"Model: {self.sim.path.name}\n"
            f"State: {state}   Mode: {mode}   t = {self.sim.data.time:.3f} s\n"
            f"Joints: {len(self.sim.joints)}   Actuators: {self.sim.model.nu}"
            + (f"\n\n{self._message}" if self._message else "")
        )

    def run(self, initial_model: str | None = None) -> None:
        self.gui.build()
        if initial_model:
            self.load_model(initial_model)
        try:
            while self.gui.is_running():
                self.tick()
                self.gui.render_frame()
        finally:
            if self.renderer is not None:
                self.renderer.close()
            self.gui.shutdown()


def main() -> None:
    SimulatorCore().run(sys.argv[1] if len(sys.argv) > 1 else None)


if __name__ == "__main__":
    main()
