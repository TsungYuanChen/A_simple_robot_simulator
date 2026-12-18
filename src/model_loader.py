"""Load a MuJoCo robot model and describe its controllable joints.

This module only knows about MuJoCo; it has no GUI code.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import mujoco

SUPPORTED_SUFFIXES = (".xml", ".urdf")

# Slider range used when a joint has no limits in the model.
DEFAULT_HINGE_RANGE = (-math.pi, math.pi)
DEFAULT_SLIDE_RANGE = (-1.0, 1.0)


@dataclass
class JointInfo:
    """One single-DOF joint (hinge or slide) that the GUI can control."""

    name: str
    joint_id: int
    kind: str  # "hinge" (rad) or "slide" (m)
    qpos_adr: int
    dof_adr: int
    range: tuple[float, float]
    limited: bool
    # Position actuator driving this joint, or -1. With an actuator the joint
    # is driven through physics (data.ctrl); without one it is set directly.
    actuator_id: int = -1

    @property
    def unit(self) -> str:
        return "rad" if self.kind == "hinge" else "m"

    @property
    def actuated(self) -> bool:
        return self.actuator_id >= 0


@dataclass
class LoadedModel:
    path: Path
    model: mujoco.MjModel
    data: mujoco.MjData
    joints: list[JointInfo]


class ModelLoader:
    """Loads MJCF (.xml) or URDF (.urdf) files into MuJoCo."""

    def load(self, path: str | Path) -> LoadedModel:
        path = Path(path).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Model file not found: {path}")
        if path.suffix.lower() not in SUPPORTED_SUFFIXES:
            raise ValueError(
                f"Unsupported model type '{path.suffix}', expected one of {SUPPORTED_SUFFIXES}"
            )

        model = mujoco.MjModel.from_xml_path(str(path))
        data = mujoco.MjData(model)
        if model.nkey > 0:
            mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)
        return LoadedModel(path=path, model=model, data=data, joints=self.joints_of(model))

    @staticmethod
    def joints_of(model: mujoco.MjModel) -> list[JointInfo]:
        """Hinge and slide joints, in model order. Free and ball joints are skipped
        because they are multi-DOF and cannot be driven by a single slider."""
        position_actuators = _position_actuators_by_joint(model)
        joints = []
        for jid in range(model.njnt):
            jtype = model.jnt_type[jid]
            if jtype == mujoco.mjtJoint.mjJNT_HINGE:
                kind, default_range = "hinge", DEFAULT_HINGE_RANGE
            elif jtype == mujoco.mjtJoint.mjJNT_SLIDE:
                kind, default_range = "slide", DEFAULT_SLIDE_RANGE
            else:
                continue

            limited = bool(model.jnt_limited[jid])
            lo, hi = (float(v) for v in model.jnt_range[jid]) if limited else default_range
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid) or f"joint_{jid}"
            joints.append(
                JointInfo(
                    name=name,
                    joint_id=jid,
                    kind=kind,
                    qpos_adr=int(model.jnt_qposadr[jid]),
                    dof_adr=int(model.jnt_dofadr[jid]),
                    range=(lo, hi),
                    limited=limited,
                    actuator_id=position_actuators.get(jid, -1),
                )
            )
        return joints


def _position_actuators_by_joint(model: mujoco.MjModel) -> dict[int, int]:
    """Map joint id -> id of a position-servo actuator acting on that joint.

    A position servo (MJCF <position>) has a joint transmission and an affine
    bias, so its ctrl value is a target joint position.
    """
    result: dict[int, int] = {}
    for aid in range(model.nu):
        if (
            model.actuator_trntype[aid] == mujoco.mjtTrn.mjTRN_JOINT
            and model.actuator_biastype[aid] == mujoco.mjtBias.mjBIAS_AFFINE
        ):
            result.setdefault(int(model.actuator_trnid[aid, 0]), aid)
    return result
