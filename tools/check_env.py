"""Check the sample robot and, with --gui, briefly open the simulator window."""

import argparse
import ctypes
import platform
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from core import MODEL_DIR, SimulatorCore  # configure graphics before importing MuJoCo
import mujoco
import numpy as np

from ik_controller import IKController
from model_loader import ModelLoader

SAMPLE = MODEL_DIR / "simple_arm.xml"


def check_simulation() -> None:
    sim = ModelLoader().load(SAMPLE)
    mujoco.mj_step(sim.model, sim.data)
    if sim.data.time <= 0 or not np.isfinite(sim.data.qpos).all():
        raise RuntimeError("The sample arm did not complete a physics step.")

    # Offset the target so mink has to invoke the native QP solver.
    ik = IKController(sim.model, sim.joints)
    ik.sync_from(sim.data.qpos)
    pos, rpy = ik.current_pose()
    ik.set_target(pos + [0.02, 0, 0], rpy)
    joints, error, _ = ik.solve()
    if not np.isfinite([*joints, error]).all() or error >= 0.001:
        raise RuntimeError(f"Sample arm IK failed with position error {error} m.")
    print("OK  Model loading, physics and inverse kinematics")


def check_gui() -> None:
    app = SimulatorCore()
    app.gui.build()
    try:
        if sys.platform == "linux":
            # Query the driver's actual context. Each GLFW copy caches its own.
            current = ctypes.CDLL("libGL.so.1").glXGetCurrentContext
            current.restype = ctypes.c_void_p
            viewport = current()

        for _ in range(2):  # also exercise closing and replacing the renderer
            previous = app.sim
            app.load_model(str(SAMPLE))
            for _ in range(3):
                app.tick()
                app.gui.render_frame()
                if sys.platform == "linux" and (not viewport or current() != viewport):
                    raise RuntimeError("Dear PyGui lost its OpenGL context.")
            if app.sim is previous:
                raise RuntimeError(f"Sample arm did not load. {app._message}")
            rgb = app.gui._frame[..., :3]
            if not np.isfinite(rgb).all() or np.ptp(rgb) == 0:
                raise RuntimeError("The rendered image is empty or invalid.")
    finally:
        if app.renderer is not None:
            app.renderer.close()
        app.gui.shutdown()
    print("OK  Window, 3D rendering and model reload")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true", help="also test desktop rendering")
    args = parser.parse_args()
    print(platform.system(), platform.machine(), "Python", platform.python_version(),
          "MuJoCo", mujoco.__version__)
    check_simulation()
    if args.gui:
        check_gui()
