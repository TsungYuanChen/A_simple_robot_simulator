# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

A robot simulator that uses MuJoCo for physics and Dear PyGui for the interface. The project is not yet under git and has no test suite.

## Layout

Put new files in the matching folder:

- `src/`: the simulator's code scripts
- `model/`: robot model files (MJCF `.xml` or `.urdf`). `model/simple_arm.xml` is a sample.
- `tools/`: common tools, meaning shared helpers and utilities used across the project

## Commands

Dependencies and the Python version are managed with uv (`pyproject.toml`, `uv.lock`, `.python-version`). Change dependencies with `uv add` and `uv remove`, not pip, so the lockfile stays in sync. Commit `uv.lock`. The project is non-packaged (`tool.uv.package = false`).

```bash
uv sync                                  # create/update .venv from uv.lock
uv run src/core.py                       # launch the GUI, then use "Load Model"
uv run src/core.py model/simple_arm.xml  # launch with a model preloaded
uv add <pkg>                             # add a dependency
```

`src/` is not a package. Its modules import each other by bare name (`from gui import ...`), which works because `core.py` is run as a script. Code outside `src/` that imports them must put `src/` on `sys.path`.

## Architecture

Three modules with a strict split:

- `model_loader.py` (MuJoCo only, no GUI): loads a file into a `LoadedModel` (model, data, joints). It turns every hinge or slide joint into a `JointInfo`; free and ball joints are skipped because they are multi-DOF. A joint is "actuated" if an MJCF `<position>`-style actuator drives it (a joint transmission with an affine bias).
- `gui.py` (Dear PyGui only, no MuJoCo import): builds the window and reports user actions through a `GuiCallbacks` dataclass. The joint panel is rebuilt by `set_joints()` on each load, with one slider and one text box per joint. Camera input is reported as an action name (`"rotate"`, `"pan"`, `"zoom"`) plus pixel deltas.
- `core.py` (entry point): `SimulatorCore` owns the MuJoCo state and wires the GUI callbacks to it. It runs a manual loop: `tick()` steps physics, renders, and pushes the frame to the GUI, then `render_dearpygui_frame()` runs.

Key behaviors that span modules:

- **Joint control:** slider values are *targets* in `SimulatorCore.targets`. Actuated joints receive the target as `data.ctrl`, so physics moves them and gravity can leave a small steady-state error. Joints without an actuator are written directly to `qpos`, with `qvel` set to 0, before every step. While paused, all joints are written to `qpos` so the pose updates immediately.
- **Threading:** everything runs on the main thread. `gui.build()` enables Dear PyGui's `manual_callback_management`, and `gui.render_frame()` runs the queued callbacks after each frame. Don't turn this off. Dear PyGui's default worker-thread callbacks deadlock on MuJoCo's GL context (`Renderer.close()` hangs) and race `mj_step` on `MjData`.
- **Loading:** `load_model()` only queues the path. `tick()` skips one frame so the "Loading" status is drawn, then calls `_load_now()`. Load errors go to `_message`, which stays on the status line until the next successful load.
- **Units:** MuJoCo, `model_loader` and `core` always use model units (rad, m). Only `gui.py` converts, for the rad/deg toggle: it stores joint values in model units (`_values`) and scales them when it displays a value or reads one back. Anything new that sends joint values between the GUI and core must stay in model units.
- **Rendering:** there is no `mujoco.viewer`. Its macOS thread model (`mjpython`) conflicts with Dear PyGui, which needs the main thread. Instead, `mujoco.Renderer` renders offscreen and the frame is copied into a Dear PyGui raw texture. On macOS, `core.py` sets `MUJOCO_GL=cgl` before importing mujoco. The texture must be **RGBA** float, because a 3-channel float texture triggers Metal "AGX" assertions. `load_model` raises the model's `vis.global_.offwidth/offheight` so it can render at `RENDER_SIZE`.
- **Timing:** `_step()` accumulates a sim-time target from wall-clock time, capped per frame. It does not compute the target from `data.time`, because that lets step overshoot build up and the sim runs faster than real time.

## Gotchas

- MuJoCo 4.x API: `mjv_moveCamera(m, action, dx, dy, cam)` no longer takes a scene argument.
- MJCF angles default to **degrees**. Add `<compiler angle="radian"/>` when a model's ranges are written in radians. MuJoCo stores radians internally whatever the file uses.
- `dpg.output_frame_buffer` is not implemented on macOS. To check rendering, save `renderer.render()` output instead.
