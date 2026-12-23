# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

A robot simulator that uses MuJoCo for physics and Dear PyGui for the interface. The shared uv environment targets Windows x64, Ubuntu x86-64 and Apple Silicon macOS.

## Layout

Put new files in the matching folder:

- `src/`: the simulator's code scripts
- `model/`: robot model files (MJCF `.xml` or `.urdf`). `model/simple_arm.xml` is a sample.
- `tools/`: common tools, meaning shared helpers and utilities used across the project

## Commands

Dependencies and the Python version are managed with uv (`pyproject.toml`, `uv.lock`, `.python-version`). Change dependencies with `uv add` and `uv remove`, not pip, so the lockfile stays in sync. Commit `uv.lock`. The project is non-packaged (`tool.uv.package = false`).

```bash
uv sync --locked                         # create/update the local .venv from uv.lock
uv run --locked src/core.py              # launch the GUI, then use "Load Model"
uv run --locked src/core.py model/simple_arm.xml  # launch with a model preloaded
uv run --locked tools/check_env.py        # check model loading, physics and IK
uv run --locked tools/check_env.py --gui  # also test rendering and reloading
uv add <pkg>                             # add a dependency
```

`src/` is not a package. Its modules import each other by bare name (`from gui import ...`), which works because `core.py` is run as a script. Code outside `src/` that imports them must put `src/` on `sys.path`.

## Architecture

Six modules with a strict split:

- `model_loader.py` (MuJoCo only, no GUI): loads a file into a `LoadedModel` (model, data, joints). It turns every hinge or slide joint into a `JointInfo`; free and ball joints are skipped because they are multi-DOF. A joint is "actuated" if an MJCF `<position>`-style actuator drives it (a joint transmission with an affine bias).
- `gui.py` (Dear PyGui only, no MuJoCo import): builds the window and reports user actions through a `GuiCallbacks` dataclass. The joint panel is rebuilt by `set_joints()` on each load, with one slider and one text box per joint. Camera input is reported as an action name (`"rotate"`, `"pan"`, `"zoom"`) plus pixel deltas.
- `native_viewport.py` handles Linux OpenGL context switching and optional GLFW file drops on Linux and macOS.
- `ik_controller.py` (MuJoCo + mink, no GUI): end-effector IK. It keeps its own `mink.Configuration` (a copy of the pose) and moves that copy toward the target with `FrameTask` (end-effector), `PostureTask` (redundancy), `ConfigurationLimit` (joint limits) and a `DofFreezingTask` constraint on every DOF the GUI can't drive (free and ball joints). It returns joint positions; it never writes to the simulation's `MjData`. The end-effector candidates are named sites and bodies moved by the controllable joints; the default is picked by name hints (`ee`, `tcp`, `attachment`, ...), falling back to the deepest body.
- `recorder.py` (numpy only, no MuJoCo, no GUI): `Waypoint` (joint positions plus the end-effector frame, position and rpy) and `Player`, which interpolates in joint space with smoothstep, one move per waypoint, optionally looping.
- `core.py` (entry point): `SimulatorCore` owns the MuJoCo state and wires the GUI callbacks to it. It runs a manual loop: `tick()` steps physics, renders, and pushes the frame to the GUI, then `render_dearpygui_frame()` runs.

Key behaviors that span modules:

- **Joint control:** slider values are *targets* in `SimulatorCore.targets`. Actuated joints receive the target as `data.ctrl`, so physics moves them and gravity can leave a small steady-state error. Joints without an actuator are written directly to `qpos`, with `qvel` set to 0, before every step. While paused, all joints are written to `qpos` so the pose updates immediately.
- **Threading:** everything runs on the main thread. `gui.build()` enables Dear PyGui's `manual_callback_management`, and `gui.render_frame()` runs the queued callbacks after each frame. Don't turn this off. Dear PyGui's default worker-thread callbacks deadlock on MuJoCo's GL context (`Renderer.close()` hangs) and race `mj_step` on `MjData`.
- **Loading:** `load_model()` only queues the path. `tick()` skips one frame so the "Loading" status is drawn, then calls `_load_now()`. Load errors go to `_message`, which stays on the status line until the next successful load.
- **IK mode:** the "Mode" button switches between joint and IK mode. In IK mode, `tick()` calls `ik.solve()` each frame and writes the result into `targets`, so actuated joints still move through physics, and the joint sliders are disabled and only display the IK output. Entering IK mode, Reset, or "Target = current EE" re-syncs the IK pose from the actual `qpos`. Floating-base DOFs are copied from the sim before each solve, so targets stay in world frame. Keep the `PostureTask` cost small: at 1e-2 it already pulls the end-effector off its target.
- **Dragging in the 3D view:** on a mouse press, `gui.py` asks `core.grab_in_view()` (MuJoCo-style relx/rely, origin bottom-left) whether the press hit a movable body, using `mjv_select`. If it did, the drag moves the IK target through `mjv_movePerturb` (`mjvPerturb.refpos/refquat` hold the target), and the drag does not move the camera. The press also switches to IK mode if needed. `IKController.frame_for_body()` decides which frame is grabbed: the current end-effector if the click is on the hand (its body or below) or on the wrist link right before it (at most one joint in between), otherwise the clicked body. `set_frame()` turns orientation tracking on only when at least 6 controllable joints move the frame. `core` passes `vis_option` to both `update_scene` and `mjv_select`, so picking sees the same geom groups as the render.
- **Record / play:** the Record tab's Rec stores `core.targets` (the commanded joints, not the lagging actual `qpos`) and the end-effector pose computed from them with `IKController.pose_for_joints()`, which uses scratch `MjData`. During playback `tick()` takes joint targets from `Player.sample()` instead of the IK, and the joint sliders, 3D grabbing, Rec and Delete are disabled. When playback stops in IK mode, the IK re-syncs with `snap_ik_target(from_targets=True)`. Re-syncing from the actual `qpos` while physics runs would make the robot stop short. Loading a model clears the waypoints.
- **End-effector trail:** with Trail on, `tick()` appends the current IK frame's *actual* position (`frame_world_pos` on the sim's `MjData`) whenever it has moved `TRAIL_MIN_STEP`, so every way of moving the robot is captured. After `update_scene`, the trail is drawn as `mjGEOM_LINE` connectors, leaving scene geom room for the IK marker. Points are recorded only while the trail is shown, and the trail is cleared when the end-effector frame or the model changes.
- **Native viewport** On Linux, MuJoCo and Dear PyGui each have their own GLFW library. Capture Dear PyGui's current window just after showing the viewport. Restore its GL context before every GUI frame and on shutdown, even when file drops are unavailable. On macOS the Metal window is found through the Cocoa delegate and checked with `glfwGetCocoaWindow`. Windows uses DirectX and skips the GLFW hook.
- **File drop** Dear PyGui's own `glfwSetDropCallback` queues paths. After the frame, `gui.render_frame()` passes the first one to `on_load`. To test without a real drag, call the exported `_glfwInputDrop(window, count, paths)`.
- **Units:** MuJoCo, `model_loader` and `core` always use model units (rad, m). Only `gui.py` converts, for the rad/deg toggle: it stores joint values in model units (`_values`) and scales them when it displays a value or reads one back. Anything new that sends joint values between the GUI and core must stay in model units.
- **Rendering:** there is no `mujoco.viewer`. Its macOS thread model (`mjpython`) conflicts with Dear PyGui, which needs the main thread. Instead, `mujoco.Renderer` renders offscreen and the frame is copied into a Dear PyGui raw texture. On macOS, `core.py` sets `MUJOCO_GL=cgl` before importing mujoco. The texture must be **RGBA** float, because a 3-channel float texture triggers Metal "AGX" assertions. `load_model` raises the model's `vis.global_.offwidth/offheight` so it can render at `RENDER_SIZE`.
- **Timing:** `_step()` accumulates a sim-time target from wall-clock time, capped per frame. It does not compute the target from `data.time`, because that lets step overshoot build up and the sim runs faster than real time.

## Gotchas

- MuJoCo 4.x API: `mjv_moveCamera(m, action, dx, dy, cam)` no longer takes a scene argument.
- MJCF angles default to **degrees**. Add `<compiler angle="radian"/>` when a model's ranges are written in radians. MuJoCo stores radians internally whatever the file uses.
- `dpg.output_frame_buffer` is not implemented on macOS. To check rendering, save `renderer.render()` output instead.
