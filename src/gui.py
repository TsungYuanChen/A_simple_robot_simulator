"""Dear PyGui front end.

The GUI has no MuJoCo code. It shows widgets and an RGB frame, and reports
user actions through the callbacks it is given. The core module connects
those callbacks to the simulation.
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Sequence

import dearpygui.dearpygui as dpg
import numpy as np

from native_viewport import NativeViewport


@dataclass
class GuiCallbacks:
    on_load: Callable[[str], None]
    on_run: Callable[[], None]
    on_pause: Callable[[], None]
    on_reset: Callable[[], None]
    on_exit: Callable[[], None]
    on_joint_change: Callable[[int, float], None]  # (joint index, value)
    on_camera: Callable[[str, float, float], None]  # (action, dx, dy), dx/dy in pixels
    # Mouse press on the 3D view: (button "left"/"right", relx, rely), with relx/rely in
    # [0, 1] from the image's bottom-left corner (MuJoCo's convention). Return True if
    # the press grabbed the robot; the drag then goes to on_view_drag, not the camera.
    on_view_press: Callable[[str, float, float], bool]
    on_view_drag: Callable[[str, float, float], None]  # ("move" | "move_h" | "rotate", dx, dy)
    on_view_release: Callable[[], None]
    on_mode_toggle: Callable[[], None]  # Joint <-> IK button; core answers with set_mode()
    on_ik_frame: Callable[[str], None]  # end-effector label chosen in the combo
    on_ik_orientation: Callable[[bool], None]  # "Track orientation" checkbox
    on_ik_target: Callable[[list[float], list[float]], None]  # (xyz in m, rpy in rad)
    on_ik_snap: Callable[[], None]  # "Target = current EE" button
    on_rec: Callable[[], None]  # record the current pose as a waypoint
    on_play: Callable[[float, bool], None]  # Play/Stop button: (seconds per move, loop)
    on_wp_delete: Callable[[int], None]  # delete waypoint (0-based index)
    on_wp_clear: Callable[[], None]
    on_trail_toggle: Callable[[], None]  # show/hide the end-effector trail; core answers with set_trail()
    on_trail_clear: Callable[[], None]


IK_AXES = ("X", "Y", "Z", "Roll", "Pitch", "Yaw")  # first three in m, last three angles


class SimulatorGUI:
    PANEL_WIDTH = 430

    def __init__(
        self,
        callbacks: GuiCallbacks,
        render_size: tuple[int, int] = (800, 600),
        model_dir: str | Path = ".",
        title: str = "MuJoCo Robot Simulator",
    ):
        self.cb = callbacks
        self.render_w, self.render_h = render_size
        self.model_dir = str(model_dir)
        self.title = title
        # RGBA: Metal (macOS) has no 3-channel float texture format.
        self._frame = np.ones((self.render_h, self.render_w, 4), dtype=np.float32)
        # Per joint: (label, slider, input) widget ids. Values are kept in model
        # units (rad / m); the widgets show them in the display unit.
        self._joint_widgets: list[tuple[int | str, int | str, int | str]] = []
        self._joints: Sequence = []
        self._values: list[float] = []
        self._use_degrees = False
        self._ik_mode = False
        # IK target as [x, y, z, roll, pitch, yaw] in model units (m, rad).
        self._ik_pose = [0.0] * 6
        self._ik_pos_range = [(-1.0, 1.0)] * 3
        self._ik_widgets: list[tuple[int | str, int | str]] = []  # (slider, input) per axis
        self._last_mouse: tuple[float, float] | None = None
        self._drag: tuple[str, int] | None = None  # ("camera" | "grab", mouse button)
        self._waypoints: Sequence = []  # recorder.Waypoint-like, shown in the Record tab
        self._wp_selected: int | None = None
        self._wp_rows: list[int | str] = []  # selectable per table row
        self._playing = False
        self._viewport = NativeViewport()

    # ---------- lifecycle ----------

    def build(self) -> None:
        if sys.platform == "linux" and not os.environ.get("DISPLAY"):
            raise RuntimeError(
                "The simulator needs an X11 display. Start it from a desktop session "
                "with X11 or XWayland, or use xvfb-run for automated checks."
            )
        dpg.create_context()
        # Run widget callbacks on the main thread (see render_frame) instead of
        # Dear PyGui's worker thread: MuJoCo's GL context and MjData are used
        # from the main loop, and touching them from another thread deadlocks.
        dpg.configure_app(manual_callback_management=True)

        with dpg.texture_registry():
            dpg.add_raw_texture(
                self.render_w,
                self.render_h,
                self._frame,
                format=dpg.mvFormat_Float_rgba,
                tag="sim_texture",
            )

        with dpg.file_dialog(
            directory_selector=False,
            show=False,
            modal=True,
            default_path=self.model_dir,
            callback=self._on_file_selected,
            width=700,
            height=450,
            tag="file_dialog",
        ):
            dpg.add_file_extension("Robot models (*.xml *.urdf){.xml,.urdf}")
            dpg.add_file_extension(".xml")
            dpg.add_file_extension(".urdf")

        with dpg.window(tag="main_window"):
            with dpg.group(horizontal=True):
                with dpg.child_window(width=self.PANEL_WIDTH, border=False):
                    self._build_control_panel()
                with dpg.child_window(border=False):
                    dpg.add_image("sim_texture", tag="sim_image")
                    dpg.add_text("Drag robot: move it with IK (Shift: horizontal, right drag: rotate)\n"
                                 "Drag background: left rotates, right pans, wheel zooms\n"
                                 "Drop a .xml / .urdf file here to load it",
                                 color=(150, 150, 150), tag="view_hint")

        with dpg.handler_registry():
            # Registered before the move handler so a press is handled first.
            dpg.add_mouse_click_handler(callback=self._on_mouse_click)
            dpg.add_mouse_release_handler(callback=self._on_mouse_release)
            dpg.add_mouse_move_handler(callback=self._on_mouse_move)
            dpg.add_mouse_wheel_handler(callback=self._on_mouse_wheel)

        dpg.create_viewport(
            title=self.title,
            width=self.PANEL_WIDTH + self.render_w + 40,
            height=self.render_h + 80,
        )
        dpg.setup_dearpygui()
        dpg.show_viewport()
        dpg.set_primary_window("main_window", True)
        if not self._viewport.attach():
            dpg.set_value("view_hint", "\n".join(dpg.get_value("view_hint").splitlines()[:2]))
        else:
            dpg.set_value("status_text", "No model loaded.\nDrop a .xml / .urdf file onto the window, "
                                         "or use Load Model.")

    def _build_control_panel(self) -> None:
        dpg.add_text("Simulation")
        with dpg.group(horizontal=True):
            dpg.add_button(label="Load Model", callback=lambda: dpg.show_item("file_dialog"))
            dpg.add_button(label="Run", callback=lambda: self.cb.on_run())
            dpg.add_button(label="Pause", callback=lambda: self.cb.on_pause())
            dpg.add_button(label="Reset", callback=lambda: self.cb.on_reset())
            dpg.add_button(label="Exit", callback=lambda: self.cb.on_exit())
        dpg.add_text("No model loaded", tag="status_text", wrap=self.PANEL_WIDTH - 10)
        with dpg.group(horizontal=True):
            dpg.add_button(label="Unit: rad", tag="unit_button", callback=self._on_toggle_unit)
            dpg.add_button(label="Trail: Off", tag="trail_button", width=90,
                           callback=lambda: self.cb.on_trail_toggle())
            dpg.add_button(label="Clear trail", callback=lambda: self.cb.on_trail_clear())
        with dpg.tab_bar():
            with dpg.tab(label="Control"):
                self._build_control_tab()
            with dpg.tab(label="Record"):
                self._build_record_tab()

    def _build_control_tab(self) -> None:
        dpg.add_button(label="Mode: Joint", tag="mode_button", width=120,
                       callback=lambda: self.cb.on_mode_toggle())

        with dpg.group(tag="ik_group", show=False):
            dpg.add_text("End-effector IK")
            dpg.add_combo([], tag="ik_frame_combo", width=-1,
                          callback=lambda s, label: self.cb.on_ik_frame(label))
            dpg.add_checkbox(label="Track orientation", tag="ik_orient_check",
                             callback=lambda s, v: self.cb.on_ik_orientation(v))
            for k, axis in enumerate(IK_AXES):
                with dpg.group(horizontal=True):
                    dpg.add_text(f"{axis:<5}")
                    slider = dpg.add_slider_float(width=230, callback=self._on_ik_widget, user_data=k)
                    box = dpg.add_input_float(width=100, step=0, on_enter=True,
                                              callback=self._on_ik_widget, user_data=k)
                self._ik_widgets.append((slider, box))
            with dpg.group(horizontal=True):
                dpg.add_button(label="Target = current EE", callback=lambda: self.cb.on_ik_snap())
                dpg.add_text("", tag="ik_status")
            dpg.add_separator()

        dpg.add_text("Joint control", tag="joint_title")
        with dpg.child_window(tag="joint_panel", border=True):
            dpg.add_text("Load a model to create joint controls.")

    def _build_record_tab(self) -> None:
        dpg.add_text("Waypoints: end-effector pose + joint positions", wrap=self.PANEL_WIDTH - 10)
        with dpg.group(horizontal=True):
            dpg.add_button(label="Rec", width=60, callback=lambda: self.cb.on_rec())
            dpg.add_button(label="Play", tag="play_button", width=60, callback=self._on_play)
            dpg.add_button(label="Delete", callback=self._on_wp_delete)
            dpg.add_button(label="Clear", callback=lambda: self.cb.on_wp_clear())
        with dpg.group(horizontal=True):
            dpg.add_text("Time per move (s)")
            dpg.add_input_float(tag="move_time", default_value=1.0, width=90, step=0.1,
                                min_value=0.05, min_clamped=True, format="%.2f")
            dpg.add_checkbox(label="Loop", tag="play_loop")
        dpg.add_text("No waypoints yet. Pose the robot, then press Rec.", tag="play_status",
                     wrap=self.PANEL_WIDTH - 10)
        dpg.add_text("Click a row to select it (for Delete).", color=(150, 150, 150))
        # One row per waypoint: EE pose, then every joint. Scrolls sideways for many joints.
        dpg.add_table(tag="wp_table", header_row=True, scrollX=True, scrollY=True,
                      borders_innerV=True, borders_outerH=True, borders_outerV=True,
                      row_background=True, policy=dpg.mvTable_SizingFixedFit, height=-1)

    def is_running(self) -> bool:
        return dpg.is_dearpygui_running()

    def render_frame(self) -> None:
        """Draw one frame, then run the callbacks it triggered on this thread."""
        self._viewport.restore_context()
        dpg.render_dearpygui_frame()
        dpg.run_callbacks(dpg.get_callback_queue())
        dropped = self._viewport.take_dropped()
        if dropped:  # files dragged onto the window: load the first one
            self.cb.on_load(dropped[0])

    def stop(self) -> None:
        dpg.stop_dearpygui()

    def shutdown(self) -> None:
        self._viewport.restore_context()
        dpg.destroy_context()

    # ---------- updates from the core ----------

    def set_trail(self, on: bool) -> None:
        dpg.configure_item("trail_button", label="Trail: On" if on else "Trail: Off")

    def set_status(self, text: str) -> None:
        dpg.set_value("status_text", text)

    def update_frame(self, rgb: np.ndarray) -> None:
        """Show an (H, W, 3) uint8 image in the viewer."""
        np.divide(rgb, 255.0, out=self._frame[..., :3], casting="unsafe")
        dpg.set_value("sim_texture", self._frame)

    def set_joints(self, joints: Sequence) -> None:
        """Rebuild the joint panel: one slider and one text box per joint.

        Each joint needs .name, .range, .unit ("rad" or "m") and .actuated
        (see model_loader.JointInfo).
        """
        dpg.delete_item("joint_panel", children_only=True)
        self._joints = list(joints)
        self._values = [0.0] * len(self._joints)
        self._joint_widgets = []
        if not self._joints:
            dpg.add_text("This model has no hinge or slide joints.", parent="joint_panel")
            return

        for i in range(len(self._joints)):
            label = dpg.add_text("", parent="joint_panel")
            with dpg.group(horizontal=True, parent="joint_panel"):
                slider = dpg.add_slider_float(width=250, callback=self._on_slider, user_data=i)
                box = dpg.add_input_float(
                    width=110, step=0, on_enter=True, callback=self._on_input, user_data=i
                )
            self._joint_widgets.append((label, slider, box))
            self._refresh_joint(i)
        self._apply_joint_lock()

    def set_joint_values(self, values: Sequence[float]) -> None:
        """Show joint values given in model units (rad / m)."""
        for i, v in enumerate(values):
            self._values[i] = float(v)
            self._refresh_joint(i, value_only=True)

    # ---------- unit handling ----------

    def _scale(self, i: int) -> float:
        """Factor from model units to displayed units for joint i."""
        return 180.0 / math.pi if self._use_degrees and self._joints[i].unit == "rad" else 1.0

    def _display_unit(self, i: int) -> str:
        unit = self._joints[i].unit
        return "deg" if unit == "rad" and self._use_degrees else unit

    def _refresh_joint(self, i: int, value_only: bool = False) -> None:
        label, slider, box = self._joint_widgets[i]
        k = self._scale(i)
        if not value_only:
            joint = self._joints[i]
            lo, hi = joint.range
            unit = self._display_unit(i)
            mode = "actuator" if joint.actuated else "direct"
            dpg.set_value(label, f"{joint.name}  [{unit}, {mode}]")
            slider_fmt, box_fmt = ("%.1f", "%.2f") if unit == "deg" else ("%.3f", "%.4f")
            dpg.configure_item(slider, min_value=lo * k, max_value=hi * k, format=slider_fmt)
            dpg.configure_item(box, format=box_fmt)
        dpg.set_value(slider, self._values[i] * k)
        dpg.set_value(box, self._values[i] * k)

    def _on_toggle_unit(self) -> None:
        self._use_degrees = not self._use_degrees
        dpg.configure_item("unit_button", label="Unit: deg" if self._use_degrees else "Unit: rad")
        for i in range(len(self._joints)):
            self._refresh_joint(i)
        self._refresh_ik()
        self.set_waypoints(self._waypoints)

    def _set_from_display(self, i: int, shown: float) -> None:
        """Take a value typed or dragged in display units, clamp it and send it on."""
        lo, hi = self._joints[i].range
        self._values[i] = min(max(shown / self._scale(i), lo), hi)
        self._refresh_joint(i, value_only=True)
        self.cb.on_joint_change(i, self._values[i])

    # ---------- control mode and IK ----------

    def set_mode(self, ik: bool) -> None:
        """Show the IK panel and lock the joint sliders (ik=True), or go back to joint control."""
        self._ik_mode = ik
        dpg.configure_item("mode_button", label="Mode: IK" if ik else "Mode: Joint")
        dpg.configure_item("ik_group", show=ik)
        dpg.set_value("joint_title", "Joint control (driven by IK)" if ik else "Joint control")
        self._apply_joint_lock()

    def _apply_joint_lock(self) -> None:
        locked = self._ik_mode or self._playing
        for _, slider, box in self._joint_widgets:
            dpg.configure_item(slider, enabled=not locked)
            dpg.configure_item(box, enabled=not locked)

    def set_ik_frames(self, labels: Sequence[str], selected: str | None) -> None:
        dpg.configure_item("ik_frame_combo", items=list(labels))
        dpg.set_value("ik_frame_combo", selected or "")

    def set_ik_orientation(self, enabled: bool) -> None:
        dpg.set_value("ik_orient_check", enabled)
        for k in range(3, 6):
            for item in self._ik_widgets[k]:
                dpg.configure_item(item, enabled=enabled)

    def set_ik_target(self, pos: Sequence[float], rpy: Sequence[float],
                      pos_range: Sequence[tuple[float, float]] | None = None) -> None:
        """Show an IK target given in model units (m, rad)."""
        self._ik_pose = [float(v) for v in (*pos, *rpy)]
        if pos_range is not None:
            self._ik_pos_range = [tuple(r) for r in pos_range]
        self._refresh_ik()

    def set_ik_status(self, text: str) -> None:
        dpg.set_value("ik_status", text)

    def _ik_scale(self, k: int) -> float:
        return 180.0 / math.pi if k >= 3 and self._use_degrees else 1.0

    def _ik_limits(self, k: int) -> tuple[float, float]:
        return self._ik_pos_range[k] if k < 3 else (-math.pi, math.pi)

    def _refresh_ik(self) -> None:
        for k, (slider, box) in enumerate(self._ik_widgets):
            sc = self._ik_scale(k)
            lo, hi = self._ik_limits(k)
            fmt = ("%.1f", "%.2f") if sc != 1.0 else ("%.3f", "%.4f")
            dpg.configure_item(slider, min_value=lo * sc, max_value=hi * sc, format=fmt[0])
            dpg.configure_item(box, format=fmt[1])
            dpg.set_value(slider, self._ik_pose[k] * sc)
            dpg.set_value(box, self._ik_pose[k] * sc)

    def _on_ik_widget(self, sender, shown, k) -> None:
        value = shown / self._ik_scale(k)
        if k < 3:
            lo, hi = self._ik_limits(k)
            value = min(max(value, lo), hi)
        else:  # wrap angles into [-pi, pi]
            value = math.remainder(value, 2 * math.pi)
        self._ik_pose[k] = value
        self._refresh_ik()
        self.cb.on_ik_target(self._ik_pose[:3], self._ik_pose[3:])

    # ---------- record / play ----------

    def set_waypoints(self, waypoints: Sequence) -> None:
        """Show recorded waypoints (each with .joints, .ee_pos, .ee_rpy in model units)
        as a table: one row per waypoint."""
        self._waypoints = list(waypoints)
        if self._wp_selected is not None and self._wp_selected >= len(self._waypoints):
            self._wp_selected = len(self._waypoints) - 1 if self._waypoints else None

        dpg.delete_item("wp_table", children_only=True)
        angle = "deg" if self._use_degrees else "rad"
        headers = ["#", "X (m)", "Y (m)", "Z (m)", f"Roll ({angle})", f"Pitch ({angle})", f"Yaw ({angle})"]
        headers += [f"{j.name} ({self._display_unit_for(j)})" for j in self._joints]
        for h in headers:
            dpg.add_table_column(label=h, parent="wp_table")

        self._wp_rows = []
        for i, w in enumerate(self._waypoints):
            with dpg.table_row(parent="wp_table"):
                row = dpg.add_selectable(label=str(i + 1), span_columns=True,
                                         default_value=(i == self._wp_selected),
                                         callback=self._on_wp_row, user_data=i)
                self._wp_rows.append(row)
                if w.ee_pos is not None:
                    for v in w.ee_pos:
                        dpg.add_text(f"{v:.4f}")
                    for v in w.ee_rpy:
                        dpg.add_text(self._angle(v))
                else:
                    for _ in range(6):
                        dpg.add_text("-")
                for joint, v in zip(self._joints, w.joints):
                    dpg.add_text(self._angle(v) if joint.unit == "rad" else f"{v:.4f}")

        if not self._playing:
            n = len(self._waypoints)
            dpg.set_value("play_status", f"{n} waypoint(s)." if n
                          else "No waypoints yet. Pose the robot, then press Rec.")

    def set_playing(self, playing: bool, text: str = "") -> None:
        if playing != self._playing:
            self._playing = playing
            dpg.configure_item("play_button", label="Stop" if playing else "Play")
            self._apply_joint_lock()
        if text:
            dpg.set_value("play_status", text)

    def highlight_waypoint(self, index: int | None) -> None:
        """Mark the row of the waypoint being played (or selected)."""
        self._wp_selected = index
        for i, row in enumerate(self._wp_rows):
            dpg.set_value(row, i == index)

    def _angle(self, v: float) -> str:
        return f"{math.degrees(v):.1f}" if self._use_degrees else f"{v:.3f}"

    def _display_unit_for(self, joint) -> str:
        return ("deg" if self._use_degrees else "rad") if joint.unit == "rad" else joint.unit

    def _on_wp_row(self, sender, value, index) -> None:
        self.highlight_waypoint(index if value else None)

    def _on_play(self) -> None:
        self.cb.on_play(dpg.get_value("move_time"), dpg.get_value("play_loop"))

    def _on_wp_delete(self) -> None:
        if self._wp_selected is not None:
            self.cb.on_wp_delete(self._wp_selected)

    # ---------- widget callbacks ----------

    def _on_file_selected(self, sender, app_data) -> None:
        path = app_data.get("file_path_name")
        if path:
            self.cb.on_load(path)

    def _on_slider(self, sender, value, index) -> None:
        self._set_from_display(index, value)

    def _on_input(self, sender, value, index) -> None:
        self._set_from_display(index, value)

    def _on_mouse_click(self, sender, button) -> None:
        if button not in (dpg.mvMouseButton_Left, dpg.mvMouseButton_Right):
            return
        if not dpg.is_item_hovered("sim_image") or self._drag is not None:
            return
        rx, ry = dpg.get_item_rect_min("sim_image")
        mx, my = dpg.get_mouse_pos(local=False)
        relx = (mx - rx) / self.render_w
        rely = 1.0 - (my - ry) / self.render_h
        name = "left" if button == dpg.mvMouseButton_Left else "right"
        grabbed = self.cb.on_view_press(name, relx, rely)
        self._drag = ("grab" if grabbed else "camera", button)

    def _on_mouse_release(self, sender, button) -> None:
        if self._drag is not None and self._drag[1] == button:
            if self._drag[0] == "grab":
                self.cb.on_view_release()
            self._drag = None

    def _on_mouse_move(self, sender, pos) -> None:
        last, self._last_mouse = self._last_mouse, (pos[0], pos[1])
        if last is None or self._drag is None:
            return
        kind, button = self._drag
        if not dpg.is_mouse_button_down(button):  # release happened outside the window
            self._on_mouse_release(None, button)
            return
        dx, dy = pos[0] - last[0], pos[1] - last[1]
        right = button == dpg.mvMouseButton_Right
        if kind == "camera":
            self.cb.on_camera("pan" if right else "rotate", dx, dy)
        elif right:
            self.cb.on_view_drag("rotate", dx, dy)
        else:
            shift = dpg.is_key_down(dpg.mvKey_LShift) or dpg.is_key_down(dpg.mvKey_RShift)
            self.cb.on_view_drag("move_h" if shift else "move", dx, dy)

    def _on_mouse_wheel(self, sender, delta) -> None:
        if dpg.is_item_hovered("sim_image"):
            self.cb.on_camera("zoom", 0.0, -20.0 * delta)
