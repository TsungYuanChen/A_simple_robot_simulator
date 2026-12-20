"""Accept files dragged onto the Dear PyGui window from the desktop / Finder.

Dear PyGui (2.x) has no API for OS file drops, but on macOS and Linux it
creates its window with GLFW, which it links statically and exports. This
module finds that GLFW window and installs a GLFW drop callback via ctypes.

The callback runs inside dpg.render_dearpygui_frame() (during GLFW's event
polling), so it only queues the paths; call take_dropped() after the frame
and handle them then.

Tested on macOS. Linux uses the same GLFW call but is untested; Windows is
not supported (Dear PyGui does not use GLFW there).
"""

from __future__ import annotations

import ctypes
import ctypes.util
import sys

import dearpygui._dearpygui as _dpg_native

# void (*GLFWdropfun)(GLFWwindow* window, int count, const char** paths)
_DROP_FUN = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(ctypes.c_char_p))


class FileDropTarget:
    def __init__(self):
        self._queue: list[str] = []
        self._callback = _DROP_FUN(self._on_drop)  # keep a reference: GLFW holds a raw pointer
        self.enabled = False
        self.error = ""

    def install(self) -> bool:
        """Hook the drop callback. Call after dpg.show_viewport(). Returns True on success."""
        try:
            lib = ctypes.CDLL(_dpg_native.__file__)
            window = _find_glfw_window(lib)
            if not window:
                self.error = "could not find Dear PyGui's GLFW window"
                return False
            lib.glfwSetDropCallback.restype = ctypes.c_void_p
            lib.glfwSetDropCallback.argtypes = [ctypes.c_void_p, _DROP_FUN]
            lib.glfwSetDropCallback(window, self._callback)
        except (OSError, AttributeError) as exc:  # symbol missing on this platform/build
            self.error = str(exc)
            return False
        self.enabled = True
        return True

    def take_dropped(self) -> list[str]:
        """Paths dropped since the last call."""
        paths, self._queue = self._queue, []
        return paths

    def _on_drop(self, window, count, paths) -> None:
        for i in range(count):
            self._queue.append(paths[i].decode("utf-8", errors="replace"))


def _find_glfw_window(lib: ctypes.CDLL) -> int | None:
    if sys.platform == "darwin":
        return _find_glfw_window_cocoa(lib)
    # Linux: Dear PyGui renders with OpenGL there, so its window owns the current context.
    lib.glfwGetCurrentContext.restype = ctypes.c_void_p
    return lib.glfwGetCurrentContext()


def _find_glfw_window_cocoa(lib: ctypes.CDLL) -> int | None:
    """On macOS Dear PyGui renders with Metal (no GL context), so look the window
    up through Cocoa: each GLFW NSWindow's delegate (GLFWWindowDelegate) keeps
    the GLFWwindow* in its `window` ivar."""
    objc = ctypes.CDLL(ctypes.util.find_library("objc"))
    objc.objc_getClass.restype = ctypes.c_void_p
    objc.objc_getClass.argtypes = [ctypes.c_char_p]
    objc.sel_registerName.restype = ctypes.c_void_p
    objc.sel_registerName.argtypes = [ctypes.c_char_p]
    objc.object_getClassName.restype = ctypes.c_char_p
    objc.object_getClassName.argtypes = [ctypes.c_void_p]
    objc.object_getInstanceVariable.restype = ctypes.c_void_p
    objc.object_getInstanceVariable.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                                ctypes.POINTER(ctypes.c_void_p)]
    send = ctypes.CFUNCTYPE(ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p)(
        ("objc_msgSend", objc))
    send_count = ctypes.CFUNCTYPE(ctypes.c_ulong, ctypes.c_void_p, ctypes.c_void_p)(
        ("objc_msgSend", objc))
    send_index = ctypes.CFUNCTYPE(ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_ulong)(
        ("objc_msgSend", objc))

    def sel(name: str) -> int:
        return objc.sel_registerName(name.encode())

    lib.glfwGetCocoaWindow.restype = ctypes.c_void_p
    lib.glfwGetCocoaWindow.argtypes = [ctypes.c_void_p]

    app = send(objc.objc_getClass(b"NSApplication"), sel("sharedApplication"))
    windows = send(app, sel("windows"))
    for i in range(send_count(windows, sel("count"))):
        nswindow = send_index(windows, sel("objectAtIndex:"), i)
        delegate = send(nswindow, sel("delegate"))
        if not delegate or objc.object_getClassName(delegate) != b"GLFWWindowDelegate":
            continue
        handle = ctypes.c_void_p()
        objc.object_getInstanceVariable(delegate, b"window", ctypes.byref(handle))
        # Check the pointer really is that window's GLFW handle before using it.
        if handle.value and lib.glfwGetCocoaWindow(handle.value) == nswindow:
            return handle.value
    return None
