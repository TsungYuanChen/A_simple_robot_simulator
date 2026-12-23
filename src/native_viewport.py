"""Access Dear PyGui's own GLFW window for Linux rendering and file drops."""

from __future__ import annotations

import ctypes
import ctypes.util
import sys
from functools import partial

import dearpygui._dearpygui as _dpg_native

# void (*GLFWdropfun)(GLFWwindow* window, int count, const char** paths)
_DROP_FUN = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(ctypes.c_char_p))


class NativeViewport:
    def __init__(self):
        self._make_current = None
        self._queue: list[str] = []
        self._callback = _DROP_FUN(self._on_drop)  # keep a reference: GLFW holds a raw pointer

    def attach(self) -> bool:
        """Call after show_viewport(), before MuJoCo renders. Return file drop support."""
        if sys.platform == "linux":
            # MuJoCo uses a separate copy of GLFW. Only Dear PyGui's copy
            # knows the window that was current when the viewport opened.
            lib = ctypes.CDLL(_dpg_native.__file__)
            lib.glfwGetCurrentContext.restype = ctypes.c_void_p
            window = lib.glfwGetCurrentContext()
            if not window:
                raise RuntimeError("Dear PyGui could not create an OpenGL context on X11.")
            lib.glfwMakeContextCurrent.argtypes = [ctypes.c_void_p]
            lib.glfwMakeContextCurrent.restype = None
            self._make_current = partial(lib.glfwMakeContextCurrent, window)
        elif sys.platform == "darwin":
            try:
                lib = ctypes.CDLL(_dpg_native.__file__)
                window = _find_glfw_window_cocoa(lib)
            except (OSError, AttributeError):
                return False
            if not window:
                return False
        else:
            # The Windows viewport uses DirectX and has no GLFW window.
            return False

        # File drop is optional even when context switching is required.
        try:
            lib.glfwSetDropCallback.restype = ctypes.c_void_p
            lib.glfwSetDropCallback.argtypes = [ctypes.c_void_p, _DROP_FUN]
            lib.glfwSetDropCallback(window, self._callback)
        except AttributeError:
            return False
        return True

    def restore_context(self) -> None:
        """Rebind the GUI context after MuJoCo renders or destroys its context."""
        if self._make_current is not None:
            self._make_current()

    def take_dropped(self) -> list[str]:
        """Paths dropped since the last call."""
        paths, self._queue = self._queue, []
        return paths

    def _on_drop(self, window, count, paths) -> None:
        for i in range(count):
            self._queue.append(paths[i].decode("utf-8", errors="replace"))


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
