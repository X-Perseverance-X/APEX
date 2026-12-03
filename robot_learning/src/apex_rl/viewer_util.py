"""MuJoCo viewer helpers: a full-window view with the whole world reachable.

``open_viewer`` starts the passive viewer without the side panels and, on
Windows, maximises its window. ``CameraKeys`` gives every viewer the same keys:

  F  follow the robot on/off (off: free camera, drag/scroll anywhere)
  O  overview of the whole course
  +/-  closer / farther while following
  H  hide/show the side panels (MuJoCo's own Tab / Shift+Tab also work)
"""

from __future__ import annotations

import sys
import threading
import time

import mujoco
from mujoco import viewer


def _maximise_windows_later(title_prefix="MuJoCo", tries=40):
    if not sys.platform.startswith("win"):
        return

    def work():
        import ctypes
        from ctypes import wintypes

        user32 = ctypes.windll.user32
        found = []
        enum_proc = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)

        def cb(hwnd, _):
            n = user32.GetWindowTextLengthW(hwnd)
            if n and user32.IsWindowVisible(hwnd):
                buf = ctypes.create_unicode_buffer(n + 1)
                user32.GetWindowTextW(hwnd, buf, n + 1)
                if buf.value.startswith(title_prefix):
                    found.append(hwnd)
            return True

        for _ in range(tries):
            found.clear()
            user32.EnumWindows(enum_proc(cb), 0)
            if found:
                for hwnd in found:
                    user32.ShowWindow(hwnd, 3)  # SW_MAXIMIZE
                    user32.SetForegroundWindow(hwnd)
                return
            time.sleep(0.25)

    threading.Thread(target=work, daemon=True).start()


class CameraKeys:
    def __init__(self, model, track_body="base", overview=None):
        self.model = model
        self.body = model.body(track_body).id if track_body else -1
        self.follow = self.body >= 0
        self.overview = overview or {"lookat": [0.9, 0.0, 0.4], "distance": 3.2, "elevation": -28, "azimuth": 130}
        self.pending = []

    def __call__(self, key):  # GLFW key code, called from the viewer thread
        self.pending.append(key)

    def apply(self, window):
        while self.pending:
            k = self.pending.pop(0)
            c = chr(k) if 32 <= k < 127 else ""
            if c in ("F", "f"):
                self.follow = not self.follow
                self._set(window)
            elif c in ("O", "o"):
                self.follow = False
                cam = window.cam
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                cam.lookat[:] = self.overview["lookat"]
                cam.distance = self.overview["distance"]
                cam.elevation = self.overview["elevation"]
                cam.azimuth = self.overview["azimuth"]
            elif c in ("+", "=") or k == 334:
                window.cam.distance = max(0.3, window.cam.distance * 0.85)
            elif c in ("-", "_") or k == 333:
                window.cam.distance *= 1.18

    def _set(self, window):
        cam = window.cam
        if self.follow and self.body >= 0:
            cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            cam.trackbodyid = self.body
            cam.distance, cam.elevation, cam.azimuth = 1.4, -18.0, -60.0
        else:
            cam.type = mujoco.mjtCamera.mjCAMERA_FREE

    def start(self, window):
        with window.lock():
            self._set(window)


def open_viewer(model, data, *, key_callback=None):
    """Passive viewer, side panels hidden, window maximised (Windows)."""
    _maximise_windows_later()
    return viewer.launch_passive(model, data, key_callback=key_callback,
                                 show_left_ui=False, show_right_ui=False)  # fmt: skip


HELP = "Tuşlar: F takip aç/kapat (kapalı: serbest kamera, sürükle/tekerlek), O tüm sahne, +/- yakın/uzak, Tab panel"
