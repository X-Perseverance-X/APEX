"""Watch one full-CAD META-1 walk in real-time CPU physics."""

import argparse
from collections import deque
import json
from pathlib import Path
import sys
import time

import mujoco
from mujoco import viewer
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from apex_rl.flight16 import FlightEnv
from apex_rl.gait_lab import PhaseTripod
from apex_rl.gpu import tripod_ref


DT = 0.02


def reset(env):
    env.reset(seed=42)
    env.model.geom_pos[env._terrain_geom_ids, 2] -= 3.0
    mujoco.mj_forward(env.model, env.data)
    gait = PhaseTripod(env)
    gait.reset()
    return gait


def advance(env, gait, tables, mode, clock):
    if mode == 1:
        target = tripod_ref.target(*tables, clock, tripod_ref.LIFT_FLAT_DEG)
        blend = min(clock / 0.6, 1.0)
        nominal = env.nominal
        target = nominal + blend * (target - nominal)
    else:
        target = gait.targets((0.20, 0.0, 0.0))
    env._apply_joint_targets(np.clip(target, env.joint_low, env.joint_high))


def position_window(title):
    if sys.platform != "win32":
        return
    import ctypes
    from ctypes import wintypes
    import os
    import threading

    def place():
        user32 = ctypes.windll.user32
        callback_type = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)

        @callback_type
        def owns_window(hwnd, _):
            owner = wintypes.DWORD()
            user32.GetWindowThreadProcessId(hwnd, ctypes.byref(owner))
            if owner.value != os.getpid() or not user32.IsWindowVisible(hwnd):
                return True
            title = ctypes.create_unicode_buffer(128)
            user32.GetWindowTextW(hwnd, title, len(title))
            if not title.value.startswith("MuJoCo"):
                return True
            work = wintypes.RECT()
            if user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(work), 0):
                width = max(490, (work.right - work.left) * 4 // 7)
                height = max(360, (work.bottom - work.top) * 5 // 6)
                user32.SetWindowPos(hwnd, 0, work.right - width, work.top, width, height, 0x0040)
            user32.SetWindowTextW(hwnd, title)
            return False

        for _ in range(40):
            if not user32.EnumWindows(owns_window, 0):
                return
            time.sleep(0.1)

    threading.Thread(target=place, daemon=True).start()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verify both gaits headlessly")
    parser.add_argument("--trajectory", type=Path, help="Replay a recorded GPU stair episode")
    args = parser.parse_args()
    poses = metadata = None
    if args.trajectory:
        with np.load(args.trajectory, allow_pickle=False) as data:
            poses = data["pose"]
            metadata = json.loads(str(data["metadata"]))
    env = FlightEnv("open22-up-5", randomize=False, hardware="2026-12")
    try:
        if poses is not None:
            replay(env, poses, metadata)
            return
        gait = reset(env)
        tables = tripod_ref.build(env)
        if args.check:
            for mode in (1, 2):
                gait = reset(env)
                initial = env.data.qpos[0]
                started = time.perf_counter()
                for i in range(400):
                    advance(env, gait, tables, mode, i * DT)
                distance = env.data.qpos[0] - initial
                print(f"gait={mode} distance={distance:.3f}m physics={time.perf_counter()-started:.2f}s")
                if distance < 0.5 or env.data.qpos[2] < 0.06:
                    raise RuntimeError(f"Gait {mode} did not stay upright and walk forward")
            return

        keys = deque()
        mode, paused, following = 1, False, True
        clock = 0.0
        position_window("MuJoCo | META-1 Tripod")
        with viewer.launch_passive(env.model, env.data, show_left_ui=False, show_right_ui=False,
                                   key_callback=keys.append) as window:
            with window.lock():
                window.cam.lookat[:] = env.data.qpos[:3]
                window.cam.distance = 1.12
                window.cam.azimuth = 135
                window.cam.elevation = -25
            next_step = time.perf_counter()
            next_hud = next_step
            while window.is_running():
                while keys:
                    key = keys.popleft()
                    if key in (ord("1"), ord("2"), ord("R")):
                        if key != ord("R"):
                            mode = key - ord("0")
                        with window.lock():
                            gait = reset(env)
                        clock = 0.0
                    elif key == ord("P"):
                        paused = not paused
                    elif key == ord("F"):
                        following = not following
                now = time.perf_counter()
                if paused:
                    next_step = now
                with window.lock():
                    if not paused:
                        while next_step <= now:
                            advance(env, gait, tables, mode, clock)
                            clock += DT
                            next_step = max(next_step + DT, now - 2 * DT)
                        if clock >= 18.0 or env.data.qpos[2] < 0.06:
                            gait = reset(env)
                            clock = 0.0
                    if following:
                        window.cam.lookat[:] = env.data.qpos[:3]
                if now >= next_hud:
                    label = "Egitim referansi" if mode == 1 else "Dinamik tripod"
                    window.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, label,
                                      "1 Referans | 2 Dinamik | F Kamera | P Duraklat | R Basa don"))
                    next_hud = now + 0.3
                window.sync()
                time.sleep(1 / 60)
    finally:
        env.close()


def replay(env, poses, metadata):
    env.reset(seed=42)
    if poses.ndim != 2 or poses.shape[1] != env.model.nq or len(poses) < 2:
        raise ValueError("recording does not match the META-1 model")
    rise_cm = metadata["rise_cm"]
    delta = rise_cm / 100.0 - env.course.flight.rise_m
    for i in range(1, env.course.flight.risers + 1):
        for name in (f"course_step_{i}", f"course_nosing_{i}"):
            env.model.geom_pos[env.model.geom(name).id, 2] += i * delta
    keys = deque()
    position_window(f"MuJoCo | META-1 {rise_cm} cm PPO")
    with viewer.launch_passive(env.model, env.data, show_left_ui=False, show_right_ui=False,
                               key_callback=keys.append) as window:
        with window.lock():
            window.cam.distance = 1.6
            window.cam.azimuth = 125
            window.cam.elevation = -23
        status = "Tamamlandi" if metadata["success"] else "Deneme tamamlanamadi"
        window.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, f"{rise_cm} cm | {status}",
                          f"PPO iterasyon {metadata['checkpoint_iteration']} | P Duraklat | R Tekrar | F Kamera"))
        elapsed, paused, follow = 0.0, False, True
        prev = time.perf_counter()
        dt = metadata["dt"]
        duration = (len(poses) - 1) * dt
        while window.is_running():
            now = time.perf_counter()
            while keys:
                key = keys.popleft()
                if key == ord("P"):
                    paused = not paused
                elif key == ord("R"):
                    elapsed = 0.0
                elif key == ord("F"):
                    follow = not follow
            if not paused:
                elapsed = (elapsed + now - prev) % (duration + 1.5)
            prev = now
            frame = min(elapsed, duration) / dt
            i = min(int(frame), len(poses) - 2)
            alpha = frame - i
            with window.lock():
                env.data.qpos[:] = (1.0 - alpha) * poses[i] + alpha * poses[i + 1]
                mujoco.mj_normalizeQuat(env.model, env.data.qpos)
                mujoco.mj_kinematics(env.model, env.data)
                if follow:
                    window.cam.lookat[:] = env.data.qpos[:3]
            window.sync()
            time.sleep(1 / 60)


if __name__ == "__main__":
    main()
