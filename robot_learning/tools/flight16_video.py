"""Render a stair sequence played in the simulation to an MP4 (offscreen).

    MUJOCO_GL=egl python robot_learning/tools/flight16_video.py runs/flight16/sequence-up.json out.mp4

Plays with the nominal robot (centre of mass ``--com`` ahead of the body
centre), the same chain as the robot (10 Hz targets -> firmware MANUAL
limiter -> servos), and films it from the railing side (no ToF ray drawn), ``--speed`` times
faster than real time.
"""

import argparse
import math
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np

from apex_rl.flight16 import FlightEnv
from apex_rl.flight_sequence import SequenceRunner, load_frames


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("sequence", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--com", type=float, default=0.03)
    p.add_argument("--speed", type=float, default=8.0)
    p.add_argument("--fps", type=int, default=25)
    p.add_argument("--size", default="960x540")
    p.add_argument("--azimuth", type=float, default=-60.0, help="-60: from the railing side")
    p.add_argument("--distance", type=float, default=2.3)
    p.add_argument("--elevation", type=float, default=-20.0)
    p.add_argument("--start-label", default="", help="film from the first frame with this label prefix")
    p.add_argument("--end-label", default="", help="... to the last frame with this prefix")
    a = p.parse_args()
    meta, frames = load_frames(a.sequence)
    env = FlightEnv(meta["course"], randomize=False, com_forward_m=a.com)
    env.reset(seed=0)
    width, height = (int(v) for v in a.size.split("x"))
    env.model.vis.global_.offwidth = max(env.model.vis.global_.offwidth, width)
    env.model.vis.global_.offheight = max(env.model.vis.global_.offheight, height)
    renderer = mujoco.Renderer(env.model, height, width)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance, cam.elevation, cam.azimuth = a.distance, a.elevation, a.azimuth
    opt = mujoco.MjvOption()
    opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = False  # no ToF ray in the picture
    look = env.data.qpos[:3].copy()
    every = max(1, round(a.speed / a.fps / 0.020))
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{width}x{height}", "-r", str(a.fps), "-i", "-", "-c:v", "libx264",
         "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p", str(a.output)],
        stdin=subprocess.PIPE,
    )  # fmt: skip

    def shoot(runner, label):
        nonlocal look
        look = 0.92 * look + 0.08 * env.data.qpos[:3]
        cam.lookat[:] = look + np.array([0.15, 0.0, 0.05])
        renderer.update_scene(env.data, cam, opt)
        ffmpeg.stdin.write(renderer.render().tobytes())

    runner = SequenceRunner(env)
    first = next((i for i, f in enumerate(frames) if a.start_label and f[3].startswith(a.start_label)), 0)
    last = max((i for i, f in enumerate(frames) if a.end_label and f[3].startswith(a.end_label)),
               default=len(frames) - 1) + 1  # fmt: skip
    runner.run(frames[:first], give_up_deg=math.inf)
    look = env.data.qpos[:3].copy()
    m = runner.run(frames[first:last], on_tick=shoot, tick_every=every, give_up_deg=math.inf)
    for _ in range(a.fps):
        shoot(runner, "end")
    ffmpeg.stdin.close()
    ffmpeg.wait()
    print(f"{a.output}: max tilt error {m['max_tilt_error_deg']:.1f} deg, fallen {m['fallen']}")
    return 0 if ffmpeg.returncode == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
