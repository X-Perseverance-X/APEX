"""Watch a tuned climbing gait in the MuJoCo viewer (one robot).

    python robot_learning/tools/climb_replay.py --cm 10
    python robot_learning/tools/climb_replay.py --cm 12 --seed 5 --speed 1   # a randomised robot, real time

Camera follows the robot (drag to rotate, scroll to zoom); the console prints
the result. Parameters come from runs/climb/gait-<cm>cm.json.
"""

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import mujoco  # noqa: E402
from mujoco import viewer  # noqa: E402

from apex_rl.climb.gait import GaitParams  # noqa: E402
from apex_rl.climb.run import Climber  # noqa: E402
from apex_rl.flight16 import FlightEnv, FlightRandomization  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--cm", type=int, required=True)
    p.add_argument("--runs", type=Path, default=ROOT / "runs" / "climb")
    p.add_argument("--seed", type=int, default=None, help="randomised robot (default: nominal)")
    p.add_argument("--speed", type=float, default=1.0, help="playback speed vs real time")
    p.add_argument("--limiter", type=float, default=120.0)
    a = p.parse_args()
    params = GaitParams(**json.loads((a.runs / f"gait-{a.cm}cm.json").read_text(encoding="utf-8"))["best"])
    course = f"stairs{a.cm}-up-5"
    if a.seed is None:
        env = FlightEnv(course, randomize=False, com_forward_m=0.01, hardware="2026-12")
        env.reset(seed=0)
    else:
        r = FlightRandomization(com_forward_m=(0.0, 0.02), supply_v=(6.5, 8.4))
        env = FlightEnv(course, randomize=True, randomization=r, hardware="2026-12")
        env.reset(seed=a.seed)
        print("robot:", env.sample, flush=True)
    climber = Climber(env, params, speed=a.limiter, accel=5 * a.limiter)
    state = {"wall": time.perf_counter(), "sim": env.data.time}
    with viewer.launch_passive(env.model, env.data) as window:
        window.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        window.cam.trackbodyid = env.model.body("base").id
        window.cam.distance, window.cam.elevation, window.cam.azimuth = 1.5, -18.0, -60.0

        def tick(_c, _t):
            if not window.is_running():
                raise KeyboardInterrupt
            window.sync()
            ahead = (env.data.time - state["sim"]) / a.speed - (time.perf_counter() - state["wall"])
            if ahead > 0:
                time.sleep(ahead)

        try:
            m = climber.run(on_tick=tick, tick_every=2)
            print(f"sonuç: {'BAŞARILI' if m['success'] else 'başarısız: ' + str(m['fail'])}, "
                  f"süre {m['time_s']:.1f} s", flush=True)  # fmt: skip
        except KeyboardInterrupt:
            return 0
        while window.is_running():
            window.sync()
            time.sleep(0.05)
    return 0


if __name__ == "__main__":
    sys.exit(main())
