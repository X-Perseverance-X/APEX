"""Play a saved stair sequence in the MuJoCo viewer (one robot, real physics).

    python robot_learning/tools/flight16_replay.py runs/flight16_live_1203/sequence-up.json
    python robot_learning/tools/flight16_replay.py <sequence> --speed 2 --com 0.03

The camera follows the robot; drag to rotate, scroll to zoom. The current
step label is printed in the console. Space in the viewer pauses MuJoCo's
own display only; close the window to stop. For the 20 cm home flight set
APEX_FLIGHT=20 before starting (the sequence file names its course).
"""

import argparse
import math
import sys
import time
from pathlib import Path

import mujoco
from mujoco import viewer

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from apex_rl.flight16 import FlightEnv  # noqa: E402
from apex_rl.flight_sequence import SequenceRunner, load_frames  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("sequence", type=Path)
    p.add_argument("--com", type=float, default=0.03, help="forward COM offset, m")
    p.add_argument("--speed", type=float, default=3.0, help="playback speed vs real time")
    a = p.parse_args()
    meta, frames = load_frames(a.sequence)
    env = FlightEnv(meta["course"], randomize=False, com_forward_m=a.com)
    env.reset(seed=0)
    runner = SequenceRunner(env)
    state = {"label": None, "wall": time.perf_counter(), "sim": env.data.time}

    with viewer.launch_passive(env.model, env.data) as window:
        window.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        window.cam.trackbodyid = env.model.body("base").id
        window.cam.distance, window.cam.elevation, window.cam.azimuth = 1.6, -20.0, -60.0

        def tick(_runner, label):
            if not window.is_running():
                raise KeyboardInterrupt
            if label != state["label"]:
                state["label"] = label
                print(f"{env.data.time:7.1f} s  {label}", flush=True)
            window.sync()
            ahead = (env.data.time - state["sim"]) / a.speed - (time.perf_counter() - state["wall"])
            if ahead > 0:
                time.sleep(ahead)

        try:
            m = runner.run(frames, on_tick=tick, tick_every=5, give_up_deg=math.inf)
            print(f"bitti: düştü={m['fallen']}  en büyük eğim farkı {m['max_tilt_error_deg']:.1f}°",
                  flush=True)  # fmt: skip
        except KeyboardInterrupt:
            return 0
        while window.is_running():
            window.sync()
            time.sleep(0.05)
    return 0


if __name__ == "__main__":
    sys.exit(main())
