"""Watch the stair curriculum live: opens the height being trained now.

    python robot_learning/tools/stairs_watch.py            # newest height, live
    python robot_learning/tools/stairs_watch.py --cm 12    # that height (replays if finished)
    python robot_learning/tools/stairs_watch.py --cm 12 --one   # one robot climbing the trained sequence

Keys in the fleet view: 1-9 / [ ] pick a robot, F follow, O overview, P pause.
"""

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "runs" / "stairs"


def newest():
    best = None
    for m in RUNS.glob("*cm/live/manifest.json"):
        if best is None or m.stat().st_mtime > best.stat().st_mtime:
            best = m
    return best


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--cm", type=int, default=None)
    p.add_argument("--one", action="store_true", help="replay the trained sequence with one robot")
    a = p.parse_args()
    if a.cm is None:
        while (m := newest()) is None:
            print("waiting for the curriculum to start training ...", flush=True)
            time.sleep(3)
        cm = int(m.parents[1].name[:-2])
    else:
        cm = a.cm
    d = RUNS / f"{cm}cm"
    env = dict(os.environ, APEX_FLIGHT=str(cm), APEX_HW="2026-12", APEX_LIMITER=os.environ.get("APEX_LIMITER", "180,900"))
    print(f"{cm} cm", flush=True)
    if a.one:
        if not (d / "sequence-up.json").exists():
            print(f"{cm} cm henüz bitmedi (sequence-up.json yok). Canlı izlemek için: stairs_watch.py --cm {cm}",
                  flush=True)  # fmt: skip
            return 1
        cmd = [sys.executable, str(ROOT / "tools" / "flight16_replay.py"), str(d / "sequence-up.json"),
               "--com", "0.01", "--speed", "1"]  # fmt: skip
    else:
        done = (d / "train-up" / "report.json").exists()
        cmd = [sys.executable, str(ROOT / "tools" / "flight16_watch.py"), "--stage", str(d / "live")]
        if done:
            cmd.append("--replay")
    return subprocess.call(cmd, env=env)


if __name__ == "__main__":
    sys.exit(main())
