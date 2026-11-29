"""Watch the 16 cm stair training live (or replay it afterwards).

    python robot_learning/tools/flight16_watch.py            # live
    python robot_learning/tools/flight16_watch.py --replay   # replay the recording

Keys: 1-9 / [ ] pick a robot, F follow, O overview, P pause.
The status line per robot shows its current step label and the candidate
pose being tried ("aday 2/7"); during validation every robot climbs the
whole flight (ascent, then the backward descent) on its own.
"""

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

import apex_rl.flight16  # noqa: E402,F401  (registers the flight16 courses)
from apex_rl.course_observability import watch_stage  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--stage", type=Path, default=ROOT / "runs" / "flight16" / "live")
    p.add_argument("--replay", action="store_true")
    a = p.parse_args()
    manifest = a.stage / "manifest.json"
    while not manifest.exists():
        print(f"waiting for {manifest} (start flight16_train.py) …", flush=True)
        time.sleep(2.0)
    watch_stage(a.stage, live=not a.replay)
    return 0


if __name__ == "__main__":
    sys.exit(main())
