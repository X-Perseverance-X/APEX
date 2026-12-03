"""Stair-height curriculum, 1 cm at a time, unattended (2026-12-03).

    python robot_learning/tools/stairs_curriculum.py                    # 10 -> 20 cm
    python robot_learning/tools/stairs_curriculum.py --start-cm 13 --end-cm 15

Per height (the home flight's straight part: 27 cm treads, 2 cm nosing, 5 risers):
  1. plan   flight16_plan.py, spread gait (the pairs on different treads, never
            all six soles on one tread), COM 0/1/2 cm must all hold;
  2. train  flight16_train.py: 6 randomised robots tune every move, then
            ``--validate`` held-out robots climb the whole flight.
The height passes with >= ``--pass-rate`` of the held-out climbs; otherwise
the curriculum stops and writes why. Watch a height live while it trains
(``flight16_watch.py --stage runs/stairs/<cm>cm/live``) or afterwards
(``flight16_replay.py runs/stairs/<cm>cm/sequence-up.json``, APEX_FLIGHT=<cm>).

Simulation settings (environment variables for the child processes):
  APEX_HW=2026-12        BLS3235/DS3240 at 75 % of stall, 4-5 kg, coxa play
  APEX_LIMITER=180,900   firmware limiter raised to 180 deg/s, 900 deg/s^2
"""

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--start-cm", type=int, default=10)
    p.add_argument("--end-cm", type=int, default=20)
    p.add_argument("--limiter", default="180,900")
    p.add_argument("--workers", type=int, default=6)
    p.add_argument("--validate", type=int, default=12)
    p.add_argument("--pass-rate", type=float, default=0.83)
    p.add_argument("--plan-budget-s", type=float, default=1800)
    p.add_argument("--out", type=Path, default=ROOT / "runs" / "stairs")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    logf = (a.out / "log.txt").open("a", encoding="utf-8")

    def log(msg):
        line = f"{time.strftime('%H:%M:%S')} {msg}"
        print(line, flush=True)
        logf.write(line + "\n")
        logf.flush()

    py = sys.executable
    log(f"stairs curriculum {a.start_cm}->{a.end_cm} cm, limiter {a.limiter}")
    for cm in range(a.start_cm, a.end_cm + 1):
        env = dict(os.environ, APEX_FLIGHT=str(cm), APEX_HW="2026-12", APEX_LIMITER=a.limiter,
                   PYTHONIOENCODING="utf-8")  # fmt: skip
        d = a.out / f"{cm}cm"
        d.mkdir(parents=True, exist_ok=True)
        plan = d / "plan-up.json"
        t0 = time.time()
        if not plan.exists():
            log(f"== {cm} cm: planning")
            with (d / "plan.log").open("w", encoding="utf-8") as f:
                r = subprocess.run([py, str(TOOLS / "flight16_plan.py"), "--direction", "up", "--gait", "spread",
                                    "--com", "0.0", "0.01", "0.02", "--torque-use", "0.85",
                                    "--com-inset", "0.02", "--budget-s", str(a.plan_budget_s),
                                    "--output", str(plan)], env=env, stdout=f, stderr=subprocess.STDOUT)  # fmt: skip
            if r.returncode != 0 or not plan.exists():
                log(f"STOP at {cm} cm: no plan with the pairs on separate treads (see {d / 'plan.log'})")
                return 1
        moves = len(json.loads(plan.read_text(encoding="utf-8"))["steps"])
        log(f"{cm} cm: plan {moves} leg moves ({time.time() - t0:.0f} s); training")
        with (d / "train.log").open("w", encoding="utf-8") as f:
            r = subprocess.run([py, str(TOOLS / "flight16_train.py"), "--variant", "up",
                                "--workers", str(a.workers), "--validate", str(a.validate),
                                "--com-range", "0.0", "0.02", "--settle", "0.08",
                                "--plan", str(plan), "--runs", str(d)], env=env, stdout=f,
                               stderr=subprocess.STDOUT)  # fmt: skip
        report = d / "train-up" / "report.json"
        ok = n = 0
        val = {}
        if r.returncode == 0 and report.exists():
            val = json.loads(report.read_text(encoding="utf-8")).get("validation", {}).get("up", {})
            ok, n = int(val.get("successes", 0)), int(val.get("episodes", 0))
        else:
            log(f"{cm} cm: per-move training gave up (see {d / 'train.log'})")
        if n == 0 or ok < a.pass_rate * n:
            # fall back to the untuned sequence; keep whichever climbs better
            log(f"{cm} cm: testing the untuned sequence on {a.validate} robots")
            tmp = d / "sequence-untuned.json"
            with (d / "untuned.log").open("w", encoding="utf-8") as f:
                subprocess.run([py, str(TOOLS / "flight16_sequence.py"), "--variant", "up",
                                "--episodes", str(a.validate), "--seed", str(700000 + cm),
                                "--settle", "0.08", "--com-plan", "0.0", "0.01", "0.02",
                                "--com-range", "0.0", "0.02", "--plan", str(plan), "--output", str(tmp)],
                               env=env, stdout=f, stderr=subprocess.STDOUT)  # fmt: skip
            res_file = tmp.with_suffix(".results.json")
            if res_file.exists():
                res = [x for x in json.loads(res_file.read_text(encoding="utf-8")) if x.get("seed") is not None]
                u_ok = sum(1 for x in res if x["success"])
                log(f"{cm} cm: untuned {u_ok}/{len(res)} vs tuned {ok}/{n}")
                if u_ok > ok or n == 0:
                    ok, n = u_ok, len(res)
                    val = {"successes": ok, "episodes": n, "falls": sum(1 for x in res if x["fallen"]),
                           "aborts": [x["abort"] for x in res if x.get("abort")], "source": "untuned"}  # fmt: skip
                    (d / "sequence-up.json").write_bytes(tmp.read_bytes())
        seq = d / "sequence-up.json"
        minutes = None
        if seq.exists():
            frames = json.loads(seq.read_text(encoding="utf-8"))["frames"]
            minutes = round((frames[-1]["t"] - frames[0]["t"]) / 60.0, 1)
        row = {"cm": cm, "moves": moves, "success": ok, "of": n, "falls": val.get("falls"),
               "aborts": val.get("aborts"), "climb_min": minutes, "time": time.strftime("%Y-%m-%d %H:%M")}  # fmt: skip
        with (a.out / "progress.json").open("a", encoding="utf-8") as f:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")
        log(f"{cm} cm: {ok}/{n} held-out climbs, {minutes} min per climb, {moves} moves; aborts {val.get('aborts')}")
        if n == 0 or ok < a.pass_rate * n:
            log(f"STOP at {cm} cm: below {a.pass_rate:.0%}")
            return 1
        log(f"PASS {cm} cm")
    log("curriculum done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
