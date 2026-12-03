"""Height curriculum for the continuous-gait climber (runs unattended).

    python robot_learning/tools/climb_curriculum.py                 # 10 -> 20 cm
    python robot_learning/tools/climb_curriculum.py --start-cm 12 --end-cm 14

For every rise (1 cm steps): tune the gait (CEM, warm start from the previous
height), then validate the best gait on ``--validate`` held-out randomised
robots (COM 0-2 cm, 4-5 kg, 6.5-8.4 V, friction, servo strength, coxa play,
stair errors). A height passes with >= ``--pass-rate`` clean climbs and no
chassis/camera contact; otherwise it gets up to ``--rounds`` more tuning
rounds, then the curriculum stops and says why.

Output in ``--out`` (default robot_learning/runs/climb): progress.json (one
line per height), gait-<cm>cm.json (best parameters + history), log.txt.
Watch a result:  python robot_learning/tools/climb_replay.py --cm 12
"""

import argparse
import json
import multiprocessing as mp
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from apex_rl.climb.gait import GaitParams  # noqa: E402
from apex_rl.climb.optimize import optimise, rollout  # noqa: E402

START = GaitParams(reach_m=0.16, stride_m=0.06, swing_frac=0.12, cycle_s=4.0, bulge_m=0.03,
                   hip_over_crest_m=0.09, pitch_gain=0.8)  # fmt: skip


def validate(course, params, n, seed, workers, speed, accel):
    jobs = [(course, params.vector(), seed + i, speed, accel) for i in range(n)]
    with mp.get_context("spawn").Pool(workers) as pool:
        res = pool.map(rollout, jobs)
    ok = [r for r in res if r["success"]]
    return {
        "success": len(ok), "of": n,
        "chassis": sum(1 for r in res if r.get("fail") == "gövde basamağa değdi"),
        "fails": sorted({str(r.get("fail")) for r in res if not r["success"]}),
        "mean_time_s": round(sum(r["time_s"] for r in ok) / max(len(ok), 1), 1),
        "samples_failed": [r.get("sample") for r in res if not r["success"]][:5],
    }  # fmt: skip


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--start-cm", type=int, default=10)
    p.add_argument("--end-cm", type=int, default=20)
    p.add_argument("--gens", type=int, default=25)
    p.add_argument("--pop", type=int, default=24)
    p.add_argument("--robots", type=int, default=4)
    p.add_argument("--rounds", type=int, default=3)
    p.add_argument("--validate", type=int, default=20)
    p.add_argument("--pass-rate", type=float, default=0.9)
    p.add_argument("--workers", type=int, default=max(1, mp.cpu_count() - 2))
    p.add_argument("--speed", type=float, default=120.0, help="firmware limiter deg/s (sim)")
    p.add_argument("--accel", type=float, default=600.0, help="firmware limiter deg/s^2 (sim)")
    p.add_argument("--out", type=Path, default=ROOT / "runs" / "climb")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    logf = (a.out / "log.txt").open("a", encoding="utf-8")

    def log(msg):
        line = f"{time.strftime('%H:%M:%S')} {msg}"
        print(line, flush=True)
        logf.write(line + "\n")
        logf.flush()

    from apex_rl.flight16 import FlightEnv

    params = START
    prev = sorted(a.out.glob("gait-*cm.json"))
    for f in prev:  # resume: start from the highest finished height below start
        cm = int(f.stem.split("-")[1][:-2])
        if cm < a.start_cm:
            params = GaitParams(**json.loads(f.read_text(encoding="utf-8"))["best"])
    log(f"curriculum {a.start_cm}->{a.end_cm} cm, {a.workers} workers, limiter {a.speed} deg/s")
    for cm in range(a.start_cm, a.end_cm + 1):
        course = f"stairs{cm}-up-5"
        kin = FlightEnv(course, randomize=False, com_forward_m=0.01, hardware="2026-12")
        kin.reset(seed=0)
        passed = False
        for rnd in range(a.rounds + 1):
            log(f"== {cm} cm, tuning round {rnd + 1}")
            params, score, _ = optimise(course, params, generations=a.gens, pop=a.pop, robots=a.robots,
                                        workers=a.workers, speed=a.speed, accel=a.accel,
                                        seed=1000 * cm + rnd, log=log, kin_env=kin,
                                        out=a.out / f"gait-{cm}cm.json")  # fmt: skip
            val = validate(course, params, a.validate, 900000 + 1000 * cm, a.workers, a.speed, a.accel)
            log(f"{cm} cm validation: {val['success']}/{val['of']} clean, chassis {val['chassis']}, "
                f"mean {val['mean_time_s']} s, fails {val['fails']}")  # fmt: skip
            row = {"cm": cm, "round": rnd + 1, "score": round(float(score), 2), **val,
                   "params": params.as_dict(), "time": time.strftime("%Y-%m-%d %H:%M")}  # fmt: skip
            with (a.out / "progress.json").open("a", encoding="utf-8") as f:
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
            if val["success"] >= a.pass_rate * a.validate and val["chassis"] == 0:
                passed = True
                break
        if not passed:
            log(f"STOP at {cm} cm: below {a.pass_rate:.0%} after {a.rounds + 1} rounds")
            return 1
        log(f"PASS {cm} cm")
    log("curriculum done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
