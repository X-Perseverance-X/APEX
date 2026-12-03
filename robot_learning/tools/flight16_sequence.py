"""Build the stair joint sequence from a plan, check it, and run it in MuJoCo.

Variants:
  up    plan-up.json on flight16-up-8 (floor -> landing)
  down  plan-down.json on flight16-down-8 (landing -> floor, facing downhill)
  back  the ascent sequence reversed on flight16-back-8 (landing -> floor,
        walking backwards, facing up the stairs)

    python robot_learning/tools/flight16_sequence.py --variant up --episodes 4
"""

import argparse
import json
import statistics
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from flight16_plan import robot_model  # noqa: E402

from apex_rl.flight16 import FLIGHT16, FLIGHT16_BACK, FLIGHT16_DOWN, FLIGHT16_UP, STAND_FRONT_X, FlightEnv  # noqa: E402
from apex_rl.ascent_planner import check_swing  # noqa: E402
from apex_rl.flight_planner import MIRROR, POSE_GRID, FlightPlanner, Stairs  # noqa: E402
from apex_rl.flight_sequence import (  # noqa: E402
    SequenceParams, build_sequence, run_sequence, save_frames, stand_body, stand_feet,
)

RUNS = Path(__file__).resolve().parents[1] / "runs" / "flight16"
COURSE = {"up": FLIGHT16_UP, "down": FLIGHT16_DOWN, "back": FLIGHT16_BACK}
PLAN = {"up": "plan-up.json", "down": "plan-down.json", "back": "plan-up.json"}
GOAL = {"up": FLIGHT16.risers, "down": 0, "back": 0}
# A re-chosen pose must keep more margin than the plan's minimum (2 cm, 1.15).
REFINE_COM_INSET = 0.035
REFINE_TORQUE_USE = 1.0
REFOOT_MIN_M = 0.04  # re-foot a sole only if it is this far from its target


class Frame:
    """Static checks of the plan in the course frame.

    Up and backwards: the planner frame is the course shifted by the first
    nosing. Forward descent: the planner checks the front/rear mirrored robot
    climbing the x-mirrored flight, so points, legs and pitch are mirrored.
    """

    def __init__(self, env, direction, com):
        stairs = Stairs(FLIGHT16.rise_m, FLIGHT16.tread_m, FLIGHT16.risers, FLIGHT16.nosing_m)
        robot = robot_model(env, com, 1.0)
        self.mirrored = direction == "down"
        self.geom = robot.geom
        self.planner = FlightPlanner(stairs, robot.mirrored() if self.mirrored else robot,
                                     log=lambda *_: None)  # fmt: skip
        self.c = env.course._mirror_c if self.mirrored else env.course.edge_x

    def pts(self, p):
        q = np.array(p, float).copy()
        q[..., 0] = self.c - q[..., 0] if self.mirrored else q[..., 0] - self.c
        return q

    def back(self, p):
        q = np.array(p, float).copy()
        q[..., 0] = self.c - q[..., 0] if self.mirrored else q[..., 0] + self.c
        return q

    def feet(self, feet):
        return self.pts(feet[MIRROR] if self.mirrored else feet)

    def leg(self, leg):
        return MIRROR[leg] if self.mirrored else leg

    def mask(self, stance):
        return stance[MIRROR] if self.mirrored else stance

    def pitch(self, pitch):
        return -pitch if self.mirrored else pitch

    def swing_ok(self, leg, path, body, pitch, others):
        if self.mirrored:
            return False  # forward descent keeps shift-then-step
        res = check_swing(self.geom, leg, self.pts(path), self.pts(body), pitch,
                          self.pts(others), self.planner.steps)  # fmt: skip
        return res.feasible

    def ok(self, feet, stance, body, pitch, **margins):
        b, p = self.pts(body), self.pitch(pitch)
        return self.planner.chassis_clear(b, p) and self.planner.stance_ok(
            self.feet(feet), self.mask(stance), b, p, **margins
        )


def make_checker_and_refoot(env, direction, com):
    """Checks for body shifts, and the flat re-foot moves at both ends."""
    frame = Frame(env, direction, com)
    stairs = Stairs(FLIGHT16.rise_m, FLIGHT16.tread_m, FLIGHT16.risers, FLIGHT16.nosing_m)
    flat = FlightPlanner(stairs, robot_model(env, com, 1.0), log=lambda *_: None)
    if direction == "up":
        shift = np.array([env.course.edge_x, 0.0, 0.0])  # course = planner + shift
    else:
        flat.steps = []  # flat landing/floor; the drop ahead is not an obstacle
        shift = np.zeros(3)

    def checker(feet, stance, body, pitch):
        return frame.ok(feet, stance, body, pitch)

    def swing(leg, path, body, pitch, others):
        return frame.swing_ok(leg, path, body, pitch, others)

    checker.swing = swing

    def refoot(builder, target, where):
        body, pitch, feet = builder.state
        if target is None:
            # Keep the rear soles where they are (they stand close to the last
            # nosing); the front and middle pairs step out to the STAND footprint.
            rear = feet[[2, 5], 0].mean()
            level_z = float(np.median(feet[:, 2])) + 0.0015 - env.config["foot_radius_m"]
            final_body = stand_body(env, rear + STAND_FRONT_X, level_z)
            target = stand_feet(env, final_body)
        else:
            final_body = None
        target = np.asarray(target, float)
        # Re-foot only soles that are far from where the plan wants them: a few
        # centimetres are taken up by the leg's own first plan move (it lifts
        # from where it stands), so the start is not six extra steps (2026-12-03).
        todo = [leg for leg in range(6) if np.linalg.norm(target[leg] - feet[leg]) > REFOOT_MIN_M]
        tries = 0
        while todo:
            tries += 1
            if tries > 30:
                raise RuntimeError(f"re-foot ({where}) found no checked move for {todo}")
            todo.sort(key=lambda leg: -np.linalg.norm(target[leg] - feet[leg]))
            moved = False
            for leg in todo:
                stance = np.ones(6, bool)
                stance[leg] = False
                detail = flat.holds(feet - shift, stance, (leg, target[leg] - shift),
                                    prefer=(builder.state[0] - shift, builder.state[1]))  # fmt: skip
                if detail is None:
                    continue
                builder.body_to(detail["body"] + shift, detail["pitch"], f"{where} hazırlık")
                builder.swing(leg, detail["path"] + shift, f"{where} hazırlık {leg}")
                feet = builder.state[2]
                todo.remove(leg)
                moved = True
                break
            if not moved:
                leg = todo[0]
                half = feet[leg] + 0.5 * (target[leg] - feet[leg])
                stance = np.ones(6, bool)
                stance[leg] = False
                detail = flat.holds(feet - shift, stance, (leg, half - shift),
                                    prefer=(builder.state[0] - shift, builder.state[1]))  # fmt: skip
                if detail is None:
                    raise RuntimeError(f"re-foot ({where}) leg {leg} not movable")
                builder.body_to(detail["body"] + shift, detail["pitch"], f"{where} hazırlık")
                builder.swing(leg, detail["path"] + shift, f"{where} hazırlık {leg}")
                feet = builder.state[2]
        if final_body is not None:
            builder.body_to(final_body, 0.0, "son STAND")
        return builder

    return checker, refoot


def make_refiner(env, direction, com):
    """Re-choose each single-pose step's body pose nearest to the current one.

    Same static checks as the plan (all centre-of-mass variants, the swing
    path) with more margin (``REFINE_*``). Less body motion between legs
    shortens the sequence considerably.
    """
    frame = Frame(env, direction, com)
    planner = frame.planner

    def refine(builder, st):
        body, pitch, feet = builder.state
        pf = frame.feet(feet)
        pleg = frame.leg(st["leg"])
        pbody, ppitch = frame.pts(body), frame.pitch(pitch)
        path = frame.pts(builder.raised_path(st["path"]))
        stance = np.ones(6, bool)
        stance[pleg] = False
        centre = pf[stance].mean(axis=0)
        side = -1.0 if pleg < 3 else 1.0
        nb = pf[[n for n in (pleg - 1, pleg + 1) if 0 <= n < 6 and n // 3 == pleg // 3]]

        def cost(b, p):
            return (abs(b[0] - pbody[0]) + abs(b[1] - pbody[1]) + 1.5 * abs(b[2] - pbody[2])
                    + 0.25 * abs(p - ppitch))  # fmt: skip

        planned = cost(frame.pts(st["body"]), frame.pitch(st["pitch"]))
        cands = []
        for (bx, h, pp) in POSE_GRID:
            for dy in (0.0, 0.03, 0.06):
                cand = np.array([centre[0] + bx, -side * dy, centre[2] + h])
                cands.append((cost(cand, pp), cand, pp))
        cands.sort(key=lambda x: x[0])
        for value, cand, pp in cands:
            if value >= planned - 1e-6:
                return st
            if not planner.chassis_clear(cand, pp) or not planner.stance_ok(
                pf, stance, cand, pp, com_inset=REFINE_COM_INSET, torque_use=REFINE_TORQUE_USE
            ):
                continue
            if not check_swing(frame.geom, pleg, path, cand, pp, nb, planner.steps).feasible:
                continue
            new = dict(st)
            new["body"], new["pitch"] = frame.back(cand), frame.pitch(pp)
            return new
        return st

    return refine


def build(variant, params, com_plan, plan_path=None):
    direction = "down" if variant == "down" else "up"
    plan = json.loads(Path(plan_path or RUNS / PLAN[variant]).read_text(encoding="utf-8"))
    course = COURSE["up" if variant == "back" else variant]
    env = FlightEnv(course, randomize=False)
    env.reset(seed=0)
    checker, refoot = make_checker_and_refoot(env, direction, com_plan)
    refine = make_refiner(env, direction, com_plan)
    builder = build_sequence(env, plan, params, refoot=refoot, checker=checker, refine=refine)
    print(f"{builder.refined} of {len(builder.steps)} steps re-posed nearer the previous pose")
    frames = builder.frames
    if variant == "back":
        # Walking down backwards replays the ascent backwards in time.
        frames = [(t, q, p, lb) for (t, _, _, _), (_, q, p, lb) in zip(frames, reversed(frames))]
    return frames, builder.unchecked_shifts


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--variant", choices=tuple(COURSE), required=True)
    p.add_argument("--episodes", type=int, default=3)
    p.add_argument("--seed", type=int, default=20261129)
    p.add_argument("--nominal", action="store_true", help="also run one unrandomised episode")
    p.add_argument("--speed", type=float, default=SequenceParams().speed_deg_s,
                   help="peak joint speed, deg/s (default 87.5 %% of the firmware limiter)")
    p.add_argument("--crest-extra", type=float, default=0.0)
    p.add_argument("--press", type=float, default=0.0)
    p.add_argument("--settle", type=float, default=0.25)
    p.add_argument("--com-plan", type=float, nargs="+", default=[0.0, 0.03, 0.06])
    p.add_argument("--output", type=Path)
    p.add_argument("--probe", type=float, default=0.0,
                   help="foot-switch touchdown: probe this far below each planned tread, m (0 = open loop)")
    p.add_argument("--rise-err", type=float, default=None, help="per-riser height error range, m (default 0.004)")
    p.add_argument("--com-range", type=float, nargs=2, default=None,
                   help="randomised COM range of the test robots, m (default: FlightRandomization's)")
    p.add_argument("--plan", type=Path, default=None, help="plan file (default runs/flight16/plan-<variant>.json)")
    a = p.parse_args()
    params = SequenceParams(speed_deg_s=a.speed, crest_extra_m=a.crest_extra, press_m=a.press,
                            settle_s=a.settle, probe_m=a.probe)  # fmt: skip
    t0 = time.time()
    frames, unchecked = build(a.variant, params, a.com_plan, a.plan)
    print(f"{len(frames)} frames, {frames[-1][0] / 60:.1f} min, unchecked body shifts {unchecked}, "
          f"built in {time.time() - t0:.0f}s", flush=True)
    out = a.output or RUNS / f"sequence-{a.variant}.json"
    save_frames(out, frames, {"variant": a.variant, "course": COURSE[a.variant],
                              "params": params.to_dict(), "unchecked_shifts": unchecked})  # fmt: skip
    results = []
    runs = ([("nominal", None)] if a.nominal else []) + [("seed", a.seed + i) for i in range(a.episodes)]
    for kind, seed in runs:
        env = FlightEnv(COURSE[a.variant], randomize=kind == "seed")
        import dataclasses as _dc
        if a.rise_err is not None:
            env.randomization = _dc.replace(env.randomization, rise_m=a.rise_err)
        if a.com_range is not None:
            env.randomization = _dc.replace(env.randomization, com_forward_m=tuple(a.com_range))
        env.reset(seed=seed or 0)
        t1 = time.time()
        m = run_sequence(env, frames, goal_level=GOAL[a.variant])
        m["seed"], m["sample"], m["wall_s"] = seed, env.sample, round(time.time() - t1, 1)
        results.append(m)
        print(json.dumps({k: m[k] for k in ("seed", "success", "fallen", "abort", "last_label",
                          "max_tilt_error_deg", "chassis_contact_s", "feet_on_goal", "sim_time_s",
                          "wall_s", "max_servo_load")} | {"touchdown": m.get("touchdown")} | {"sample": {k: v for k, v in m["sample"].items()
                          if "err" not in k}}), flush=True)  # fmt: skip
    ok = [r for r in results if r["seed"] is not None]
    if ok:
        print(f"success {sum(r['success'] for r in ok)}/{len(ok)}, falls {sum(r['fallen'] for r in ok)}, "
              f"aborts {sum(bool(r['abort']) for r in ok)}, median tilt err "
              f"{statistics.median(r['max_tilt_error_deg'] for r in ok):.1f}")
    (out.with_suffix(".results.json")).write_text(json.dumps(results, default=float), encoding="utf-8")


if __name__ == "__main__":
    main()
