"""Plan the 16 cm flight: full ascent and descent, one checked leg move at a time.

Simulation only; writes JSON plans the sequence builder turns into joint
trajectories. Example:

    python robot_learning/tools/flight16_plan.py --direction up --output runs/flight16/plan-up.json
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

from apex_rl.ascent_planner import LegGeometry
from apex_rl.flight16 import FLIGHT16, FLIGHT16_DOWN, FLIGHT16_UP, FOOT_FOOTPRINT_M, FlightEnv
from apex_rl.flight_planner import FlightPlanner, RobotModel, Stairs, reverse_mirrored


def robot_model(env, com_shifts, torque_scale):
    """Static model of the robot with a set of centre-of-mass positions to satisfy."""
    env._set_com_forward(0.0)
    import mujoco

    mujoco.mj_forward(env.model, env.data)
    base = env._base_id
    rot = env.data.xmat[base].reshape(3, 3)
    com0 = rot.T @ (env.data.subtree_com[base] - env.data.qpos[:3])
    variants = [com0 + np.array([s, 0.0, 0.0]) for s in com_shifts]
    torque = env._leg_force_range[:, 1].copy() * torque_scale
    weight = float(env.model.body_mass.sum() * abs(env.model.opt.gravity[2]))
    geom = LegGeometry.from_env(env)
    sole = geom.radius  # foot point above the tread (foot-tip capsule radius)
    geom.radius = max(sole, getattr(env, "footprint_m", FOOT_FOOTPRINT_M))  # horizontal clearance
    return RobotModel(geom, torque, variants, weight, sole=sole)


def to_json(value):
    if isinstance(value, np.ndarray):
        return value.round(5).tolist()
    if isinstance(value, dict):
        return {k: to_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_json(v) for v in value]
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    return value


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--direction", choices=("up", "down"), required=True)
    p.add_argument("--com", type=float, nargs="+", default=[0.0, 0.03, 0.06],
                   help="whole-robot centre-of-mass forward shifts (m) that must all hold")
    p.add_argument("--torque-scale", type=float, default=1.0)
    p.add_argument("--com-inset", type=float, default=0.030,
                   help="centre of mass at least this far inside the support polygon (m)")
    p.add_argument("--torque-use", type=float, default=1.0,
                   help="static torque estimate / servo limit allowed (planner default 1.15)")
    p.add_argument("--goal-level", type=int, default=FLIGHT16.risers)
    p.add_argument("--start", default="0,4;-1,4;-1,0", help="level,frac-index per pair")
    p.add_argument("--budget-s", type=float, default=5400)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--no-two-pose", action="store_true",
                   help="every leg move with one body pose (no hover while the body shifts)")
    p.add_argument("--gait", choices=("spread", "gather", "mixed"), default="spread",
                   help="spread: the pairs stand on consecutive treads (front one tread "
                        "above the middle, rear one below); gather: all six soles meet "
                        "on each tread (the 2026-11-29 plan); mixed: front and middle "
                        "pairs share a tread, the rear pair one below (20 cm flight)")
    p.add_argument("--gather-cost", type=float, default=3.0,
                   help="spread gait: search cost of a state with all soles on one tread")
    p.add_argument("--swing-knee-min-deg", type=float, default=None,
                   help="a swinging (unloaded) knee may fold to this angle, deg "
                        "(default: the stance limit, -146; command stop -149)")
    p.add_argument("--swing-margin-deg", type=float, default=None,
                   help="joint margin of a swinging leg, deg (default: the stance margin, 4)")
    p.add_argument("--link-margin", type=float, default=None,
                   help="clearance beyond the curved femur/tibia CAD surfaces, m "
                        "(ascent_planner.LINK_MARGIN, default 0.006)")
    p.add_argument("--tibia-clearance", type=float, default=None,
                   help="tibia clearance to the steps, m (ascent_planner default 0.030)")
    a = p.parse_args()
    course = FLIGHT16_UP if a.direction == "up" else FLIGHT16_DOWN
    env = FlightEnv(course, randomize=False)
    env.reset(seed=0)
    robot = robot_model(env, a.com, a.torque_scale)
    if a.direction == "down":
        robot = robot.mirrored()
    stairs = Stairs(FLIGHT16.rise_m, FLIGHT16.tread_m, FLIGHT16.risers, FLIGHT16.nosing_m)
    import math

    import apex_rl.ascent_planner as ascent_planner

    if a.swing_knee_min_deg is not None:
        ascent_planner.SWING_KNEE_MIN = math.radians(a.swing_knee_min_deg)
    if a.swing_margin_deg is not None:
        ascent_planner.SWING_JOINT_MARGIN = math.radians(a.swing_margin_deg)
    if a.link_margin is not None:
        import apex_rl.ascent_planner as ascent_planner

        ascent_planner.LINK_MARGIN = a.link_margin
    if a.tibia_clearance is not None:
        import apex_rl.ascent_planner as ascent_planner

        ascent_planner.TIBIA_CLEARANCE = a.tibia_clearance
    planner = FlightPlanner(stairs, robot, log=lambda m: print(m, flush=True),
                            com_inset=a.com_inset, torque_use=a.torque_use,
                            two_pose=not a.no_two_pose,
                            gather_cost=a.gather_cost if a.gait != "gather" else 0.0)  # fmt: skip
    start = tuple(tuple(int(v) for v in part.split(",")) for part in a.start.split(";"))
    t0 = time.time()
    n = a.goal_level
    templates = [(4, 2, 0), (4, 3, 1), (4, 2, 1), (3, 2, 0), (4, 3, 0), (3, 1, 0), (4, 1, 0)]
    last = ((n + 1, 4), (n, 4), (n, 0))
    chain_states, chain_moves = [start], []
    current = start
    spread = [(2, 2, 2), (1, 1, 1), (3, 3, 3), (2, 2, 1), (2, 1, 1), (3, 2, 2), (1, 2, 2),
              (2, 3, 3), (3, 3, 2), (1, 1, 2)]  # fmt: skip
    segments = n + 1 if a.gait in ("gather", "mixed") else n + 2
    for k in range(1, segments + 1):
        if k == segments:
            goals = [last]
        elif a.gait == "gather":
            goals = [tuple((k, t) for t in tpl) for tpl in templates]
        elif a.gait == "mixed":
            goals = [((k, fa), (k, fb), (k - 1, fc)) for fa, fb, fc in templates]
        else:
            # front pair on level k, middle one level lower, rear two lower
            goals = [((k, fa), (k - 1, fb), (k - 2, fc)) for fa, fb, fc in spread]
        for goal in goals:
            if planner.stand(goal) is None:
                continue
            result, took = planner.search(current, goal, budget_s=a.budget_s)
            print(f"segment -> level {k} goal {goal}: {'ok' if result else 'failed'} "
                  f"({took:.0f}s, {len(planner.move_cache)} moves cached)", flush=True)
            if result:
                chain_states += result["states"][1:]
                chain_moves += result["moves"]
                current = goal
                break
        else:
            result = None
            break
    if result is not None:
        result = {"states": chain_states, "moves": chain_moves}
    took = time.time() - t0
    if result is None:
        print(f"no plan found ({took:.0f}s)", flush=True)
        return 2
    steps = planner.detailed(result)
    if a.direction == "down":
        # x stored as -x_up; the sequence builder adds the course mirror point.
        steps = reverse_mirrored(steps, 0.0)
        states = list(reversed(result["states"]))
    else:
        states = result["states"]
    plan = {
        "found": True,
        "direction": a.direction,
        "course": course,
        # course x = x + edge_x (up) or x + mirror point (down, x stored as -x_up)
        "frame": "up" if a.direction == "up" else "mirrored-up",
        "stairs": vars(stairs) if hasattr(stairs, "__dict__") else stairs.__dict__,
        "com_shifts_m": a.com,
        "torque_scale": a.torque_scale,
        "com_inset": a.com_inset,
        "torque_use": a.torque_use,
        "states": states,
        "steps": steps,
        "search_s": round(time.time() - t0, 1),
    }
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(to_json(plan)), encoding="utf-8")
    print(f"{len(steps)} leg moves -> {a.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
