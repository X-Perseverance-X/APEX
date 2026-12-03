"""Tune GaitParams for one stair height: kinematic screen + physics rollouts (CEM).

Score of a parameter vector (higher is better):
  * kinematic screen (no physics): every 0.1 s of the reference, each leg's
    IK must reach with joint margin; failures are penalised heavily;
  * physics: the gait is played on ``robots`` randomised robots (friction,
    mass, COM 0-2 cm, supply voltage, servo strength, stair errors). Per
    robot: +100 for a clean climb, else progress up the flight; minus time;
    hard failures (chassis/camera contact, tilt, fall) end the rollout.
"""

from __future__ import annotations

import json
import math
import multiprocessing as mp
import time
from dataclasses import fields

import numpy as np

from ..ascent_planner import rotation, world_to_leg
from .gait import ClimbGait, GaitParams

BOUNDS = {
    "cycle_s": (0.8, 4.0),
    "swing_frac": (0.10, 0.33),
    "stride_m": (0.04, 0.18),
    "body_h": (-0.05, 0.05),
    "pitch_gain": (0.0, 1.2),
    "lead_s": (0.0, 1.6),
    "hip_over_crest_m": (0.04, 0.16),
    "clearance_m": (0.012, 0.07),
    "retreat_m": (0.0, 0.035),
    "lift_frac": (0.18, 0.45),
    "land_frac": (0.18, 0.45),
    "nose_margin_m": (0.008, 0.06),
    "riser_margin_m": (0.015, 0.07),
    "front_dx_m": (-0.07, 0.07),
    "mid_dx_m": (-0.07, 0.07),
    "rear_dx_m": (-0.07, 0.07),
    "reach_m": (0.14, 0.25),
    "bulge_m": (0.0, 0.045),
    "ramp_cycles": (0.3, 2.0),
}
NAMES = [f.name for f in fields(GaitParams)]
LO = np.array([BOUNDS[n][0] for n in NAMES])
HI = np.array([BOUNDS[n][1] for n in NAMES])


def clip(v):
    return np.minimum(np.maximum(v, LO), HI)


def kin_score(env, params, dt=0.1):
    """(failures, worst margin) of the reference's IK."""
    g = ClimbGait(env, params)
    b = g.builder
    fails, worst = 0, np.inf
    for t in np.arange(0.0, g.t_end, dt):
        body, pitch, feet, _, _ = g.state(t)
        rot = rotation(pitch)
        for leg in range(6):
            tgt = b._sole_target(leg, feet[leg], body, rot) if b.tip is not None else feet[leg]
            p = world_to_leg(b.geom, leg, tgt, body, rot)
            _, reach, margin = b.geom.ik(leg, p, knee_min=math.radians(-149.0), need=math.radians(1.0))
            m = float(np.min(margin))
            worst = min(worst, m)
            fails += 0 if reach else 1
    return fails, worst, g.t_end


# ------------------------------------------------------------------ workers
_ENVS = {}


def _env(course, seed):
    from ..flight16 import FlightEnv, FlightRandomization

    key = course
    if key not in _ENVS:
        r = FlightRandomization(com_forward_m=(0.0, 0.02), supply_v=(6.5, 8.4))
        _ENVS[key] = FlightEnv(course, randomize=True, randomization=r, hardware="2026-12")
    env = _ENVS[key]
    env.reset(seed=int(seed))
    return env


def rollout(args):
    course, vec, seed, speed, accel = args
    from .run import Climber

    env = _env(course, seed)
    params = GaitParams.from_vector(vec)
    try:
        c = Climber(env, params, speed=speed, accel=accel)
        m = c.run()
    except Exception as exc:  # a broken reference is just a bad candidate
        return {"success": False, "fail": f"hata: {exc}", "progress": 0.0, "time_s": 999.0}
    g = c.gait
    x = float(env.data.qpos[0])
    m["progress"] = float(np.clip((x - g.body0[0]) / max(g.goal_x - g.body0[0], 1e-6), 0, 1))
    m["sample"] = env.sample
    return m


def score_one(metrics):
    s = 0.0
    for m in metrics:
        if m["success"]:
            s += 100.0 - 0.6 * m["time_s"] - 20.0 * m.get("shin_s", 0.0) - 5.0 * m.get("waits_s", 0.0)
        else:
            s += 60.0 * m.get("progress", 0.0) - 20.0 - 2.0 * m.get("shin_s", 0.0)
    return s / max(len(metrics), 1)


class CEM:
    def __init__(self, mean, sigma_frac=0.15, elite=0.25, seed=0):
        self.mean = clip(np.asarray(mean, float))
        self.sigma = (HI - LO) * sigma_frac
        self.elite = elite
        self.rng = np.random.default_rng(seed)

    def ask(self, n):
        return [clip(self.mean + self.sigma * self.rng.standard_normal(len(self.mean))) for _ in range(n)]

    def tell(self, cands, scores):
        order = np.argsort(scores)[::-1]
        k = max(2, int(len(cands) * self.elite))
        elite = np.array([cands[i] for i in order[:k]])
        self.mean = 0.7 * elite.mean(axis=0) + 0.3 * self.mean
        self.sigma = np.maximum(0.7 * elite.std(axis=0) + 0.3 * self.sigma, (HI - LO) * 0.01)


def optimise(course, start: GaitParams, *, generations=20, pop=24, robots=4, workers=None,
             speed=120.0, accel=600.0, seed=0, log=print, kin_env=None, out=None):  # fmt: skip
    """CEM over GaitParams. Returns (best params, best score, history)."""
    workers = workers or max(1, mp.cpu_count() - 1)
    cem = CEM(start.vector(), seed=seed)
    best, best_score, hist = start.vector(), -np.inf, []
    rng = np.random.default_rng(seed + 1)
    ctx = mp.get_context("spawn")
    with ctx.Pool(workers) as pool:
        for gen in range(generations):
            t0 = time.time()
            cands = cem.ask(pop)
            if gen == 0:
                cands[0] = clip(start.vector())
            # kinematic screen first: candidates with IK failures get a low score
            kin = [kin_score(kin_env, GaitParams.from_vector(v)) for v in cands]
            seeds = rng.integers(0, 2**31 - 1, size=robots)
            jobs, owners = [], []
            # physics for the kinematically better 60 % (an IK miss is clipped
            # by the joint stops; the rollout decides how much it matters)
            order = np.argsort([k[0] for k in kin])
            keep = set(order[: max(2, int(0.6 * len(cands)))].tolist())
            for i, v in enumerate(cands):
                if i not in keep:
                    continue
                for s in seeds:
                    jobs.append((course, v, int(s), speed, accel))
                    owners.append(i)
            results = pool.map(rollout, jobs) if jobs else []
            per = [[] for _ in cands]
            for i, r in zip(owners, results):
                per[i].append(r)
            scores = []
            for i in range(len(cands)):
                if per[i]:
                    scores.append(score_one(per[i]) - 0.05 * kin[i][0])
                else:
                    scores.append(-100.0 - 0.05 * kin[i][0])
            cem.tell(cands, np.array(scores))
            i = int(np.argmax(scores))
            succ = [sum(r["success"] for r in per[j]) for j in range(len(cands))]
            fails = [r["fail"] for r in per[i] if r.get("fail")]
            if scores[i] > best_score:
                best, best_score = cands[i].copy(), scores[i]
            row = {"gen": gen, "best": round(float(scores[i]), 2), "best_all": round(float(best_score), 2),
                   "succ": int(succ[i]), "of": robots, "kin_fail": int(kin[i][0]),
                   "time_s": [round(r.get("time_s", 0), 1) for r in per[i]], "fails": fails[:3],
                   "secs": round(time.time() - t0, 1)}  # fmt: skip
            hist.append(row)
            log(json.dumps(row, ensure_ascii=False))
            if out is not None:
                out.write_text(json.dumps({"course": course, "best": GaitParams.from_vector(best).as_dict(),
                                           "score": float(best_score), "history": hist},
                                          ensure_ascii=False, indent=1), encoding="utf-8")  # fmt: skip
    return GaitParams.from_vector(best), best_score, hist
