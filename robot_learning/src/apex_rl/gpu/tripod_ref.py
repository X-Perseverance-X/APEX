"""Tripod reference gait for the GPU policy (residual RL on a gait generator).

The policy no longer learns walking from zero: every control step the joint
target is the tripod reference at the gait phase plus the policy's residual
(Iscen et al. 2018, "Policies Modulating Trajectory Generators"; the same idea
as the earlier CPU training that walked well).

Stance: the foot slides straight back under the body (the robot's own IK,
switch foot, 2026-12 links). Swing: joint-space move from lift-off to
touch-down pose plus a femur/tibia lift bump. A Cartesian vertical lift does
not work on this leg: the knee sits at -130 deg (limit -149), so a straight-up
foot drives the knee into its stop and the femur to +85 deg within 5 cm. Raising
the femur (and opening the tibia half as much) lifts the foot and moves it a
little outward, like a real hexapod swing; 25 deg femur = ~5.5 cm clearance.

The GPU env stores ``base`` [PHASES, 18] and ``bump`` [PHASES, 6] and adds
``bump * lift_deg`` to the femur and half of it to the tibia.
"""
from __future__ import annotations

import numpy as np

PERIOD_S = 0.90      # one tripod cycle
DUTY = 0.50          # stance share (alternating tripods, no all-stand pause)
STRIDE_M = 0.11      # foot travel per stance -> body 0.24 m/s
PHASES = 120
TRIPOD = np.array([0, 1, 0, 1, 0, 1], dtype=float) * 0.5
TIBIA_SHARE = 0.5    # tibia opens by this share of the femur lift
LIFT_FLAT_DEG = 25.0  # femur lift on flat ground
LIFT_PER_M_DEG = 140.0  # extra femur lift per metre of riser
LIFT_MAX_DEG = 44.0  # femur stop is +85 deg, stand is +41 deg


def lift_deg(rise_m):
    return np.minimum(LIFT_MAX_DEG, LIFT_FLAT_DEG + LIFT_PER_M_DEG * rise_m)


def _ik(env, dx: np.ndarray) -> np.ndarray:
    foot = env._neutral_foot.copy()
    foot[:, 0] += dx * np.cos(env.mount)
    foot[:, 1] -= dx * np.sin(env.mount)
    return env._solve_ik(foot).reshape(6, 3)


def build(env):
    """(base [PHASES, 18], bump [PHASES, 6]) in actuator order, rad / unitless."""
    back = _ik(env, np.full(6, -0.5 * STRIDE_M))   # lift-off pose
    front = _ik(env, np.full(6, 0.5 * STRIDE_M))   # touch-down pose
    base = np.zeros((PHASES, 6, 3))
    bump = np.zeros((PHASES, 6))
    for k in range(PHASES):
        ph = (k / PHASES + TRIPOD) % 1.0
        stance_q = _ik(env, STRIDE_M * (0.5 - np.minimum(ph, DUTY) / DUTY))
        u = np.clip((ph - DUTY) / (1 - DUTY), 0.0, 1.0)
        s = (6 * u**5 - 15 * u**4 + 10 * u**3)[:, None]  # minimum-jerk sweep
        swing_q = back + (front - back) * s
        swing = (ph >= DUTY)[:, None]
        base[k] = np.where(swing, swing_q, stance_q)
        bump[k] = np.where(ph >= DUTY, np.sin(np.pi * u) ** 2, 0.0)
    return base.reshape(PHASES, 18), bump


def target(base, bump, t, lift_d):
    """CPU helper: joint targets at time t for a femur lift of ``lift_d`` deg."""
    k = (t / PERIOD_S % 1.0) * PHASES
    k0 = int(k) % PHASES
    k1 = (k0 + 1) % PHASES
    a = k - int(k)
    q = ((1 - a) * base[k0] + a * base[k1]).reshape(6, 3).copy()
    b = (1 - a) * bump[k0] + a * bump[k1]
    q[:, 1] += np.radians(lift_d) * b
    q[:, 2] += np.radians(lift_d) * TIBIA_SHARE * b
    return q.ravel()
