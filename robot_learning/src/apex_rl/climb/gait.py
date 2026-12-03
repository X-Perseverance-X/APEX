"""Parametric continuous climbing gait for the META-1 hexapod.

Design goals (owner's feedback 2026-12-03):

* no bunching: every leg keeps its own place along the body, so the pairs
  stand on different parts of the flight (the footholds follow the body);
* no stop-and-go: the body moves all the time, two legs swing at once (one per
  side, ripple order rear -> middle -> front), swing curves have no corners;
* footholds only inside a safe band of each tread (away from the nosing and
  the riser), never moving backwards;
* everything is a function of a handful of parameters (``GaitParams``) that an
  optimiser tunes per stair height.

World frame: +x up the flight, z up. The body pose is (x, y, z, pitch); the
legs are solved with the same IK as the sequence builder (switch feet,
lateral cap offset).
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, fields

import numpy as np

from ..flight_sequence import SequenceBuilder, stand_feet

LEGS = ("RF", "RM", "RR", "LF", "LM", "LR")
# Ripple: each side rear -> middle -> front, the sides half a cycle apart.
# With swing_frac <= 1/3 at most two legs are in the air, never two of one side.
PHASE = np.array([2 / 3, 1 / 3, 0.0, 1 / 6, 5 / 6, 1 / 2])


def smooth(u):
    """Smootherstep on [0, 1] (C2), clipped."""
    u = np.clip(u, 0.0, 1.0)
    return u * u * u * (u * (6 * u - 15) + 10)


def smooth_inv(y):
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if smooth(mid) < y:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


@dataclass
class GaitParams:
    cycle_s: float = 2.4  # every leg swings once per cycle
    swing_frac: float = 0.30  # share of the cycle a leg is in the air (<= 1/3)
    stride_m: float = 0.10  # body travel per cycle
    body_h: float = 0.0  # body height offset from 'tibiae vertical' at reach_m (m)
    pitch_gain: float = 0.8  # share of the stair slope the body pitches
    lead_s: float = 0.8  # body height/pitch follow the footholds this far ahead in time
    hip_over_crest_m: float = 0.10  # a swinging leg's hip at least this far above its crest
    clearance_m: float = 0.035  # swing crest above the obstacle under the path
    retreat_m: float = 0.015  # sole first backs off the riser by this much
    lift_frac: float = 0.35  # share of the swing used to rise
    land_frac: float = 0.30  # share of the swing used to set down
    nose_margin_m: float = 0.025  # sole centre this far behind a nosing edge (on the tread)
    riser_margin_m: float = 0.035  # ... and this far in front of the next riser
    front_dx_m: float = 0.0  # foothold shift of the front pair (along x)
    mid_dx_m: float = 0.0
    rear_dx_m: float = 0.0
    reach_m: float = 0.20  # horizontal hip -> foothold distance (STAND: ~0.15, knee near its stop)
    bulge_m: float = 0.02  # swing curve bows outwards (knee room) by this much
    ramp_cycles: float = 1.0  # body speed ramps up over this many cycles

    def vector(self):
        return np.array([getattr(self, f.name) for f in fields(self)])

    @classmethod
    def from_vector(cls, v):
        return cls(**{f.name: float(x) for f, x in zip(fields(cls), v)})

    def as_dict(self):
        return {k: round(float(v), 5) for k, v in asdict(self).items()}


class ClimbGait:
    """Reference motion for one course (straight up flight)."""

    def __init__(self, env, params: GaitParams | None = None):
        self.env = env
        self.p = params or GaitParams()
        self.builder = SequenceBuilder(env, {"frame": "up", "steps": []})
        course = env.course
        self.edges = np.array(course.step_edges)
        self.rise = course.flight.rise_m
        self.tread = course.flight.tread_m
        self.nose = course.flight.nosing_m
        self.top = course.flight.total_rise
        self.R = float(env.config["foot_radius_m"])
        self.goal_x = course.goal
        body0 = env.data.qpos[:3].copy()
        self.body0 = body0
        self.feet0 = stand_feet(env, body0)
        self.feet0[:, 2] = np.array([self.surface(f[0]) for f in self.feet0]) + self.R - 0.0015
        rel = self.feet0 - body0
        hip = self.builder.geom.hip[:, :2]
        out = rel[:, :2] - hip
        self.out_dir = out / np.linalg.norm(out, axis=1, keepdims=True)
        dx = np.array([self.p.front_dx_m, self.p.mid_dx_m, self.p.rear_dx_m] * 2)
        self.nominal = hip + self.out_dir * self.p.reach_m
        self.nominal[:, 0] += dx
        self.h0 = body0[2] - (self.feet0[:, 2].mean() - (self.R - 0.0015))
        # hip height above the foot point with the tibia vertical at reach_m (the
        # switch foot is loaded along the tibia; an inclined tibia lands on its housing)
        cl, fl, tl = self.builder.geom.lengths
        c = min(max((self.p.reach_m - cl) / fl, -1.0), 1.0)
        self.h_vert = tl - fl * math.sqrt(1.0 - c * c) + (self.R - 0.0015)
        self._plan()

    # ------------------------------------------------------------ terrain
    def surface(self, x):
        """Tread height under x (exact steps; the nosing belongs to the upper tread)."""
        k = int(np.searchsorted(self.edges, x, side="right"))
        return self.rise * k

    def profile(self, x):
        """Smoothed stair line: a ramp of slope rise/tread through the tread centres."""
        w = 0.5 * self.tread
        c = self.edges + 0.5 * self.tread
        return float(self.rise * np.sum(1.0 / (1.0 + np.exp(-(x - c) / (0.35 * w)))))

    def slope(self, x):
        h = 0.01
        return (self.profile(x + h) - self.profile(x - h)) / (2 * h)

    def safe_x(self, x, prev_x):
        """Nearest foothold x inside a safe band, not behind ``prev_x``."""
        p = self.p
        bands = []
        e = self.edges
        bands.append((-np.inf, e[0] + self.nose - self.R - p.riser_margin_m))
        for i in range(len(e)):
            lo = e[i] + self.R + p.nose_margin_m
            hi = (e[i + 1] + self.nose - self.R - p.riser_margin_m) if i + 1 < len(e) else np.inf
            if hi > lo:
                bands.append((lo, hi))
        best, cost = None, np.inf
        for lo, hi in bands:
            cand = min(max(x, lo), hi)
            if cand < prev_x - 1e-6:
                if hi < prev_x - 1e-6:
                    continue
                cand = max(cand, prev_x)
            c = abs(cand - x)
            if c < cost:
                best, cost = cand, c
        return best

    # ------------------------------------------------------------- timing
    def body_x(self, t):
        p = self.p
        v = p.stride_m / p.cycle_s
        tr = max(p.ramp_cycles * p.cycle_s, 1e-6)
        # distance with a smooth speed ramp (integral of a linear ramp, then constant)
        if t < tr:
            d = 0.5 * v * t * t / tr
        else:
            d = 0.5 * v * tr + v * (t - tr)
        return self.body0[0] + min(d, self.stop_d)

    def _plan(self):
        p = self.p
        v = p.stride_m / p.cycle_s
        tr = p.ramp_cycles * p.cycle_s
        # body stops when its origin is past the goal (all soles on the landing)
        self.stop_d = (self.goal_x - self.body0[0])
        self.t_stop = (self.stop_d - 0.5 * v * tr) / v + tr
        self.swings = [[] for _ in range(6)]  # (t0, t1, p0, p1, crest)
        pos = self.feet0.copy()
        t_end = self.t_stop + 2 * p.cycle_s
        for leg in range(6):
            k = 0
            while True:
                t0 = (PHASE[leg] + k) * p.cycle_s + 0.25 * p.cycle_s
                k += 1
                if t0 > t_end:
                    break
                t1 = t0 + p.swing_frac * p.cycle_s
                t_mid = t1 + 0.5 * (1.0 - p.swing_frac) * p.cycle_s
                bx = self.body_x(t_mid)
                want = bx + self.nominal[leg, 0]
                x = self.safe_x(want, pos[leg, 0])
                if x - pos[leg, 0] < 0.015:  # not worth a step
                    continue
                y = self.nominal[leg, 1]
                z = self.surface(x) + self.R - 0.0015
                p1 = np.array([x, y, z])
                xs = np.linspace(pos[leg, 0] - p.retreat_m - self.R, x + self.R, 25)
                obstacle = max(self.surface(xx) for xx in xs) + self.R
                crest = max(pos[leg, 2], z, obstacle) + p.clearance_m
                self.swings[leg].append((t0, t1, pos[leg].copy(), p1, crest))
                pos[leg] = p1
        self.final_feet = pos
        self.t_end = max([s[-1][1] for s in self.swings if s] + [self.t_stop]) + 0.5

    # -------------------------------------------------------------- poses
    def swing_point(self, sw, s):
        t0, t1, p0, p1, crest = sw
        p = self.p
        ul, ud = p.lift_frac, p.land_frac
        if s < 0.5:
            z = p0[2] + (crest - p0[2]) * smooth(s / ul)
        else:
            z = p1[2] + (crest - p1[2]) * smooth((1.0 - s) / ud)
        # advance only once the sole is above what lies ahead (rising phase)
        need = max(p0[2], self.surface(p1[0]) + self.R) + 0.006
        frac = (need - p0[2]) / max(crest - p0[2], 1e-6)
        s0 = ul * smooth_inv(min(max(frac, 0.0), 0.999)) if frac > 0 else 0.0
        s1 = 1.0 - 0.35 * ud
        u = smooth((s - s0) / max(s1 - s0, 1e-3))
        back = p.retreat_m * math.sin(math.pi * min(s / max(s0, 1e-3), 1.0)) if s < s0 else 0.0
        x = p0[0] + (p1[0] - p0[0]) * u - back
        y = p0[1] + (p1[1] - p0[1]) * u
        bow = p.bulge_m * math.sin(math.pi * min(max(s, 0.0), 1.0))
        y += bow * (1.0 if p0[1] > 0 else -1.0)
        return np.array([x, y, z])

    def _foot_level(self, leg, t):
        """Planned surface height of a leg's foothold, blended over its swings (no jumps)."""
        z = self.feet0[leg, 2]
        x = self.feet0[leg, 0]
        for sw in self.swings[leg]:
            t0, t1, p0, p1 = sw[0], sw[1], sw[2], sw[3]
            if t < t0:
                break
            u = smooth((t - t0) / (t1 - t0)) if t < t1 else 1.0
            z = p0[2] + (p1[2] - p0[2]) * u
            x = p0[0] + (p1[0] - p0[0]) * u
            if t < t1:
                break
        return x, z

    def _hip_need(self, leg, t):
        """Hip height this leg wants at time t: tibia vertical over its foothold,
        and while swinging (or about to) high enough to reach its crest
        (the femur stops at +85 deg, so a high sole needs a high hip)."""
        p = self.p
        _, z = self._foot_level(leg, t)
        need = z - (self.R - 0.0015) + self.h_vert + p.body_h
        for sw in self.swings[leg]:
            t0, t1, crest = sw[0], sw[1], sw[4]
            if t1 < t - 0.3:
                continue
            if t0 > t + p.lead_s:
                break
            # weight in time: full inside the swing, ramping in over lead_s before it
            if t >= t0:
                w = 1.0 if t <= t1 else max(0.0, 1.0 - (t - t1) / 0.3)
            else:
                w = smooth(1.0 - (t0 - t) / max(p.lead_s, 1e-3))
            need = max(need, w * (crest + p.hip_over_crest_m) + (1 - w) * need)
        return need

    def state(self, t):
        """(body xyz, pitch, feet[6,3], swinging[6] bool, swing progress[6]).

        Body height and pitch: the plane through the hips that best meets every
        leg's wanted hip height (least squares over the six hips), so the body
        rises and pitches up before a leg has to lift its sole onto a tread.
        """
        p = self.p
        bx = self.body_x(t)
        hips = self.builder.geom.hip[:, 0]
        need = np.array([self._hip_need(leg, t) for leg in range(6)])
        A = np.c_[np.ones(6), hips]
        coef, *_ = np.linalg.lstsq(A, need, rcond=None)
        bz_fit, slope = float(coef[0]), float(coef[1])
        # every hip at least as high as its leg needs: lift the plane if one is short
        bz_fit += max(0.0, float(np.max(need - (bz_fit + slope * hips))) * 0.7)
        blend = smooth(t / max(p.cycle_s, 1e-6))
        bz = (1 - blend) * self.body0[2] + blend * bz_fit
        stair = math.atan2(self.rise, self.tread)
        pitch = blend * min(max(p.pitch_gain * math.atan(slope), -0.05), stair + 0.08)
        feet = np.zeros((6, 3))
        swinging = np.zeros(6, bool)
        prog = np.zeros(6)
        for leg in range(6):
            cur = self.feet0[leg]
            for sw in self.swings[leg]:
                t0, t1 = sw[0], sw[1]
                if t < t0:
                    break
                if t < t1:
                    s = (t - t0) / (t1 - t0)
                    cur = self.swing_point(sw, s)
                    swinging[leg] = True
                    prog[leg] = s
                    break
                cur = sw[3]
            feet[leg] = cur
        return np.array([bx, 0.0, bz]), pitch, feet, swinging, prog

    def joints(self, body, pitch, feet):
        return self.builder.ik(body, pitch, feet)
