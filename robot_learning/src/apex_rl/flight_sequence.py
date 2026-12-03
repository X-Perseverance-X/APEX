"""Turn a flight plan into a timed joint sequence and run it as the robot would.

Simulation side of the stair sequence. The sequence is a list of 18 joint
targets at ``rate_hz`` (10 Hz). The real robot receives exactly these targets
through ``LEG_LAB POSE`` commands; the ESP firmware's MANUAL mode then moves
each joint with its trapezoidal limiter (24 deg/s, 60 deg/s^2). The simulated
run reproduces that chain: zero-order hold at 10 Hz -> the same limiter at the
firmware's 20 ms frame -> MuJoCo position servos with the derated torque model.
There is no other feedback: the plan is open loop, guarded only by the body
attitude check the robot player also runs (stop and hold if the measured
roll/pitch leaves the planned attitude by more than ``guard_deg``).
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import asdict, dataclass

import mujoco
import numpy as np

from .ascent_planner import LegGeometry, check_stance, rotation, world_to_leg
from .contract import LEG_ORDER

MINJERK_V = 1.875  # peak / mean speed of a minimum-jerk move
MINJERK_A = 5.7735  # peak acceleration * T^2 / distance
FIRMWARE_MAX_SPEED = 24.0  # deg/s, MANUAL_LAB_MAX_SPEED_DEG_S (v57.38)
FIRMWARE_MAX_ACCEL = 60.0  # deg/s^2, MANUAL_LAB_MAX_ACCEL_DEG_S2
# APEX_LIMITER="speed,accel": simulate a firmware with a raised limiter (2026-12-03;
# the servos do ~400 deg/s unloaded). The sequence is then timed at 90 % of it.
if os.environ.get("APEX_LIMITER"):
    FIRMWARE_MAX_SPEED, FIRMWARE_MAX_ACCEL = (float(v) for v in os.environ["APEX_LIMITER"].split(","))
FIRMWARE_DT = 0.020
CORNERS = (0, 6, 12, 18)  # swing_path key points: lift-off, up, over, landing


@dataclass
class SequenceParams:
    speed_deg_s: float = 0.875 * FIRMWARE_MAX_SPEED  # peak joint speed (v57 cap: 24 deg/s -> 21)
    accel_deg_s2: float = 0.833 * FIRMWARE_MAX_ACCEL  # v57 cap: 60 deg/s^2 -> 50
    crest_extra_m: float = 0.0  # added swing height over the planned crest
    press_m: float = 0.0  # landing target below the planned sole height (pressing loads
    # the stiff position servos against each other; 3 mm tipped the body in tests)
    settle_s: float = 0.25  # hold after every touchdown
    body_settle_s: float = 0.10  # hold after every body shift
    rate_hz: float = 10.0
    min_move_s: float = 0.5
    # Foot-switch touchdown (2026-12-03): the last part of every landing is a
    # probe that continues up to ``probe_m`` below the planned tread, at
    # ``probe_speed_deg_s``; the player stops the leg when its switch closes and
    # offsets that leg by the found height until it lifts again. 0 = off.
    probe_m: float = 0.0
    probe_speed_deg_s: float = 10.0

    def to_dict(self):
        return asdict(self)


def trapezoid(t, duration, total, v, acc):
    """Distance covered at time t by a rest-to-rest trapezoid of length ``total``."""
    if total <= 0:
        return 0.0
    v = min(v, math.sqrt(total * acc)) if total < v * v / acc else v
    # Stretch to the requested duration (>= the minimum) with the same shape.
    t_acc = v / acc
    t_min = total / v + t_acc
    scale = t_min / duration if duration > 0 else 1.0
    t = min(max(t * scale, 0.0), t_min)
    if t < t_acc:
        return 0.5 * acc * t * t
    if t > t_min - t_acc:
        r = t_min - t
        return total - 0.5 * acc * r * r
    return 0.5 * acc * t_acc * t_acc + v * (t - t_acc)


def minjerk(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * t * (10 + t * (-15 + 6 * t))


class Frame(tuple):
    """(t, q, pitch, label); touchdown data, when the sequence has any, in ``.x``:

    ``jz``    (18,) dq/dz: joint change per metre of sole height, per leg
    ``probe`` leg probing for its tread in this frame (or None)
    ``fz``    planned sole height of the probing leg in this frame
    ``pz``    planned tread height of the probing leg (end of the probe = pz - probe_m)
    ``lift``  (leg, fraction) while a leg lifts off: its height offset fades out
    """


def make_frame(t, q, pitch, label, x=None):
    f = Frame((t, q, pitch, label))
    f.x = x
    return f


def frame_x(frame):
    return getattr(frame, "x", None)


class SequenceBuilder:
    """Plan steps -> (time, 18 joint targets, planned pitch, label) frames."""

    def __init__(self, env, plan: dict, params: SequenceParams | None = None, *, checker=None,
                 refine=None):  # fmt: skip
        self.env = env
        self.params = params or SequenceParams()
        self.geom = LegGeometry.from_env(env)
        self.tip = getattr(env, "foot_tip_points", None)  # None: point feet at the link end
        self.sole_r = float(env.config["foot_radius_m"])
        self.low, self.high = env.joint_low.copy(), env.joint_high.copy()
        course = env.course
        frame = plan["frame"]
        if frame == "up":
            offset = course.edge_x
        elif frame == "mirrored-up":
            offset = course._mirror_c
        else:
            raise ValueError(f"unknown plan frame {frame}")
        self.offset = np.array([offset, 0.0, course.start_height if frame == "back" else 0.0])
        self.steps = [self._to_course(st) for st in plan["steps"]]
        self.checker = checker  # optional callable(feet, stance, body, pitch) -> bool
        # optional callable(leg, path, body, pitch, others) -> bool (swing reach/clearance)
        self.swing_checker = getattr(checker, "swing", None)
        self.refine = refine  # optional callable(builder, step) -> step with a nearer pose
        self.refined = 0
        self.frames = []  # (t, q, pitch, label)
        self.t = 0.0
        self.labels = []
        self.unchecked_shifts = 0

    def _to_course(self, st):
        out = dict(st)
        for name in ("body", "body2", "lift_off", "landing"):
            if name in out:
                out[name] = np.asarray(out[name], dtype=float) + self.offset
        out["path"] = np.asarray(out["path"], dtype=float) + self.offset
        out["feet"] = np.asarray(out["feet"], dtype=float) + self.offset
        return out

    # ----------------------------------------------------------------- IK
    def ik(self, body, pitch, feet, clip=True):
        rot = rotation(pitch)
        q = np.zeros(18)
        ok = True
        for leg in range(6):
            target = np.asarray(feet[leg], float)
            if self.tip is not None:
                target = self._sole_target(leg, target, np.asarray(body, float), rot)
            p = world_to_leg(self.geom, leg, target, np.asarray(body), rot)
            angles, reach, _ = self.geom.ik(leg, p)
            q[3 * leg : 3 * leg + 3] = angles
            ok &= bool(reach)
        return (np.clip(q, self.low, self.high) if clip else q), ok

    def probe_depth(self, leg, body, pitch, feet, land, margin_deg=4.0):
        """Deepest probe (<= probe_m) whose end pose keeps the leg's joints
        ``margin_deg`` inside their limits (a probe past a joint stop cannot press)."""
        m = math.radians(margin_deg)
        for d in np.linspace(self.params.probe_m, 0.0, 11):
            f = np.asarray(feet, float).copy()
            f[leg] = land - np.array([0.0, 0.0, self.params.press_m + d])
            q, ok = self.ik(body, pitch, f, clip=False)
            j = slice(3 * leg, 3 * leg + 3)
            if ok and np.all(q[j] >= self.low[j] + m) and np.all(q[j] <= self.high[j] - m):
                return float(d)
        return 0.0

    def _tip_lowest(self, leg, angles, body, rot):
        """World height of the lowest point of the foot region for leg joint angles."""
        mesh, ring = self.tip[leg]
        length, a, _ = self.geom.lengths
        co, sh, kn = angles
        ang = sh + kn
        er = np.array([math.cos(co), math.sin(co), 0.0])
        ez = np.array([0.0, 0.0, 1.0])
        ep = np.array([-math.sin(co), math.cos(co), 0.0])
        knee = (length + a * math.cos(sh)) * er + a * math.sin(sh) * ez
        d = math.cos(ang) * er + math.sin(ang) * ez
        nz = -math.sin(ang) * er + math.cos(ang) * ez
        lowest = np.inf
        for pts, inset in ((mesh, 0.001), (ring, 0.0)):
            leg_pts = knee + np.outer(pts[:, 0], d) + np.outer(pts[:, 1], ep) + np.outer(pts[:, 2], nz)
            c, s_ = math.cos(self.geom.mount[leg]), math.sin(self.geom.mount[leg])
            bp = np.stack((leg_pts[:, 0] * c - leg_pts[:, 1] * s_,
                           leg_pts[:, 0] * s_ + leg_pts[:, 1] * c, leg_pts[:, 2]), -1)  # fmt: skip
            world_z = (bp + self.geom.hip[leg]) @ rot[2] + body[2]
            lowest = min(lowest, float(world_z.min()) - inset)
        return lowest

    def _sole_target(self, leg, foot, body, rot):
        """IK target for the link end such that the lowest point of the foot
        region (not the link end) is where the plan puts the sole bottom.

        The plan's foot point stands ``foot_radius_m`` above the sole bottom,
        true for an upright tibia; an inclined one touches with the side of
        its last few centimetres first. Iterated: the correction changes the
        knee angle and hence the inclination.
        """
        want = foot[2] - self.sole_r
        target = foot.copy()
        for _ in range(4):
            p = world_to_leg(self.geom, leg, target, body, rot)
            angles, _, _ = self.geom.ik(leg, p)
            err = want - self._tip_lowest(leg, angles, body, rot)
            target[2] += err
            if abs(err) < 2e-4:
                break
        return target

    # ------------------------------------------------------------- timing
    def _jz(self, body, pitch, feet, q):
        if self.params.probe_m <= 0:
            return None
        up = np.asarray(feet, float).copy()
        up[:, 2] += 0.001
        q2, _ = self.ik(body, pitch, up)
        return ((q2 - q) / 0.001).astype(np.float32)

    def _emit(self, pose_at, label, *, min_s=None, probe=None, lift=None, speed=None):
        """Sample ``pose_at(u) -> (body, pitch, feet)`` and time it.

        The geometric parameter is re-timed by joint travel (the largest
        single-joint change between samples), with a trapezoidal profile in
        that travel, so no joint exceeds ``speed_deg_s`` / ``accel_deg_s2``.
        The firmware limiter (24 deg/s, 60 deg/s^2) then only smooths.
        """
        p = self.params
        us = np.linspace(0.0, 1.0, 61)
        qs = np.array([self.ik(*pose_at(u))[0] for u in us])
        step = np.degrees(np.abs(np.diff(qs, axis=0))).max(axis=1)
        travel = np.r_[0.0, np.cumsum(step)]
        total = float(travel[-1])
        v, acc = (speed or p.speed_deg_s), p.accel_deg_s2
        if total > v * v / acc:
            duration = total / v + v / acc
        else:
            duration = 2.0 * math.sqrt(max(total, 0.0) / acc)
        duration = max(duration, min_s if min_s is not None else p.min_move_s)
        n = max(1, math.ceil(duration * p.rate_hz))
        dt = duration / n
        for i in range(1, n + 1):
            s = trapezoid(i * dt, duration, total, v, acc)
            u = float(np.interp(s, travel, us)) if total > 1e-9 else i / n
            body, pitch, feet = pose_at(u)
            q, _ = self.ik(body, pitch, feet)
            self.t += 1.0 / p.rate_hz
            x = None
            if p.probe_m > 0:
                x = {"jz": self._jz(body, pitch, feet, q), "probe": None, "lift": None}
                if probe is not None:
                    leg, pz = probe
                    x.update(probe=leg, fz=float(feet[leg][2]), pz=float(pz))
                if lift is not None:
                    x["lift"] = (lift, i / n)
            self.frames.append(make_frame(self.t, q, pitch, label, x))
        return duration

    def _hold(self, seconds, label):
        if not self.frames or seconds <= 0:
            return
        last = self.frames[-1]
        _, q, pitch, _ = last
        x = frame_x(last)
        if x is not None:
            x = {"jz": x["jz"], "probe": None, "lift": None}
        for _ in range(math.ceil(seconds * self.params.rate_hz)):
            self.t += 1.0 / self.params.rate_hz
            self.frames.append(make_frame(self.t, q, pitch, label, x))

    # ------------------------------------------------------------- motions
    def start(self, body, pitch, feet):
        q, ok = self.ik(body, pitch, feet)
        if not ok:
            raise ValueError("start pose is not reachable")
        self.state = (np.asarray(body, float), float(pitch), np.asarray(feet, float).copy())
        x = None
        if self.params.probe_m > 0:
            x = {"jz": self._jz(body, pitch, feet, q), "probe": None, "lift": None}
        self.frames.append(make_frame(0.0, q, pitch, "start", x))

    def body_to(self, body, pitch, label):
        """Shift the body with every sole planted.

        Intermediate poses are checked (support, torque, reach, chassis and
        link clearance); if a straight shift fails, the body arcs upwards by
        the smallest of 1-5 cm that passes.
        """
        b0, p0, feet = self.state
        b1, p1 = np.asarray(body, float), float(pitch)
        if np.allclose(b0, b1, atol=1e-4) and abs(p0 - p1) < 1e-4:
            return
        # Orders of the shift: together, pitch first, position first; each with
        # an upward arc of 0-5 cm. The first whose samples all pass is used.
        orders = (
            (lambda u: u, lambda u: u),
            (lambda u: min(1.0, 2 * u), lambda u: max(0.0, 2 * u - 1)),
            (lambda u: max(0.0, 2 * u - 1), lambda u: min(1.0, 2 * u)),
        )
        choice = (orders[0], 0.0)
        if self.checker is not None:
            found = False
            for bump in (0.0, 0.01, 0.02, 0.03, 0.04, 0.05):
                for order in orders:
                    wp, wb = order
                    if all(
                        self.checker(feet, np.ones(6, bool),
                                     b0 + wb(u) * (b1 - b0)
                                     + np.array([0, 0, bump * math.sin(math.pi * u)]),
                                     p0 + wp(u) * (p1 - p0))  # fmt: skip
                        for u in (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9)
                    ):
                        choice, found = (order, bump), True
                        break
                if found:
                    break
            if not found:
                self.unchecked_shifts += 1
        (wp, wb), bump = choice

        def pose_at(u):
            lift = np.array([0.0, 0.0, bump * math.sin(math.pi * u)])
            return b0 + wb(u) * (b1 - b0) + lift, p0 + wp(u) * (p1 - p0), feet

        self._emit(pose_at, label)
        self.state = (b1, p1, feet)
        self._hold(self.params.body_settle_s, label)

    def swing(self, leg, path, label, *, land=True, from_ground=True):
        body, pitch, feet = self.state
        path = np.asarray(path, float).copy()
        planned_land = path[-1].copy()
        probing = land and self.params.probe_m > 0
        depth = self.probe_depth(leg, body, pitch, feet, planned_land) if probing else 0.0
        self.probe_depths = getattr(self, "probe_depths", []) + ([depth] if probing else [])
        if land:
            path[-1, 2] -= self.params.press_m + depth
        start = feet[leg].copy()
        path[0] = start  # lift from where the (pressed) sole actually is
        # Corner-to-corner moves; each stops, so the firmware limiter never cuts a corner.
        stops = sorted({0, len(path) - 1, *[c for c in CORNERS if c < len(path)]})
        pairs = list(zip(stops, stops[1:]))
        for k_seg, (a, b) in enumerate(pairs):
            pts = path[a : b + 1]
            lengths = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
            if lengths[-1] < 1e-6:
                continue

            def pose_at(u, pts=pts, lengths=lengths):
                s = u * lengths[-1]
                i = min(int(np.searchsorted(lengths, s, side="right")) - 1, len(pts) - 2)
                w = (s - lengths[i]) / max(lengths[i + 1] - lengths[i], 1e-9)
                f = feet.copy()
                f[leg] = pts[i] + w * (pts[i + 1] - pts[i])
                return body, pitch, f

            last = k_seg == len(pairs) - 1
            probe = (leg, planned_land[2] - self.params.press_m) if probing and last else None
            lift = leg if (from_ground and k_seg == 0 and self.params.probe_m > 0) else None
            self._emit(pose_at, label, min_s=0.08 if FIRMWARE_MAX_SPEED > 60 else 0.2, probe=probe, lift=lift,
                       speed=self.params.probe_speed_deg_s if probe is not None else None)  # fmt: skip
        feet = feet.copy()
        feet[leg] = path[-1]
        if probing:
            feet[leg][2] += depth  # the switch stops it on the tread
        self.state = (body, pitch, feet)
        if land:
            self._hold(self.params.settle_s, label)

    def raised_path(self, path):
        path = np.asarray(path, float).copy()
        extra = self.params.crest_extra_m
        if extra > 0 and len(path) > 2:
            s = np.linspace(0.0, 1.0, len(path))
            path[1:-1, 2] += extra * np.sin(np.pi * s[1:-1])
        return path

    def plan_step(self, k, st):
        if self.refine is not None and st["type"] == "single":
            new = self.refine(self, st)
            self.refined += new is not st
            st = new
        leg = st["leg"]
        name = f"{k + 1:02d} {LEG_ORDER[leg]}"
        path = self.raised_path(st["path"])
        self.body_to(st["body"], st["pitch"], f"{name} gövde")
        if st["type"] == "two":
            split = int(st["split"])
            self.swing(leg, path[: split + 1], f"{name} kaldır", land=False)
            if not self.swing_with_body(leg, path[split:], st["body2"], st["pitch2"], f"{name} bas"):
                self.body_to(st["body2"], st["pitch2"], f"{name} gövde-2")
                self.swing(leg, path[split:], f"{name} bas", from_ground=False)
        else:
            self.swing(leg, path, f"{name} adım")

    def swing_with_body(self, leg, path, body2, pitch2, label):
        """Second half of a two-pose move without the mid-air pause.

        The body glides to its second pose while the lifted sole keeps
        travelling to the point above its landing; the sole then sets down
        with the body already there. Every sample is checked (stance, chassis,
        swing reach and link/riser clearance); if any fails, returns False and
        the caller falls back to shift-then-step (2026-12-03: the held foot
        looked like it pressed on air).
        """
        if self.checker is None or self.swing_checker is None:
            return False
        body0, pitch0, feet = self.state
        body2 = np.asarray(body2, float)
        path = np.asarray(path, float).copy()
        n = len(path)
        # index where the straight descent onto the tread starts
        down = n - 1 - (CORNERS[-1] - CORNERS[-2]) if n > CORNERS[-1] - CORNERS[-2] + 1 else n - 1
        down = max(down, 1)
        travel = path[: down + 1]
        lengths = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(travel, axis=0), axis=1))]
        if lengths[-1] < 1e-6:
            return False
        stance = np.ones(6, bool)
        stance[leg] = False
        others = feet[[k for k in (leg - 1, leg + 1) if 0 <= k < 6 and k // 3 == leg // 3]]

        def at(s):
            i = min(int(np.searchsorted(lengths, s, side="right")) - 1, len(travel) - 2)
            w = (s - lengths[i]) / max(lengths[i + 1] - lengths[i], 1e-9)
            u = s / lengths[-1]
            return (travel[i] + w * (travel[i + 1] - travel[i]),
                    body0 + u * (body2 - body0), pitch0 + u * (pitch2 - pitch0))  # fmt: skip

        prev = travel[0]
        for s in np.linspace(0.0, lengths[-1], 25)[1:]:
            foot, b, p = at(s)
            f = feet.copy()
            f[leg] = foot
            if not self.checker(f, stance, b, p):
                return False
            if not self.swing_checker(leg, np.array([prev, foot]), b, p, others):
                return False
            prev = foot
        if not self.swing_checker(leg, path[down:], body2, pitch2, others):
            return False
        # emit: travel with the body moving (corner to corner), then the descent
        stops = sorted({0, down, *[c for c in CORNERS if c < down]})
        for a, b_ in zip(stops, stops[1:]):
            s0, s1 = lengths[a], lengths[b_]
            if s1 - s0 < 1e-6:
                continue

            def pose_at(u, s0=s0, s1=s1):
                foot, b, p = at(s0 + u * (s1 - s0))
                f = feet.copy()
                f[leg] = foot
                return b, p, f

            self._emit(pose_at, label, min_s=0.2)
        f = feet.copy()
        f[leg] = travel[-1]
        self.state = (body2, float(pitch2), f)
        self.swing(leg, path[down:], label, from_ground=False)
        self.blended = getattr(self, "blended", 0) + 1
        return True


    def plan_step_reverse(self, k, st):
        """Undo plan step ``k`` (walking down backwards): the same poses, the leg
        travelling its swing path from the landing back to the lift-off point."""
        leg = st["leg"]
        name = f"{k + 1:02d} {LEG_ORDER[leg]}"
        path = self.raised_path(st["path"])
        if st["type"] == "two":
            split = int(st["split"])
            self.body_to(st["body2"], st["pitch2"], f"{name} iniş gövde-2")
            self.swing(leg, path[split:][::-1], f"{name} iniş kaldır", land=False)
            self.body_to(st["body"], st["pitch"], f"{name} iniş gövde")
            self.swing(leg, path[: split + 1][::-1], f"{name} iniş bas")
        else:
            self.body_to(st["body"], st["pitch"], f"{name} iniş gövde")
            self.swing(leg, path[::-1], f"{name} iniş adım")

    def append_reversed(self, frames, state):
        """Append ``frames`` played backwards in time; ``state`` is where they end."""
        for _, q, pitch, label in reversed(frames):
            self.t += 1.0 / self.params.rate_hz
            self.frames.append((self.t, q, pitch, label))
        self.state = state


def stand_feet(env, body):
    """World sole positions of the STAND pose for a level body at ``body``."""
    geom = LegGeometry.from_env(env)
    feet = np.array([geom.from_leg(leg, env._neutral_foot[leg]) for leg in range(6)])
    feet = feet + np.asarray(body, float)
    feet[:, 2] -= 0.0015  # the planner's soles sit 1.5 mm into the surface
    return feet


def stand_body(env, x, level_z):
    """Body origin of the STAND pose with its soles on a surface at ``level_z``."""
    return np.array([x, 0.0, level_z - float(env._neutral_foot[0, 2]) + env.config["foot_radius_m"]])


def build_sequence(env, plan, params=None, *, refoot=None, checker=None, refine=None):
    """Full sequence: start in STAND, re-foot to the plan's first state, every
    plan step, then back to the STAND footprint at the end.

    ``refoot(builder, target_feet_or_None, where)`` performs the flat re-foot
    moves (supplied by the planning tool, which owns the static checks).
    """
    b = SequenceBuilder(env, plan, params, checker=checker, refine=refine)
    body0 = stand_body(env, 0.0, env.course.start_height)
    b.start(body0, 0.0, stand_feet(env, body0))
    if refoot is not None:
        refoot(b, b.steps[0]["feet"], "start")
    for k, st in enumerate(b.steps):
        b.plan_step(k, st)
    if refoot is not None:
        refoot(b, None, "end")
    return b


# ------------------------------------------------------------------ runner
def lead_targets(frames, lead):
    """Joint targets sent ahead of time: frame ``i`` sends frame ``i + lead``,
    never past the last frame of the same label (a step's motion ends where
    it was planned to end).

    At 10 Hz the firmware's MANUAL limiter (24 deg/s, 60 deg/s^2) brakes
    towards every target it is about to reach, so a joint fed one frame at a
    time cannot run faster than ~12 deg/s and joints lag by different
    amounts: the soles then slide against each other. Two frames ahead every
    joint runs at its planned speed, all shifted by the same 0.2 s.
    """
    n = len(frames)
    if lead <= 0 or n == 0:
        return [f[1] for f in frames]
    end = [0] * n
    last = n - 1
    for i in range(n - 1, -1, -1):
        if i < n - 1 and frames[i + 1][3] != frames[i][3]:
            last = i
        end[i] = last
    return [frames[min(i + lead, end[i])][1] for i in range(n)]


def lead_index(frames, lead):
    """Index of the frame whose targets ``lead_targets`` sends at each frame."""
    n = len(frames)
    if lead <= 0 or n == 0:
        return list(range(n))
    end = [0] * n
    last = n - 1
    for i in range(n - 1, -1, -1):
        if i < n - 1 and frames[i + 1][3] != frames[i][3]:
            last = i
        end[i] = last
    return [min(i + lead, end[i]) for i in range(n)]


class FirmwareManualFilter:
    """ESP v57.38 MANUAL-mode trapezoidal limiter, per joint, in degrees."""

    def __init__(self, q0_rad):
        self.angle = np.degrees(np.asarray(q0_rad, float)).copy()
        self.velocity = np.zeros_like(self.angle)

    def step(self, target_rad, dt=FIRMWARE_DT):
        target = np.degrees(target_rad)
        diff = target - self.angle
        absdiff = np.abs(diff)
        stop_speed = np.sqrt(2.0 * FIRMWARE_MAX_ACCEL * absdiff)
        desired = np.sign(diff) * np.minimum(FIRMWARE_MAX_SPEED, stop_speed)
        dv = FIRMWARE_MAX_ACCEL * dt
        self.velocity += np.clip(desired - self.velocity, -dv, dv)
        step = self.velocity * dt
        snap = (absdiff < 0.04) | (np.abs(step) >= absdiff)
        self.angle = np.where(snap, target, self.angle + step)
        self.velocity = np.where(snap, 0.0, self.velocity)
        return np.radians(self.angle)


class SwitchGuard:
    """Foot-switch safety rule of the stair player (tools/apex_stair_sequence_player.py).

    A leg that lifts (labels ``NN LEG adım|kaldır``) must close its switch at
    least once after it lands. When a body shift ends (labels with ``gövde``)
    and at the end of the sequence, every leg standing on the stairs must have
    done so; otherwise that sole is not on a tread (missed nosing, slid off)
    and the player stops. A sole that touches lightly may open its switch
    again in a body shift; that is not an alarm.
    """

    def __init__(self):
        self.seen = np.ones(6, bool)

    def step(self, label, switches, first, ends, last):
        parts = label.split()
        leg = LEGS6.index(parts[1]) if len(parts) > 2 and parts[1] in LEGS6 else -1
        if first and leg >= 0 and parts[2] in ("adım", "kaldır"):
            self.seen[leg] = False
        self.seen |= np.asarray(switches, bool)
        if not (ends and ("gövde" in label or last)):
            return []
        lifted = leg if label.endswith("gövde-2") else -1
        return [LEGS6[k] for k in range(6) if k != lifted and not self.seen[k]]


class Touchdown:
    """Foot-switch touchdown during playback (what the Pi player does).

    A frame carrying touchdown data (``Frame.x``) is sent as its joint targets
    plus, per leg, ``jz * dz``: ``dz`` is how far above (+) or below (-) its
    planned tread that leg found the surface on its last landing. During a
    probe the leg descends below the plan until its switch closes; from then
    on it holds that target and ``dz`` becomes the found height. A probe that
    ends without the switch closing is a missed tread (the player stops).
    The switch is read once per 10 Hz frame, as the player reads telemetry.
    """

    PRESS_M = 0.004  # after the switch closes, the leg goes this much further and holds

    def __init__(self, env):
        self.env = env
        self.on = hasattr(env, "foot_switches")
        self.jz_active = None
        self.dz = np.zeros(6)
        self.active = -1
        self.hit = False
        self.hold = None
        self.last_fz = 0.0
        self.pz = 0.0
        self.misses = []
        self.found = []
        # A probe that reaches its end without the switch: the sole may still be
        # on the tread, lightly loaded. It must close before that leg lifts again.
        self.pending = {}  # leg -> label of the unconfirmed landing
        self.unconfirmed = 0

    def snapshot(self):
        return (self.dz.copy(), self.active, self.hit, None if self.hold is None else self.hold.copy(),
                self.last_fz, self.pz, list(self.misses), list(self.found), dict(self.pending),
                self.unconfirmed)  # fmt: skip

    def restore(self, snap):
        (dz, self.active, self.hit, hold, self.last_fz, self.pz, misses, found, pending,
         self.unconfirmed) = snap  # fmt: skip
        self.dz = dz.copy()
        self.hold = None if hold is None else hold.copy()
        self.misses, self.found, self.pending = list(misses), list(found), dict(pending)

    def target(self, q, x_now, x_sent, q_now, label):
        """Joint targets to send for this frame (``x_now``: the frame being played,
        ``x_sent``/``q``: the frame whose targets go out, ahead by the lead)."""
        if not self.on or x_sent is None:
            return q
        q = np.array(q, float)
        probe = None if x_now is None else x_now.get("probe")
        if probe is not None and self.active != probe:  # a probe begins
            self.active, self.hit, self.hold = probe, False, None
            self.dz[probe] = 0.0
            self.pz = x_now["pz"]
        elif probe is None and self.active >= 0:  # the probe ended
            if not self.hit:
                self.dz[self.active] = self.last_fz - self.pz
                self.pending[self.active] = label
                self.unconfirmed += 1
            self.active = -1
        lift = None if x_now is None else x_now.get("lift")
        if lift is not None and lift[0] in self.pending:  # lifting a leg never confirmed
            self.misses.append((self.pending.pop(lift[0]), LEGS6[lift[0]], round(self.dz[lift[0]], 4)))
        lift = x_sent.get("lift")
        dz = self.dz.copy()
        if lift is not None:
            leg, frac = lift
            dz[leg] *= 1.0 - frac
            if frac >= 1.0 - 1e-9:
                self.dz[leg] = 0.0
        jz = np.asarray(x_sent["jz"], float).reshape(6, 3)
        for leg in range(6):
            if dz[leg] != 0.0 and leg != self.active:
                q[3 * leg : 3 * leg + 3] += jz[leg] * dz[leg]
        if self.active >= 0:
            a = self.active
            if self.hit:
                q[3 * a : 3 * a + 3] = self.hold
            else:  # no lead while probing: the leg follows the frame being played
                q[3 * a : 3 * a + 3] = np.asarray(q_now, float)[3 * a : 3 * a + 3]
                self.last_fz = x_now["fz"]
                self.jz_active = np.asarray(x_now["jz"], float).reshape(6, 3)[a]
        return q

    def sense(self, q_sent):
        """After the frame: close the probe if the switch is on."""
        if not self.on:
            return
        switches = self.env.foot_switches()
        for leg in list(self.pending):
            if switches[leg]:
                del self.pending[leg]
        a = self.active
        if a >= 0 and not self.hit and switches[a]:
            self.hit = True
            self.hold = np.asarray(q_sent, float)[3 * a : 3 * a + 3] - self.jz_active * self.PRESS_M
            self.dz[a] = self.last_fz - self.PRESS_M - self.pz
            self.found.append(round(float(self.dz[a]), 4))


def _attitude(data):
    w, x, y, z = data.qpos[3:7]
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll, pitch


def run_sequence(env, frames, *, rate_hz=10.0, guard_deg=12.0, goal_level=None,
                 on_tick=None, tick_every=5, switch_guard=False):  # fmt: skip
    """Play ``frames`` (t, q, pitch, label) open loop; return episode metrics.

    The planned pitch convention is nose-up positive; MuJoCo's pitch about +y
    is nose-down positive, hence the sign below.
    """
    model, data = env.model, env.data
    chassis = set(env._chassis_geoms)
    terrain = set(env._terrain_ids)
    filt = FirmwareManualFilter(data.ctrl[env._legs].copy())
    per_frame = max(1, round((1.0 / rate_hz) / FIRMWARE_DT))
    metrics = {
        "max_tilt_error_deg": 0.0, "max_roll_deg": 0.0, "chassis_contact_s": 0.0,
        "abort": None, "fallen": False, "frames": len(frames), "max_servo_load": 0.0,
    }  # fmt: skip
    if env.link_metrics is not None:
        env.link_metrics.reset()
    observe = env.link_metrics.observe if env.link_metrics is not None else None
    step = 0
    start_z = float(data.qpos[2])
    label = "start"
    touch = Touchdown(env) if any(frame_x(f) is not None for f in frames[:50]) else None
    guard = SwitchGuard()
    for index, (_, q, planned_pitch, label) in enumerate(frames):
        if touch is not None:
            q = touch.target(q, frame_x(frames[index]), frame_x(frames[index]), q, label)
        for _ in range(per_frame):
            target = filt.step(q)
            env._apply_joint_targets(target, observe_contacts=observe)
            step += 1
            roll, pitch = _attitude(data)
            err = max(abs(math.degrees(roll)), abs(math.degrees(-pitch - planned_pitch)))
            metrics["max_tilt_error_deg"] = max(metrics["max_tilt_error_deg"], err)
            metrics["max_roll_deg"] = max(metrics["max_roll_deg"], abs(math.degrees(roll)))
            load = np.abs(data.actuator_force[env._legs]) / np.maximum(
                model.actuator_forcerange[env._legs, 1], 1e-6
            )
            metrics["max_servo_load"] = max(metrics["max_servo_load"], float(load.max()))
            for i in range(data.ncon):
                c = data.contact[i]
                if (c.geom1 in chassis and c.geom2 in terrain) or (
                    c.geom2 in chassis and c.geom1 in terrain
                ):
                    metrics["chassis_contact_s"] += FIRMWARE_DT
                    where = metrics.setdefault("chassis_contact_at", {})
                    where[label] = round(where.get(label, 0.0) + FIRMWARE_DT, 2)
                    break
            if abs(math.degrees(roll)) > 40 or abs(math.degrees(pitch)) > 50 or (
                not np.isfinite(data.qpos).all()
            ):
                metrics["fallen"] = True
            if on_tick is not None and step % tick_every == 0:
                on_tick(step, index, label, metrics)
            if metrics["fallen"]:
                break
            if guard_deg is not None and err > guard_deg:
                metrics["abort"] = f"{label}: eğim farkı {err:.1f}°"
                break
        # Foot-switch guard, as the Pi player runs it (switch_guard_check).
        if hasattr(env, "foot_switches"):
            first = index == 0 or frames[index - 1][3] != label
            ends = index + 1 == len(frames) or frames[index + 1][3] != label
            off = guard.step(label, env.foot_switches(), first, ends, index + 1 == len(frames))
            if off:
                metrics.setdefault("switch_alarms", []).append((label, off))
                if switch_guard and metrics["abort"] is None:
                    metrics["abort"] = f"{label}: ayak teması yok {','.join(off)}"
        if touch is not None:
            touch.sense(q)
            if touch.misses and metrics["abort"] is None:
                metrics["abort"] = f"{touch.misses[-1][0]}: {touch.misses[-1][1]} basamağı bulamadı"
        if metrics["fallen"] or metrics["abort"]:
            break
    if touch is not None:
        found = np.array(touch.found) if touch.found else np.zeros(1)
        metrics["touchdown"] = {"landings": len(touch.found), "misses": touch.misses,
                                "unconfirmed": touch.unconfirmed,
                                "dz_min_m": round(float(found.min()), 4), "dz_max_m": round(float(found.max()), 4)}
    # Let the last pose settle, then judge.
    if not (metrics["fallen"] or metrics["abort"]):
        last_q = frames[-1][1] if touch is None else q
        for _ in range(25):
            env._apply_joint_targets(filt.step(last_q), observe_contacts=observe)
    feet = data.xpos[env._foot_ids]
    contacts = env._contacts().astype(bool)
    metrics["sim_time_s"] = round(step * FIRMWARE_DT, 2)
    metrics["last_label"] = label
    metrics["body_z_change_m"] = round(float(data.qpos[2]) - start_z, 4)
    metrics["feet_z"] = feet[:, 2].round(4).tolist()
    metrics["contacts"] = int(contacts.sum())
    if env.link_metrics is not None:
        metrics["link"] = {k: (round(v, 4) if isinstance(v, float) else v)
                           for k, v in env.link_metrics.info().items()}  # fmt: skip
    if goal_level is not None:
        course = env.course
        want = course.flight.level_height(goal_level) + env.config["foot_radius_m"]
        on_goal = np.abs(feet[:, 2] - want) < 0.02
        metrics["feet_on_goal"] = int(on_goal.sum())
        metrics["success"] = bool(
            on_goal.all() and contacts.sum() >= 5 and not metrics["fallen"]
            and not metrics["abort"]
        )  # fmt: skip
    return metrics


class SequenceRunner:
    """The ``run_sequence`` chain, resumable in chunks, with a snapshot to rewind to.

    Used by the trainer: every environment plays the same chunk (one plan
    step) from its own committed state; a rejected chunk is rewound.
    """

    def __init__(self, env, rate_hz=10.0, lead_frames=0):
        self.env = env
        self.lead = int(lead_frames)
        self.filt = FirmwareManualFilter(env.data.ctrl[env._legs].copy())
        self.per_frame = max(1, round((1.0 / rate_hz) / FIRMWARE_DT))
        self.chassis = set(env._chassis_geoms)
        self.terrain = set(env._terrain_ids)
        # Leg geoms by leg (rf_, rm_, ... prefixes); soles are the only part
        # meant to touch the stairs, and no leg should touch another.
        model = env.model
        prefixes = ("rf_", "rm_", "rr_", "lf_", "lm_", "lr_")
        self.leg_of = np.full(model.ngeom, -1)
        self.sole = np.zeros(model.ngeom, bool)
        for g in range(model.ngeom):
            name = model.geom(g).name or ""
            if name[:3] in prefixes:
                self.leg_of[g] = prefixes.index(name[:3])
                self.sole[g] = name.endswith("foot_geom") or "_tibia_sole" in name
        self._force = np.zeros(6)
        self.ticks = 0
        self.touch = Touchdown(env)
        self._saved = mujoco.MjData(env.model)
        self.commit()

    def commit(self):
        env = self.env
        mujoco.mj_copyData(self._saved, env.model, env.data)
        self._filt = (self.filt.angle.copy(), self.filt.velocity.copy(), self.ticks)
        self._touch = self.touch.snapshot()

    def rewind(self):
        env = self.env
        mujoco.mj_copyData(env.data, env.model, self._saved)
        angle, velocity, self.ticks = self._filt
        self.filt.angle, self.filt.velocity = angle.copy(), velocity.copy()
        self.touch.restore(self._touch)

    def run(self, frames, *, give_up_deg=25.0, on_tick=None, tick_every=10):
        env, data, model = self.env, self.env.data, self.env.model
        m = {"max_tilt_error_deg": 0.0, "max_roll_deg": 0.0, "chassis_contact_s": 0.0,
             "fallen": False, "max_servo_load": 0.0, "saturated_s": 0.0, "min_contacts": 6,
             "shin_load_s": 0.0, "max_shin_load_n": 0.0, "interleg_s": 0.0,
             "max_interleg_n": 0.0}  # fmt: skip
        err = 0.0
        targets = lead_targets(frames, self.lead)
        sent_index = lead_index(frames, self.lead)
        probing = any(frame_x(f) is not None for f in frames)
        miss0 = len(self.touch.misses)
        for index, (_, _q, planned_pitch, label) in enumerate(frames):
            q = targets[index]
            if probing:
                q = self.touch.target(q, frame_x(frames[index]), frame_x(frames[sent_index[index]]), _q, label)
            for _ in range(self.per_frame):
                env._apply_joint_targets(self.filt.step(q))
                self.ticks += 1
                roll, pitch = _attitude(data)
                err = max(abs(math.degrees(roll)), abs(math.degrees(-pitch - planned_pitch)))
                m["max_tilt_error_deg"] = max(m["max_tilt_error_deg"], err)
                m["max_roll_deg"] = max(m["max_roll_deg"], abs(math.degrees(roll)))
                load = np.abs(data.actuator_force[env._legs]) / np.maximum(
                    model.actuator_forcerange[env._legs, 1], 1e-6
                )
                m["max_servo_load"] = max(m["max_servo_load"], float(load.max()))
                if load.max() > 0.995:
                    m["saturated_s"] += FIRMWARE_DT
                chassis = interleg = False
                shin = between = 0.0
                for i in range(data.ncon):
                    c = data.contact[i]
                    g1, g2 = c.geom1, c.geom2
                    if (g1 in self.chassis and g2 in self.terrain) or (
                        g2 in self.chassis and g1 in self.terrain
                    ):
                        chassis = True
                    l1, l2 = self.leg_of[g1], self.leg_of[g2]
                    if l1 >= 0 and l2 >= 0 and l1 != l2:
                        mujoco.mj_contactForce(model, data, i, self._force)
                        between = max(between, abs(self._force[0]))
                        interleg |= abs(self._force[0]) > 1.0  # N; contacts within margin carry none
                    elif (l1 >= 0 and not self.sole[g1] and g2 in self.terrain) or (
                        l2 >= 0 and not self.sole[g2] and g1 in self.terrain
                    ):
                        mujoco.mj_contactForce(model, data, i, self._force)
                        shin += abs(self._force[0])
                if chassis:
                    m["chassis_contact_s"] += FIRMWARE_DT
                if interleg:
                    m["interleg_s"] += FIRMWARE_DT
                if shin > 2.0:  # N: a leg link (not the sole) bearing on the stairs
                    m["shin_load_s"] += FIRMWARE_DT
                m["max_shin_load_n"] = max(m["max_shin_load_n"], shin)
                m["max_interleg_n"] = max(m["max_interleg_n"], between)
                if self.ticks % 5 == 0:
                    m["min_contacts"] = min(m["min_contacts"], int(env._contacts().sum()))
                if abs(math.degrees(roll)) > 40 or abs(math.degrees(pitch)) > 50 or (
                    not np.isfinite(data.qpos).all()
                ):
                    m["fallen"] = True
                if on_tick is not None and self.ticks % tick_every == 0:
                    on_tick(self, label)
                if m["fallen"] or err > give_up_deg:
                    m["probe_misses"] = self.touch.misses[miss0:]
                    m["end_tilt_error_deg"] = err
                    touch = self.sole_touch()
                    m["end_contacts"] = int(touch.sum())
                    m["end_missing"] = [LEGS6[i] for i, c in enumerate(touch) if not c]
                    return m
            if probing:
                self.touch.sense(q)
        if probing and self.touch.active >= 0 and index == len(frames) - 1:
            pass  # a probe never ends a chunk (settle frames follow every landing)
        m["probe_misses"] = self.touch.misses[miss0:]
        m["end_tilt_error_deg"] = err
        touch = self.sole_touch()
        m["end_contacts"] = int(touch.sum())
        m["end_missing"] = [LEGS6[i] for i, c in enumerate(touch) if not c]
        return m

    def sole_touch(self, gap_m=0.0025):
        """Per leg: the sole touches a surface (within ``gap_m``, 2.5 mm: no visible gap), however light the load.

        Six planted soles share the weight unevenly (one may carry < 0.2 N,
        the foot switch threshold) while still standing on the tread; a sole
        is missing only when it is really off the surface.
        """
        data = self.env.data
        out = np.zeros(6, bool)
        for i in range(data.ncon):
            c = data.contact[i]
            if c.dist > gap_m:
                continue
            for g in (c.geom1, c.geom2):
                if self.sole[g]:
                    out[self.leg_of[g]] = True
        return out


LEGS6 = ("RF", "RM", "RR", "LF", "LM", "LR")


def _x_json(x):
    if x is None:
        return None
    out = {"jz": np.round(np.asarray(x["jz"], float), 3).tolist()}
    if x.get("probe") is not None:
        out.update(probe=int(x["probe"]), fz=round(x["fz"], 5), pz=round(x["pz"], 5))
    if x.get("lift") is not None:
        out["lift"] = [int(x["lift"][0]), round(float(x["lift"][1]), 4)]
    return out


def _x_load(r):
    x = r.get("x")
    if x is None:
        return None
    return {"jz": np.asarray(x["jz"], np.float32), "probe": x.get("probe"), "fz": x.get("fz"),
            "pz": x.get("pz"), "lift": tuple(x["lift"]) if x.get("lift") else None}  # fmt: skip


def save_frames(path, frames, meta):
    rows = []
    for f in frames:
        t, q, p, lb = f
        row = {"t": round(t, 3), "q": np.round(q, 5).tolist(), "pitch": round(float(p), 5), "label": lb}
        x = _x_json(frame_x(f))
        if x is not None:
            row["x"] = x
        rows.append(row)
    path.write_text(json.dumps({"meta": meta, "frames": rows}), encoding="utf-8")


def load_frames(path):
    blob = json.loads(path.read_text(encoding="utf-8"))
    return blob["meta"], [
        make_frame(r["t"], np.asarray(r["q"], float), r["pitch"], r["label"], _x_load(r))
        for r in blob["frames"]
    ]


__all__ = [
    "SequenceParams", "SequenceBuilder", "build_sequence", "run_sequence", "Frame", "make_frame",
    "frame_x", "Touchdown",
    "FirmwareManualFilter", "SequenceRunner", "save_frames", "load_frames", "check_stance",
]  # fmt: skip
