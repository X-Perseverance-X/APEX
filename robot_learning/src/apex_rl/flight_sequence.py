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
from dataclasses import asdict, dataclass

import mujoco
import numpy as np

from .ascent_planner import LegGeometry, check_stance, rotation, world_to_leg
from .contract import LEG_ORDER

MINJERK_V = 1.875  # peak / mean speed of a minimum-jerk move
MINJERK_A = 5.7735  # peak acceleration * T^2 / distance
FIRMWARE_MAX_SPEED = 24.0  # deg/s, MANUAL_LAB_MAX_SPEED_DEG_S (v57.38)
FIRMWARE_MAX_ACCEL = 60.0  # deg/s^2, MANUAL_LAB_MAX_ACCEL_DEG_S2
FIRMWARE_DT = 0.020
CORNERS = (0, 6, 12, 18)  # swing_path key points: lift-off, up, over, landing


@dataclass
class SequenceParams:
    speed_deg_s: float = 21.0  # peak joint speed (firmware MANUAL cap: 24 deg/s)
    accel_deg_s2: float = 50.0  # firmware cap: 60 deg/s^2
    crest_extra_m: float = 0.0  # added swing height over the planned crest
    press_m: float = 0.0  # landing target below the planned sole height (pressing loads
    # the stiff position servos against each other; 3 mm tipped the body in tests)
    settle_s: float = 0.25  # hold after every touchdown
    body_settle_s: float = 0.10  # hold after every body shift
    rate_hz: float = 10.0
    min_move_s: float = 0.5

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
    def ik(self, body, pitch, feet):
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
        return np.clip(q, self.low, self.high), ok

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
    def _emit(self, pose_at, label, *, min_s=None):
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
        v, acc = p.speed_deg_s, p.accel_deg_s2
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
            self.frames.append((self.t, q, pitch, label))
        return duration

    def _hold(self, seconds, label):
        if not self.frames or seconds <= 0:
            return
        _, q, pitch, _ = self.frames[-1]
        for _ in range(math.ceil(seconds * self.params.rate_hz)):
            self.t += 1.0 / self.params.rate_hz
            self.frames.append((self.t, q, pitch, label))

    # ------------------------------------------------------------- motions
    def start(self, body, pitch, feet):
        q, ok = self.ik(body, pitch, feet)
        if not ok:
            raise ValueError("start pose is not reachable")
        self.state = (np.asarray(body, float), float(pitch), np.asarray(feet, float).copy())
        self.frames.append((0.0, q, pitch, "start"))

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

    def swing(self, leg, path, label, *, land=True):
        body, pitch, feet = self.state
        path = np.asarray(path, float).copy()
        if land:
            path[-1, 2] -= self.params.press_m
        start = feet[leg].copy()
        path[0] = start  # lift from where the (pressed) sole actually is
        # Corner-to-corner moves; each stops, so the firmware limiter never cuts a corner.
        stops = sorted({0, len(path) - 1, *[c for c in CORNERS if c < len(path)]})
        for a, b in zip(stops, stops[1:]):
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

            self._emit(pose_at, label, min_s=0.2)
        feet = feet.copy()
        feet[leg] = path[-1]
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
            self.body_to(st["body2"], st["pitch2"], f"{name} gövde-2")
            self.swing(leg, path[split:], f"{name} bas")
        else:
            self.swing(leg, path, f"{name} adım")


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


def _attitude(data):
    w, x, y, z = data.qpos[3:7]
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll, pitch


def run_sequence(env, frames, *, rate_hz=10.0, guard_deg=12.0, goal_level=None,
                 on_tick=None, tick_every=5):  # fmt: skip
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
    for index, (_, q, planned_pitch, label) in enumerate(frames):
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
        if metrics["fallen"] or metrics["abort"]:
            break
    # Let the last pose settle, then judge.
    if not (metrics["fallen"] or metrics["abort"]):
        for _ in range(25):
            env._apply_joint_targets(filt.step(frames[-1][1]), observe_contacts=observe)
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
        self._saved = mujoco.MjData(env.model)
        self.commit()

    def commit(self):
        env = self.env
        mujoco.mj_copyData(self._saved, env.model, env.data)
        self._filt = (self.filt.angle.copy(), self.filt.velocity.copy(), self.ticks)

    def rewind(self):
        env = self.env
        mujoco.mj_copyData(env.data, env.model, self._saved)
        angle, velocity, self.ticks = self._filt
        self.filt.angle, self.filt.velocity = angle.copy(), velocity.copy()

    def run(self, frames, *, give_up_deg=25.0, on_tick=None, tick_every=10):
        env, data, model = self.env, self.env.data, self.env.model
        m = {"max_tilt_error_deg": 0.0, "max_roll_deg": 0.0, "chassis_contact_s": 0.0,
             "fallen": False, "max_servo_load": 0.0, "saturated_s": 0.0, "min_contacts": 6,
             "shin_load_s": 0.0, "max_shin_load_n": 0.0, "interleg_s": 0.0,
             "max_interleg_n": 0.0}  # fmt: skip
        err = 0.0
        targets = lead_targets(frames, self.lead)
        for index, (_, _q, planned_pitch, label) in enumerate(frames):
            q = targets[index]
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
                    m["end_tilt_error_deg"] = err
                    touch = self.sole_touch()
                    m["end_contacts"] = int(touch.sum())
                    m["end_missing"] = [LEGS6[i] for i, c in enumerate(touch) if not c]
                    return m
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


def save_frames(path, frames, meta):
    rows = [
        {"t": round(t, 3), "q": np.round(q, 5).tolist(), "pitch": round(float(p), 5), "label": lb}
        for t, q, p, lb in frames
    ]
    path.write_text(json.dumps({"meta": meta, "frames": rows}), encoding="utf-8")


def load_frames(path):
    blob = json.loads(path.read_text(encoding="utf-8"))
    return blob["meta"], [
        (r["t"], np.asarray(r["q"], float), r["pitch"], r["label"]) for r in blob["frames"]
    ]


__all__ = [
    "SequenceParams", "SequenceBuilder", "build_sequence", "run_sequence",
    "FirmwareManualFilter", "SequenceRunner", "save_frames", "load_frames", "check_stance",
]  # fmt: skip
