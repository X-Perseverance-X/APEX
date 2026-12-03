"""Play a ClimbGait in the simulation and score it.

The chain is the robot's: 50 Hz joint targets -> firmware MANUAL limiter
(speed/accel parameters, the v57 constants are 24 deg/s and 60 deg/s^2) ->
servos (torque and target-rate limits of the model).

Foot-switch gated touchdown: when a swing ends and its switch is still open,
the reference clock waits (up to ``max_wait_s``) while that sole keeps going
down (up to ``probe_m``) until the switch closes; a switch that closes during
the set-down freezes that sole where it touched. This absorbs riser height
errors without a stop when the stair is as planned.

Hard failures (constraints as terminations): chassis or camera/ToF nose
touching or within ``nose_gap_m`` of the stairs, tilt error over
``tilt_limit_deg``, fall, non-finite state.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from ..flight_sequence import FIRMWARE_DT, _attitude
from .gait import ClimbGait, GaitParams


class Limiter:
    """Firmware MANUAL trapezoidal limiter with adjustable speed/accel (deg/s, deg/s^2)."""

    def __init__(self, q0_rad, speed=24.0, accel=60.0):
        self.speed, self.accel = float(speed), float(accel)
        self.angle = np.degrees(np.asarray(q0_rad, float)).copy()
        self.velocity = np.zeros_like(self.angle)

    def step(self, target_rad, dt=FIRMWARE_DT):
        target = np.degrees(target_rad)
        diff = target - self.angle
        absdiff = np.abs(diff)
        desired = np.sign(diff) * np.minimum(self.speed, np.sqrt(2.0 * self.accel * absdiff))
        dv = self.accel * dt
        self.velocity += np.clip(desired - self.velocity, -dv, dv)
        step = self.velocity * dt
        snap = (absdiff < 0.04) | (np.abs(step) >= absdiff)
        self.angle = np.where(snap, target, self.angle + step)
        self.velocity = np.where(snap, 0.0, self.velocity)
        return np.radians(self.angle)


class Climber:
    def __init__(self, env, params: GaitParams | None = None, *, speed=120.0, accel=600.0,
                 probe_m=0.02, probe_speed=0.10, max_wait_s=0.6, tilt_limit_deg=15.0,
                 nose_gap_m=0.02, residual=None):  # fmt: skip
        self.env = env
        self.gait = ClimbGait(env, params)
        self.speed, self.accel = speed, accel
        self.probe_m, self.probe_speed, self.max_wait_s = probe_m, probe_speed, max_wait_s
        self.tilt_limit = tilt_limit_deg
        self.nose_gap = nose_gap_m
        self.residual = residual  # optional callable(obs) -> 18 joint offsets (rad)
        self.chassis = set(env._chassis_geoms)
        self.terrain = set(env._terrain_ids)
        model = env.model
        prefixes = ("rf_", "rm_", "rr_", "lf_", "lm_", "lr_")
        self.sole = np.zeros(model.ngeom, bool)
        self.leg_of = np.full(model.ngeom, -1)
        for g in range(model.ngeom):
            name = model.geom(g).name or ""
            if name[:3] in prefixes:
                self.leg_of[g] = prefixes.index(name[:3])
                self.sole[g] = name.endswith("foot_geom") or "_tibia_sole" in name
        sensors = env.config.get("sensors", {})
        self.nose_pts = np.array([sensors[k]["xyz_m"] for k in ("camera", "tof") if k in sensors]
                                 + [[0.235, 0.0, 0.03]])  # fmt: skip  front lip of the head
        self._force = np.zeros(6)

    # ------------------------------------------------------------ helpers
    def _nose_clearance(self):
        d = self.env.data
        rot = d.xmat[self.env._base_id].reshape(3, 3)
        pts = d.qpos[:3] + self.nose_pts @ rot.T
        g = self.gait
        worst = np.inf
        for p in pts:
            for dx in (-0.03, 0.0, 0.03):
                worst = min(worst, p[2] - g.surface(p[0] + dx))
        return worst

    def run(self, *, on_tick=None, tick_every=5, time_limit_s=None):
        env, data, model, g = self.env, self.env.data, self.env.model, self.gait
        q0 = data.ctrl[env._legs].copy()
        filt = Limiter(q0, self.speed, self.accel)
        t_ref, t_wall = 0.0, 0.0
        limit = time_limit_s or (g.t_end * 1.5 + 10.0)
        m = {"success": False, "fail": None, "time_s": 0.0, "max_tilt_err_deg": 0.0,
             "min_nose_gap_m": np.inf, "chassis_s": 0.0, "shin_s": 0.0, "waits_s": 0.0,
             "probe_miss": 0, "max_load": 0.0, "saturated_s": 0.0}  # fmt: skip
        dz = np.zeros(6)  # stance offset of each sole (found surface - plan)
        frozen = np.full(6, np.nan)  # target z where a setting-down sole touched
        probing = np.zeros(6, bool)  # swing over, no contact yet: keep going down
        waiting = 0.0
        last_sw = np.zeros(6, bool)
        while t_wall < limit:
            body, pitch, feet, swinging, prog = g.state(t_ref)
            switches = env.foot_switches() if hasattr(env, "foot_switches") else np.ones(6, bool)
            for leg in range(6):
                if swinging[leg] and not last_sw[leg]:  # lift-off: plan point again
                    dz[leg], frozen[leg], probing[leg] = 0.0, np.nan, False
                if swinging[leg] and prog[leg] > 1.0 - g.p.land_frac and switches[leg] \
                        and np.isnan(frozen[leg]):
                    frozen[leg] = feet[leg, 2]
                if last_sw[leg] and not swinging[leg]:  # swing just ended
                    if not np.isnan(frozen[leg]):
                        dz[leg] = frozen[leg] - 0.002 - feet[leg, 2]
                    elif not switches[leg]:
                        probing[leg] = True
                if probing[leg]:
                    if switches[leg] or -dz[leg] >= self.probe_m or waiting >= self.max_wait_s:
                        if not switches[leg]:
                            m["probe_miss"] += 1
                        probing[leg] = False
                    else:
                        dz[leg] -= self.probe_speed * FIRMWARE_DT
            hold = bool(probing.any())
            if not hold:
                waiting = 0.0
            target = feet.copy()
            for leg in range(6):
                if swinging[leg]:
                    if not np.isnan(frozen[leg]):
                        target[leg, 2] = max(target[leg, 2], frozen[leg] - 0.002)
                else:
                    target[leg, 2] += dz[leg]
            q, _ = g.joints(body, pitch, target)
            if self.residual is not None:
                q = q + self.residual(self, q, switches)
            cmd = filt.step(np.clip(q, env.joint_low, env.joint_high))
            env._apply_joint_targets(cmd)
            last_sw = swinging
            t_wall += FIRMWARE_DT
            if hold:
                waiting += FIRMWARE_DT
                m["waits_s"] += FIRMWARE_DT
            else:
                t_ref += FIRMWARE_DT
            # ---- metrics / terminations
            roll, pit = _attitude(data)
            err = max(abs(math.degrees(roll)), abs(math.degrees(-pit - pitch)))
            m["max_tilt_err_deg"] = max(m["max_tilt_err_deg"], err)
            load = np.abs(data.actuator_force[env._legs]) / np.maximum(
                model.actuator_forcerange[env._legs, 1], 1e-6)
            m["max_load"] = max(m["max_load"], float(load.max()))
            if load.max() > 0.995:
                m["saturated_s"] += FIRMWARE_DT
            chassis = False
            shin = 0.0
            for i in range(data.ncon):
                c = data.contact[i]
                g1, g2 = c.geom1, c.geom2
                if (g1 in self.chassis and g2 in self.terrain) or (g2 in self.chassis and g1 in self.terrain):
                    chassis = True
                l1, l2 = self.leg_of[g1], self.leg_of[g2]
                if (l1 >= 0 and not self.sole[g1] and g2 in self.terrain) or (
                    l2 >= 0 and not self.sole[g2] and g1 in self.terrain):
                    mujoco.mj_contactForce(model, data, i, self._force)
                    shin += abs(self._force[0])
            gap = self._nose_clearance()
            m["min_nose_gap_m"] = min(m["min_nose_gap_m"], gap)
            if chassis:
                m["chassis_s"] += FIRMWARE_DT
            if shin > 2.0:
                m["shin_s"] += FIRMWARE_DT
            if on_tick is not None and int(round(t_wall / FIRMWARE_DT)) % tick_every == 0:
                on_tick(self, t_ref)
            fail = None
            if not np.isfinite(data.qpos).all():
                fail = "sayısal"
            elif abs(math.degrees(roll)) > 40 or abs(math.degrees(pit)) > 55:
                fail = "düştü"
            elif chassis:
                fail = "gövde basamağa değdi"
            elif gap < self.nose_gap:
                fail = "kamera basamağa çok yakın"
            elif err > self.tilt_limit:
                fail = f"eğim farkı {err:.0f}°"
            if fail:
                m["fail"], m["time_s"], m["t_ref"] = fail, t_wall, t_ref
                return m
            if t_ref >= g.t_end:
                break
        m["time_s"], m["t_ref"] = t_wall, t_ref
        top = g.top
        feet_z = data.xpos[env._foot_bid][:, 2]
        on_top = int(np.sum(feet_z > top - 0.01))
        m["feet_on_top"] = on_top
        m["success"] = bool(on_top == 6 and data.qpos[0] > g.goal_x - 0.15)
        if not m["success"] and m["fail"] is None:
            m["fail"] = f"bitmedi ({on_top}/6 ayak üstte)"
        return m
