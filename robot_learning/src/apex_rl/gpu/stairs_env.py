"""Batched stair-climbing environment on the GPU (MuJoCo Warp + PyTorch).

Thousands of META-1 robots climb the home flight's straight part at once,
each world with its own riser height (curriculum 0-22 cm), centre of mass,
mass, friction, supply voltage, servo strength and coxa play.

What the policy sees is what the Pi has on the real robot (blind):
  base tilt (gravity in the body frame, from the MPU6050), gyro, the six foot
  switches, the joint angles it commanded after the firmware limiter (the
  servos give no feedback), its last action, the riser height of the stair
  (entered or measured with the ToF), a gait clock. Three frames stacked.
The critic also sees privileged state (velocity, true joint angles, contact
forces, the sampled robot).

Action: 18 joint targets around the STAND pose, 50 Hz, through the firmware
limiter (default 180 deg/s, 900 deg/s^2) and the servo model (target rate
230/170/230 deg/s, torque 75 % of stall x voltage x strength, play).

Hard failures end the episode (constraints as terminations): chassis or
camera/head touching a stair, the floor, the wall or the banister; tilt over
50 deg. Success: the body past the top landing goal with every sole up.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np
import torch
import warp as wp

import mujoco_warp as mjw

@wp.kernel
def _servo_kernel(cmd: wp.array2d(dtype=float), servo: wp.array2d(dtype=float), play: wp.array2d(dtype=float),
                  rate_dt: wp.array(dtype=float), qadr: wp.array(dtype=int), qpos: wp.array2d(dtype=float),
                  ctrl: wp.array2d(dtype=float)):  # fmt: skip
    """One physics substep of the servo model: target-rate limit, then play (dead zone)."""
    w, j = wp.tid()
    s = servo[w, j]
    d = rate_dt[j]
    s = wp.max(wp.min(cmd[w, j], s + d), s - d)
    servo[w, j] = s
    q = qpos[w, qadr[j]]
    e = s - q
    b = play[w, j]
    m = wp.max(wp.abs(e) - b, 0.0)
    ctrl[w, j] = q + wp.sign(e) * m


RISES = tuple(round(0.01 * i, 2) for i in range(23))  # 0 (flat: learn to walk) ... 22 cm
MAX_RISE = 0.22
LEG_JOINTS = ("coxa", "femur", "tibia") * 6
# Height scan around the body (x forward, y left), like Isaac Lab's height scanner:
# 11 x 5 points from 25 cm behind to 75 cm ahead. In the simulation it is read
# from the stair geometry; on the robot it comes from the known stair dimensions
# and the robot's position on them (LiDAR/ToF), no camera rendering involved.
SCAN = [(x, y) for x in np.linspace(-0.25, 0.75, 11) for y in (-0.25, -0.12, 0.0, 0.12, 0.25)]
HEAD_POINTS = ((0.213, 0.0, 0.05), (0.2145, 0.0, 0.064), (0.235, 0.0, 0.03))  # camera, ToF, head lip


@dataclass
class EnvConfig:
    nworld: int = 1024
    episode_s: float = 20.0
    control_dt: float = 0.02
    substeps: int = 10
    action_scale: float = 0.25  # rad: policy residual on top of the tripod reference
    limiter_speed: float = 180.0  # deg/s (firmware MANUAL limiter, raised)
    limiter_accel: float = 900.0
    start_level: int = 0  # index into RISES (flat floor: learn to walk first)
    max_level: int = len(RISES) - 1
    v_target: float = 0.25  # m/s (tripod reference walks ~0.2-0.24 m/s on flat ground)
    flat_goal_m: float | None = 1.0  # None preserves the older full-course flat goal
    history: int = 3
    com_range: tuple = (0.0, 0.02)
    mass_range: tuple = (0.9, 1.1)
    friction_range: tuple = (0.55, 1.0)
    volts_range: tuple = (6.5, 8.4)
    strength_range: tuple = (0.85, 1.0)
    coxa_play_deg: tuple = (0.5, 2.0)
    other_play_deg: tuple = (0.0, 0.4)
    obs_noise: float = 1.0
    smooth_stairs: bool = False
    seed: int = 0


def build_mujoco_model():
    """The META-1 + flight model at the highest riser (2026-12 hardware)."""
    import os

    os.environ.setdefault("APEX_HW", "2026-12")
    from ..flight16 import FlightEnv

    env = FlightEnv(f"open{int(round(MAX_RISE * 100))}-up-5", randomize=False, hardware="2026-12")
    env.reset(seed=0)
    return env


class GpuStairs:
    def __init__(self, cfg: EnvConfig, device="cuda:0"):
        self.cfg = cfg
        self.device = torch.device(device)
        wp.init()
        self.wp_device = "cuda:0" if self.device.type == "cuda" else "cpu"
        wp.set_device(self.wp_device)
        self.host = build_mujoco_model()
        env = self.host
        m = env.model
        self.mjm = m
        N = cfg.nworld
        self.N = N
        g = torch.Generator(device="cpu").manual_seed(cfg.seed)
        self.gen = g
        # ------------------------------------------------ indices
        self.base = m.body("base").id
        legs_act = list(range(18))
        self.qadr = torch.tensor([m.jnt_qposadr[m.actuator_trnid[a, 0]] for a in legs_act], device=self.device)
        self.vadr = torch.tensor([m.jnt_dofadr[m.actuator_trnid[a, 0]] for a in legs_act], device=self.device)
        self.low = torch.tensor(env.joint_low, device=self.device, dtype=torch.float32)
        self.high = torch.tensor(env.joint_high, device=self.device, dtype=torch.float32)
        sadr = {m.sensor(i).name: (m.sensor_adr[i], m.sensor_dim[i]) for i in range(m.nsensor)}
        self.gyro_adr = sadr["imu_gyro"][0]
        self.touch_adr = torch.tensor([sadr[f"{l}_contact"][0] for l in ("rf", "rm", "rr", "lf", "lm", "lr")],
                                      device=self.device)  # fmt: skip
        self.foot_bid = torch.tensor(env._foot_bid, device=self.device)
        course = env.course
        self.edges = torch.tensor(course.step_edges, device=self.device, dtype=torch.float32)
        self.goal_x = float(course.goal)
        self.tread = course.flight.tread_m
        names = [m.geom(i).name or "" for i in range(m.ngeom)]
        chassis = set(env._chassis_geoms)
        solid = [i for i, n in enumerate(names) if n.startswith(("course_step", "course_nosing", "course_wall",
                                                                  "course_baluster")) or n == "floor"]  # fmt: skip
        stairs = [i for i, n in enumerate(names) if n.startswith(("course_step", "course_nosing", "course_wall",
                                                                   "course_baluster"))]  # fmt: skip
        self.is_stair = torch.zeros(m.ngeom, dtype=torch.bool, device=self.device)
        self.is_stair[stairs] = True
        self.tof_adr = sadr["forward_tof"][0]
        self.is_chassis = torch.zeros(m.ngeom, dtype=torch.bool, device=self.device)
        self.is_chassis[list(chassis)] = True
        self.is_solid = torch.zeros(m.ngeom, dtype=torch.bool, device=self.device)
        self.is_solid[solid] = True
        prefixes = ("rf_", "rm_", "rr_", "lf_", "lm_", "lr_")
        self.is_link = torch.tensor([n[:3] in prefixes and not (n.endswith("foot_geom") or "_tibia_sole" in n)
                                     and (m.geom_contype[i] or m.geom_conaffinity[i]) for i, n in enumerate(names)],
                                    device=self.device)  # fmt: skip
        # stair geoms that move with the riser height (step k, nosing k, balusters on step k)
        shift = np.zeros(m.ngeom)
        for k in range(1, 6):
            for n in (f"course_step_{k}", f"course_nosing_{k}"):
                shift[m.geom(n).id] = k
        for j in range(10):
            n = f"course_baluster_{j + 1}"
            if n in names:
                shift[m.geom(n).id] = j // 2 + 1
        self.rise_mult = torch.tensor(shift, device=self.device, dtype=torch.float32)
        self.stair_ids = torch.nonzero(self.rise_mult > 0).flatten()
        assert all(m.geom_bodyid[i] == 0 for i in self.stair_ids.tolist())  # world geoms: xpos = pos
        self.terrain_fric = torch.tensor([i for i, n in enumerate(names) if n.startswith(("course_step", "course_nosing"))
                                          or n == "floor" or n.endswith("foot_geom") or "_tibia_sole" in n],
                                         device=self.device)  # fmt: skip
        # ------------------------------------------------ device model/data
        batch = {k: N for k in ("geom_pos", "geom_friction", "body_ipos", "body_mass", "actuator_forcerange")}
        self.wm = mjw.put_model(m, batch_sizes=batch)
        self.wd = mjw.put_data(m, env.data, nworld=N, nconmax=96, njmax=420)
        T = wp.to_torch
        self.qpos, self.qvel, self.ctrl = T(self.wd.qpos), T(self.wd.qvel), T(self.wd.ctrl)
        self.sens = T(self.wd.sensordata)
        self.xquat, self.xpos = T(self.wd.xquat), T(self.wd.xpos)
        self.cfrc = T(self.wd.cfrc_ext)
        self.geom_pos, self.geom_fric = T(self.wm.geom_pos), T(self.wm.geom_friction)
        # MuJoCo Warp computes geom_xpos of world (static) geoms ONCE in
        # put_data and never again (smooth._geom_local_to_global returns early
        # for them). Moving a stair per world therefore needs geom_xpos written
        # too, or the collision stays at the 22 cm build (bug until 2026-12-03:
        # every world walked into a 22 cm step, hence "hit" and no success).
        self.geom_xpos = T(self.wd.geom_xpos)
        self.body_ipos, self.body_mass = T(self.wm.body_ipos), T(self.wm.body_mass)
        self.frange = T(self.wm.actuator_forcerange)
        self.nacon, self.con_geom, self.con_world = T(self.wd.nacon), T(self.wd.contact.geom), T(self.wd.contact.worldid)
        self.qacc_ws = T(self.wd.qacc_warmstart)
        self.geom_pos0 = self.geom_pos[0].clone()
        self.fric0 = self.geom_fric[0].clone()
        self.ipos0 = self.body_ipos[0].clone()
        self.mass0 = self.body_mass[0].clone()
        torque = torch.tensor(env._leg_force_range[:, 1], device=self.device, dtype=torch.float32)  # at 8.2 V
        self.torque_8v2 = torque
        self.frange0 = self.frange[0].clone()
        self.qpos0 = self.qpos[0].clone()
        self.ctrl0 = self.ctrl[0].clone()
        self.q_nom = self.ctrl0[:18].clone()
        # tripod reference gait (residual RL: the policy corrects a walking gait,
        # it does not have to discover walking from zero)
        from . import tripod_ref as TR

        base, bump = TR.build(env)
        self.ref_base = torch.tensor(base, device=self.device, dtype=torch.float32)
        self.ref_bump = torch.tensor(bump, device=self.device, dtype=torch.float32)
        self.TR = TR
        # ------------------------------------------------ per-world state
        z = lambda *s: torch.zeros(*s, device=self.device)  # noqa: E731
        self.level = torch.full((N,), cfg.start_level, device=self.device, dtype=torch.long)
        self.rise = z(N)
        self.fw_angle = z(N, 18)  # firmware limiter state (deg)
        self.fw_vel = z(N, 18)
        self.rate = torch.deg2rad(torch.tensor([230.0 if j != "femur" else 170.0 for j in LEG_JOINTS],
                                               device=self.device))  # fmt: skip
        # servo state, command and play live in Warp arrays (the substep loop is a CUDA graph)
        self.w_servo = wp.zeros((N, 18), dtype=float, device=self.wp_device)
        self.w_cmd = wp.zeros((N, 18), dtype=float, device=self.wp_device)
        self.w_play = wp.zeros((N, 18), dtype=float, device=self.wp_device)
        self.w_rate = wp.array((self.rate * m.opt.timestep).cpu().numpy().astype(np.float32), dtype=float,
                               device=self.wp_device)  # fmt: skip
        self.w_qadr = wp.array(self.qadr.cpu().numpy().astype(np.int32), dtype=int, device=self.wp_device)
        self.servo, self.cmd_t, self.play = T(self.w_servo), T(self.w_cmd), T(self.w_play)
        self.graph = None
        self.switch = torch.zeros(N, 6, dtype=torch.bool, device=self.device)
        self.air = z(N, 6)
        self.last_action = z(N, 18)
        self.t = z(N)
        self.x_prev = z(N)
        self.z_prev = z(N)
        self.best_x = z(N)
        self.params = z(N, 5)  # com, mass, friction, volts, rise
        self.obs_hist = None
        self.n_actor = None
        self.max_steps = int(cfg.episode_s / cfg.control_dt)
        self.head_points = torch.tensor(HEAD_POINTS, device=self.device)
        if cfg.smooth_stairs:
            shell = m.geom("body_shell").id
            centre, half = m.geom_pos[shell], m.geom_size[shell]
            self.chassis_points = torch.tensor(
                [(centre[0] + x * half[0], centre[1] + y * half[1], centre[2] - half[2])
                 for x in (0.25, 1.0) for y in (-1.0, 1.0)],
                dtype=torch.float32, device=self.device,
            )
        self.reset_all()

    # ---------------------------------------------------------- sampling
    def _u(self, n, lo, hi, *shape):
        return lo + (hi - lo) * torch.rand(n, *shape, generator=self.gen).to(self.device)

    def _reset_worlds(self, idx):
        if idx.numel() == 0:
            return
        c, n = self.cfg, idx.numel()
        lv = self.level[idx]
        rise = torch.tensor(RISES, device=self.device)[lv]
        self.rise[idx] = rise
        # stair geometry: lower the 22 cm flight to this world's riser
        gp = self.geom_pos0.unsqueeze(0).repeat(n, 1, 1)
        gp[:, :, 2] += (rise - MAX_RISE).unsqueeze(1) * self.rise_mult.unsqueeze(0)
        # flat level: the whole flight goes 3 m under the floor (a clean open
        # floor, no step tops lying in the floor plane)
        flat = (rise < 0.005).float().unsqueeze(1) * (self.rise_mult > 0).float().unsqueeze(0)
        gp[:, :, 2] -= 3.0 * flat
        self.geom_pos[idx] = gp
        sid = self.stair_ids
        self.geom_xpos[idx.unsqueeze(1), sid.unsqueeze(0)] = gp[:, sid]
        fr = self._u(n, *c.friction_range)
        f = self.fric0.unsqueeze(0).repeat(n, 1, 1)
        f[:, self.terrain_fric, 0] = fr.unsqueeze(1)
        self.geom_fric[idx] = f
        com = self._u(n, *c.com_range)
        ip = self.ipos0.unsqueeze(0).repeat(n, 1, 1)
        ip[:, self.base, 0] += com
        self.body_ipos[idx] = ip
        ms = self._u(n, *c.mass_range)
        mm = self.mass0.unsqueeze(0).repeat(n, 1)
        mm[:, self.base] *= ms
        self.body_mass[idx] = mm
        volts = self._u(n, *c.volts_range)
        strength = self._u(n, *c.strength_range, 18)
        fr_ = self.frange0.unsqueeze(0).repeat(n, 1, 1)
        tq = self.torque_8v2.unsqueeze(0) * (volts / 8.2).unsqueeze(1) * strength
        fr_[:, :18, 0], fr_[:, :18, 1] = -tq, tq
        self.frange[idx] = fr_
        lo = torch.deg2rad(torch.tensor([c.coxa_play_deg[0], c.other_play_deg[0], c.other_play_deg[0]] * 6,
                                        device=self.device))  # fmt: skip
        hi = torch.deg2rad(torch.tensor([c.coxa_play_deg[1], c.other_play_deg[1], c.other_play_deg[1]] * 6,
                                        device=self.device))  # fmt: skip
        self.play[idx] = lo + (hi - lo) * torch.rand(n, 18, generator=self.gen).to(self.device)
        self.params[idx] = torch.stack([com / 0.02, ms, fr, volts / 8.2, rise / 0.2], dim=1)
        # robot state
        q = self.qpos0.unsqueeze(0).repeat(n, 1)
        q[:, 0] += self._u(n, -0.04, 0.0)  # never closer to the first nosing (bowed front tibiae)
        q[:, 1] += self._u(n, -0.03, 0.03)
        yaw = self._u(n, -0.06, 0.06)
        q[:, 3], q[:, 4], q[:, 5], q[:, 6] = torch.cos(yaw / 2), 0.0, 0.0, torch.sin(yaw / 2)
        self.qpos[idx] = q
        self.qvel[idx] = 0.0
        self.qacc_ws[idx] = 0.0
        ct = self.ctrl0.unsqueeze(0).repeat(n, 1)
        self.ctrl[idx] = ct
        self.servo[idx] = self.q_nom
        self.fw_angle[idx] = torch.rad2deg(self.q_nom)
        self.fw_vel[idx] = 0.0
        self.switch[idx] = True
        self.air[idx] = 0.0
        self.last_action[idx] = 0.0
        self.t[idx] = 0.0
        self.x_prev[idx] = q[:, 0]
        self.z_prev[idx] = q[:, 2]
        self.best_x[idx] = q[:, 0]
        if self.obs_hist is not None:
            self.obs_hist[idx] = 0.0

    def reset_all(self):
        self._reset_worlds(torch.arange(self.N, device=self.device))
        mjw.forward(self.wm, self.wd)
        obs, priv = self._observe()
        self.obs_hist = obs.unsqueeze(1).repeat(1, self.cfg.history, 1)
        self.n_actor = self.obs_hist.shape[1] * self.obs_hist.shape[2]
        return self.obs_hist.flatten(1), torch.cat([self.obs_hist.flatten(1), priv], dim=1)

    # ------------------------------------------------------------ control
    def _limiter(self, target):
        c, dt = self.cfg, self.cfg.control_dt
        tgt = torch.rad2deg(target)
        diff = tgt - self.fw_angle
        absd = diff.abs()
        desired = torch.sign(diff) * torch.minimum(torch.full_like(absd, c.limiter_speed),
                                                   torch.sqrt(2.0 * c.limiter_accel * absd))  # fmt: skip
        dv = c.limiter_accel * dt
        self.fw_vel += torch.clamp(desired - self.fw_vel, -dv, dv)
        step = self.fw_vel * dt
        snap = (absd < 0.04) | (step.abs() >= absd)
        self.fw_angle = torch.where(snap, tgt, self.fw_angle + step)
        self.fw_vel = torch.where(snap, torch.zeros_like(self.fw_vel), self.fw_vel)
        return torch.deg2rad(self.fw_angle)

    def step(self, action):
        c = self.cfg
        action = action.clamp(-1.0, 1.0)
        target = (self._reference() + c.action_scale * action).clamp(self.low, self.high)
        cmd = self._limiter(target)
        x0 = self.qpos[:, 0].clone()
        self.cmd_t.copy_(cmd)
        self._substeps()
        self.t += c.control_dt
        obs, priv = self._observe()
        rew, done, info = self._reward_done(action, x0)
        self.last_action = action
        self.obs_hist = torch.roll(self.obs_hist, -1, dims=1)
        self.obs_hist[:, -1] = obs
        ids = torch.nonzero(done).flatten()
        if ids.numel():
            self._curriculum(ids, info)
            self._reset_worlds(ids)
            o2, priv2 = self._observe()
            self.obs_hist[ids] = o2[ids].unsqueeze(1).repeat(1, c.history, 1)
            priv[ids] = priv2[ids]
        actor = self.obs_hist.flatten(1)
        critic = torch.cat([actor, priv], dim=1)
        return actor, critic, rew, done, info

    def _reference(self):
        """Tripod reference joint targets at each world's gait time [N, 18]."""
        TR = self.TR
        k = torch.remainder(self.t / TR.PERIOD_S, 1.0) * TR.PHASES
        k0 = k.floor().long() % TR.PHASES
        k1 = (k0 + 1) % TR.PHASES
        a = (k - k.floor()).unsqueeze(1)
        q = (1 - a) * self.ref_base[k0] + a * self.ref_base[k1]
        b = (1 - a) * self.ref_bump[k0] + a * self.ref_bump[k1]
        lift = torch.deg2rad(torch.clamp(TR.LIFT_FLAT_DEG + TR.LIFT_PER_M_DEG * self.rise,
                                         max=TR.LIFT_MAX_DEG)).unsqueeze(1)  # fmt: skip
        q = q.view(-1, 6, 3).clone()
        q[:, :, 1] += lift * b
        q[:, :, 2] += lift * TR.TIBIA_SHARE * b
        return q.view(-1, 18)

    def _substeps_body(self):
        for _ in range(self.cfg.substeps):
            wp.launch(_servo_kernel, dim=(self.N, 18), inputs=[self.w_cmd, self.w_servo, self.w_play, self.w_rate,
                                                                 self.w_qadr, self.wd.qpos, self.wd.ctrl],
                      device=self.wp_device)  # fmt: skip
            mjw.step(self.wm, self.wd)

    def _substeps(self):
        if self.device.type != "cuda":
            self._substeps_body()
            return
        torch.cuda.synchronize()
        if self.graph is None:
            try:
                self._substeps_body()  # warm-up (kernel loading) before capture
                wp.synchronize()
                with wp.ScopedCapture(device=self.wp_device) as cap:
                    self._substeps_body()
                self.graph = cap.graph
            except Exception as exc:  # capture not possible: plain launches
                print(f"CUDA graph off: {exc}", flush=True)
                self.graph = False
        elif self.graph:
            wp.capture_launch(self.graph)
        else:
            self._substeps_body()
        wp.synchronize()

    # ------------------------------------------------------- observation
    def _gravity(self):
        qw, qx, qy, qz = self.qpos[:, 3], self.qpos[:, 4], self.qpos[:, 5], self.qpos[:, 6]
        # world -z expressed in the body frame
        gx = -2 * (qx * qz - qw * qy)
        gy = -2 * (qy * qz + qw * qx)
        gz = -(1 - 2 * (qx * qx + qy * qy))
        return torch.stack([gx, gy, gz], dim=1)

    def _observe(self):
        c = self.cfg
        grav = self._gravity()
        gyro = self.sens[:, self.gyro_adr : self.gyro_adr + 3]
        touch = self.sens[:, self.touch_adr]
        self.switch = torch.where(self.switch, touch > 1.0, touch > 1.8)
        cmd = self.servo - self.q_nom
        phase = 2 * math.pi * self.t / self.TR.PERIOD_S
        scan = self._height_scan()
        noise = c.obs_noise
        obs = torch.cat([
            grav + 0.02 * noise * torch.randn_like(grav),
            0.2 * (gyro + 0.05 * noise * torch.randn_like(gyro)),
            self.switch.float(),
            cmd,
            self.last_action,
            (self.rise / 0.2).unsqueeze(1),
            (self.sens[:, self.tof_adr : self.tof_adr + 1].clamp(-1.0, 2.0)),
            scan + 0.01 * noise * torch.randn_like(scan),
            torch.stack([torch.sin(phase), torch.cos(phase)], dim=1),
        ], dim=1)  # fmt: skip
        qv = self.qvel
        q = self.qpos[:, self.qadr] - self.q_nom
        feet_f = touch.clamp(max=60.0) / 20.0
        x_rel = (self.qpos[:, 0] - self.goal_x).unsqueeze(1)
        priv = torch.cat([qv[:, :3], 0.2 * qv[:, 3:6], self.qpos[:, 2:3], x_rel, q, 0.1 * qv[:, self.vadr],
                          feet_f, self.params], dim=1)  # fmt: skip
        return obs, priv

    def _height_scan(self):
        if not hasattr(self, "_scan"):
            self._scan = torch.tensor(SCAN, device=self.device, dtype=torch.float32)
        qw, qz = self.qpos[:, 3], self.qpos[:, 6]
        yaw = 2 * torch.atan2(qz, qw)
        c, s_ = torch.cos(yaw)[:, None], torch.sin(yaw)[:, None]
        px, py = self._scan[:, 0][None], self._scan[:, 1][None]
        wx = self.qpos[:, 0:1] + c * px - s_ * py
        level = (wx.unsqueeze(-1) >= self.edges).sum(-1).float()
        h = level * self.rise.unsqueeze(1)
        return ((self.qpos[:, 2:3] - h) - 0.16).clamp(-0.6, 0.6)

    # ------------------------------------------------------------ reward
    def _contacts(self):
        n = int(self.nacon[0].item())
        n = min(n, self.con_geom.shape[0])
        if n == 0:
            z = torch.zeros(self.N, dtype=torch.bool, device=self.device)
            self.belly = z
            return z, torch.zeros(self.N, device=self.device)
        g = self.con_geom[:n].long()
        w = self.con_world[:n].long()
        g1, g2 = g[:, 0].clamp(min=0), g[:, 1].clamp(min=0)
        chassis = (self.is_chassis[g1] & self.is_stair[g2]) | (self.is_chassis[g2] & self.is_stair[g1])
        belly = (self.is_chassis[g1] & ~self.is_stair[g2] & self.is_solid[g2]) | (
            self.is_chassis[g2] & ~self.is_stair[g1] & self.is_solid[g1])
        shin = (self.is_link[g1] & self.is_solid[g2]) | (self.is_link[g2] & self.is_solid[g1])
        hit = torch.zeros(self.N, dtype=torch.bool, device=self.device)
        hit[w[chassis]] = True
        self.belly = torch.zeros(self.N, dtype=torch.bool, device=self.device)
        self.belly[w[belly]] = True
        shins = torch.zeros(self.N, device=self.device)
        shins.index_add_(0, w[shin], torch.ones_like(w[shin], dtype=torch.float32))
        return hit, shins

    def _terrain_gap(self, points, lookahead):
        """Minimum vertical separation of body-frame points from the treads."""
        qw, qx, qy, qz = self.qpos[:, 3], self.qpos[:, 4], self.qpos[:, 5], self.qpos[:, 6]
        R = torch.stack([
            torch.stack([1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy)], -1),
            torch.stack([2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx)], -1),
            torch.stack([2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy)], -1),
        ], dim=1)  # fmt: skip
        world = self.qpos[:, None, :3] + torch.einsum("nij,pj->npi", R, points)
        level = (world[..., 0:1] + lookahead >= self.edges).sum(-1).float()
        top = level * self.rise.unsqueeze(1)
        return (world[..., 2] - top).min(dim=1).values

    def _reward_done(self, action, x0):
        c = self.cfg
        x, zb = self.qpos[:, 0], self.qpos[:, 2]
        vx = (x - x0) / c.control_dt
        grav = self._gravity()
        tilt = torch.acos((-grav[:, 2]).clamp(-1, 1))
        hit, shins = self._contacts()
        gap = self._terrain_gap(self.head_points, 0.03)
        touch = self.switch
        # feet air time: reward decisive, long steps at touchdown
        landed = touch & (self.air > 0)
        air_bonus = ((self.air - 0.25).clamp(max=0.6) * landed.float()).sum(1)
        self.air = torch.where(touch, torch.zeros_like(self.air), self.air + c.control_dt)
        torques = wp.to_torch(self.wd.actuator_force)[:, :18]
        r = (
            1.5 * (vx.clamp(-0.3, c.v_target) / c.v_target)
            + 3.0 * ((zb - self.z_prev) / c.control_dt).clamp(-0.2, 0.3)
            + 0.6 * air_bonus
            - 0.5 * tilt.pow(2)
            - 0.02 * (self.qvel[:, 3:6].pow(2).sum(1))
            - 0.002 * torques.pow(2).sum(1)
            - 0.005 * (action - self.last_action).pow(2).sum(1)
            - 1.0 * self.belly.float()
            - 0.1 * shins.clamp(max=5)
        )  # fmt: skip
        if c.smooth_stairs:
            command_change = (action - self.last_action).square().sum(1)
            body_rate = self.qvel[:, 3:5].square().sum(1)
            chassis_gap = self._terrain_gap(self.chassis_points, 0.025)
            clearance_risk = ((0.025 - chassis_gap) / 0.05).clamp(0.0, 1.0)
            r -= 0.007 * command_change + 0.008 * body_rate + 0.7 * clearance_risk.square()
        self.best_x = torch.maximum(self.best_x, x)
        self.z_prev = zb.clone()
        fall = (tilt > math.radians(50)) | (zb < 0.04) | ~torch.isfinite(self.qpos).all(1)
        fail = fall | hit | (gap < 0.01)
        goal_x = self.goal_x
        if c.flat_goal_m is not None:
            goal_x = torch.where(self.level == 0, self.qpos0[0] + c.flat_goal_m, self.goal_x)
        success = (x > goal_x) & (zb > 5 * self.rise) & ~fail
        timeout = (self.t >= c.episode_s) & ~success & ~fail
        r = r + 20.0 * success.float() - 10.0 * fail.float()
        done = success | fail | timeout
        progress = ((self.best_x - self.qpos0[0]) / (goal_x - self.qpos0[0])).clamp(0, 1)
        info = {"success": success, "fall": fall, "hit": hit | (gap < 0.01), "timeout": timeout,
                "chassis_hit": hit, "head_clearance": gap < 0.01,
                "progress": progress, "vx": vx, "rise": self.rise.clone(), "time": self.t.clone()}  # fmt: skip
        return r, done, info

    def _curriculum(self, ids, info):
        up = info["success"][ids]
        down = (info["progress"][ids] < 0.5) & ~up
        lv = self.level[ids] + up.long() - down.long()
        self.level[ids] = lv.clamp(0, self.cfg.max_level)
        # Keep successful worlds at the last level so the top riser is
        # actually attempted and its success rate remains measurable.
