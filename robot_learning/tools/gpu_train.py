"""Train the blind stair-climbing policy on the GPU (PPO, thousands of robots).

    .runtime\\gpu-env\\Scripts\\python.exe robot_learning\\tools\\gpu_train.py
    ... --nworld 2048 --iters 3000          # bigger / longer
    ... --resume runs/gpu/<run>/model.pt    # continue

Live view while it trains (old environment, separate window):
    python robot_learning\\tools\\flight16_watch.py --stage runs\\gpu\\<run>\\live
Output in runs/gpu/<run>/: model.pt (latest), best.pt, log.jsonl, live/.
"""

import argparse
from dataclasses import fields
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import torch  # noqa: E402
import torch.nn as nn  # noqa: E402

from apex_rl.gpu.stairs_env import RISES, EnvConfig, GpuStairs  # noqa: E402


class Normalizer(nn.Module):
    def __init__(self, n, eps=1e-4, clip=8.0):
        super().__init__()
        self.register_buffer("mean", torch.zeros(n))
        self.register_buffer("var", torch.ones(n))
        self.register_buffer("count", torch.tensor(eps))
        self.clip = clip

    @torch.no_grad()
    def update(self, x):
        b_mean, b_var, b_n = x.mean(0), x.var(0, unbiased=False), x.shape[0]
        delta = b_mean - self.mean
        tot = self.count + b_n
        self.mean += delta * b_n / tot
        self.var = (self.var * self.count + b_var * b_n + delta.pow(2) * self.count * b_n / tot) / tot
        self.count = tot

    def forward(self, x):
        return ((x - self.mean) / torch.sqrt(self.var + 1e-8)).clamp(-self.clip, self.clip)


def mlp(n_in, n_out, hidden=(256, 128, 64)):
    layers, d = [], n_in
    for h in hidden:
        layers += [nn.Linear(d, h), nn.ELU()]
        d = h
    layers.append(nn.Linear(d, n_out))
    return nn.Sequential(*layers)


class ActorCritic(nn.Module):
    def __init__(self, n_actor, n_critic, n_act=18):
        super().__init__()
        self.actor_norm, self.critic_norm = Normalizer(n_actor), Normalizer(n_critic)
        self.actor, self.critic = mlp(n_actor, n_act), mlp(n_critic, 1, (512, 256, 128))
        self.log_std = nn.Parameter(torch.full((n_act,), math.log(0.6)))

    def dist(self, obs):
        mu = self.actor(self.actor_norm(obs))
        return torch.distributions.Normal(mu, self.log_std.exp().expand_as(mu))

    def value(self, cobs):
        return self.critic(self.critic_norm(cobs)).squeeze(-1)


def levels_for_worlds(levels, nworld, max_level, device):
    levels = torch.as_tensor(levels, dtype=torch.long, device=device).flatten()
    if levels.numel() == 1:
        return levels.clamp(0, max_level).expand(nworld)
    if levels.numel() != nworld:
        indices = (torch.arange(nworld, device=device, dtype=torch.long) * 2 + 1)
        indices = indices * levels.numel() // (2 * nworld)
        levels = levels.sort().values[indices]
    return levels.clamp(0, max_level)


def save_checkpoint(checkpoint, path):
    pending = path.with_suffix(".tmp")
    torch.save(checkpoint, pending)
    pending.replace(path)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--nworld", type=int, default=1024)
    p.add_argument("--iters", type=int, default=2000)
    p.add_argument("--steps", type=int, default=24, help="control steps per world per iteration")
    p.add_argument("--epochs", type=int, default=5)
    p.add_argument("--minibatches", type=int, default=4)
    p.add_argument("--lr", type=float, default=3e-4)
    p.add_argument("--gamma", type=float, default=0.99)
    p.add_argument("--lam", type=float, default=0.95)
    p.add_argument("--clip", type=float, default=0.2)
    p.add_argument("--entropy", type=float, default=0.005)
    p.add_argument("--std-cap", type=float,
                   help="optional maximum noise standard deviation in normalized action units")
    p.add_argument("--kl", type=float, default=0.01)
    p.add_argument("--limiter", type=float, default=180.0)
    p.add_argument("--device", default="cuda:0" if torch.cuda.is_available() else "cpu")
    p.add_argument("--resume", type=Path, default=None)
    p.add_argument("--run", default=time.strftime("%Y%m%d-%H%M"))
    p.add_argument("--watch", type=int, default=64, help="worlds written to the live view")
    p.add_argument("--max-level", type=int, choices=range(len(RISES)))
    p.add_argument("--gpu-yield-ms", type=float, default=0.0,
                   help="idle time after each rollout step and PPO minibatch on a shared desktop")
    p.add_argument("--keep-awake", action="store_true",
                   help="prevent Windows system sleep while this training process runs")
    p.add_argument("--smooth-stairs", action="store_true",
                   help="add chassis clearance and motion smoothness shaping")
    a = p.parse_args()
    out = ROOT / "runs" / "gpu" / a.run
    launcher_logs = {"train.stdout.log", "train.stderr.log", "viewer.stdout.log", "viewer.stderr.log"}
    if out.exists() and any(item.name not in launcher_logs for item in out.iterdir()):
        p.error(f"run already exists: {out}; choose a fresh --run name")
    if not 0 <= a.watch <= a.nworld or a.nworld <= 0:
        p.error("--watch must be between 0 and --nworld")
    if not math.isfinite(a.gpu_yield_ms) or a.gpu_yield_ms < 0:
        p.error("--gpu-yield-ms must be finite and nonnegative")
    if a.std_cap is not None and (not math.isfinite(a.std_cap) or a.std_cap <= 0):
        p.error("--std-cap must be finite and positive")
    if a.keep_awake and sys.platform == "win32":
        import ctypes

        execution_state = ctypes.windll.kernel32.SetThreadExecutionState
        execution_state.argtypes = [ctypes.c_uint32]
        execution_state.restype = ctypes.c_uint32
        if not execution_state(0x80000001):  # ES_CONTINUOUS | ES_SYSTEM_REQUIRED
            print("Warning: Windows did not accept the keep-awake request", flush=True)
    (out / "live").mkdir(parents=True, exist_ok=True)
    print(f"device {a.device}, {a.nworld} robots, limiter {a.limiter} deg/s -> {out}", flush=True)

    checkpoint = torch.load(a.resume, map_location="cpu", weights_only=True) if a.resume else None
    settings = {}
    if checkpoint is not None:
        saved = checkpoint.get("cfg", {})
        settings = {field.name: saved[field.name] for field in fields(EnvConfig) if field.name in saved}
        settings.setdefault("flat_goal_m", None)
    else:
        settings.update(limiter_speed=a.limiter, limiter_accel=5 * a.limiter)
    settings["nworld"] = a.nworld
    if a.max_level is not None:
        settings["max_level"] = a.max_level
    if a.smooth_stairs:
        settings["smooth_stairs"] = True
    cfg = EnvConfig(**settings)
    env = GpuStairs(cfg, device=a.device)
    first_iteration = 0
    if checkpoint is not None:
        env.level.copy_(levels_for_worlds(checkpoint.get("level", cfg.start_level), a.nworld,
                                           cfg.max_level, env.device))
        first_iteration = checkpoint.get("iter", -1) + 1
        print(f"Resuming from iteration {first_iteration - 1}, {a.nworld} worlds", flush=True)
    obs, cobs = env.reset_all()
    dev = env.device
    net = ActorCritic(obs.shape[1], cobs.shape[1]).to(dev)
    opt = torch.optim.Adam(net.parameters(), lr=a.lr)
    if checkpoint is not None:
        net.load_state_dict(checkpoint["net"])
        if "optimizer" in checkpoint:
            opt.load_state_dict(checkpoint["optimizer"])
    if a.std_cap is not None:
        with torch.no_grad():
            net.log_std.clamp_(max=math.log(a.std_cap))
    idle_seconds = a.gpu_yield_ms / 1000.0 if dev.type == "cuda" else 0.0
    live = out / "live"
    (live / "manifest.json").write_text(json.dumps({"course": "open22-up-5", "envs": a.watch,
                                                    "kind": "gpu-ppo", "started": time.strftime("%Y-%m-%d %H:%M:%S")}))  # fmt: skip
    tracks = (live / "tracks.jsonl").open("a", encoding="utf-8")
    logf = (out / "log.jsonl").open("a", encoding="utf-8")
    ep_id = torch.zeros(a.watch, dtype=torch.long, device=dev)
    outcome_names = ("episodes", "success", "fall", "hit", "timeout", "flat_success", "stair_success")
    height_outcomes = ("episodes", "success", "chassis_hit", "head_clearance", "fall", "timeout")
    rises = torch.tensor(RISES, device=dev)
    best = -1e9
    T, N = a.steps, a.nworld
    for it in range(first_iteration, first_iteration + a.iters):
        t0 = time.time()
        buf_o = torch.zeros(T, N, obs.shape[1], device=dev)
        buf_c = torch.zeros(T, N, cobs.shape[1], device=dev)
        buf_a = torch.zeros(T, N, 18, device=dev)
        buf_lp = torch.zeros(T, N, device=dev)
        buf_r = torch.zeros(T, N, device=dev)
        buf_d = torch.zeros(T, N, device=dev)
        buf_v = torch.zeros(T, N, device=dev)
        outcomes = torch.zeros(len(outcome_names), dtype=torch.long, device=dev)
        height_counts = torch.zeros(len(height_outcomes), len(RISES), dtype=torch.long, device=dev)
        climb_time = torch.zeros((), device=dev)
        rollout_started = time.perf_counter()
        with torch.no_grad():
            for t in range(T):
                d = net.dist(obs)
                act = d.sample()
                buf_o[t], buf_c[t], buf_a[t] = obs, cobs, act
                buf_lp[t] = d.log_prob(act).sum(-1)
                buf_v[t] = net.value(cobs)
                obs, cobs, r, done, info = env.step(act)
                buf_r[t], buf_d[t] = r, done.float()
                success = info["success"]
                flat = info["rise"] < 0.005
                outcomes += torch.stack([
                    done.sum(), success.sum(), (info["fall"] & done).sum(), (info["hit"] & done).sum(),
                    info["timeout"].sum(), (success & flat).sum(), (success & ~flat).sum(),
                ])
                climb_time += (info["time"] * info["success"]).sum()
                ended_height = (info["rise"] * 100).round().long()
                histogram_values = torch.stack([
                    done, success, info["chassis_hit"] & done, info["head_clearance"] & done,
                    info["fall"] & done, info["timeout"],
                ]).long()
                height_counts.scatter_add_(1, ended_height.expand_as(histogram_values), histogram_values)
                ep_id += done[: a.watch]
                if t % 5 == 0 and a.watch:
                    w = {}
                    qp = env.qpos[: a.watch].detach().cpu().numpy()
                    state = torch.stack((
                        info["success"][: a.watch], info["fall"][: a.watch] | info["hit"][: a.watch],
                        ep_id, env.rise[: a.watch], env.qpos[: a.watch, 0] - env.qpos0[0],
                    ), dim=1).cpu().tolist()
                    for i in range(a.watch):
                        success, failed, episode, rise, distance = state[i]
                        w[str(i)] = {"pose": qp[i].tolist(), "success": bool(success),
                                     "fallen": bool(failed), "episode_id": int(episode),
                                     "progress_m": distance, "touchdowns": 0,
                                     "rise_m": rise, "gait": f"{100 * rise:.0f} cm"}
                    tracks.write(json.dumps({"workers": w}) + "\n")
                if idle_seconds:
                    torch.cuda.synchronize(dev)
                    time.sleep(idle_seconds)
            last_v = net.value(cobs)
        if dev.type == "cuda":
            torch.cuda.synchronize(dev)
        rollout_s = time.perf_counter() - rollout_started
        # GAE
        adv = torch.zeros_like(buf_r)
        gae = torch.zeros(N, device=dev)
        for t in reversed(range(T)):
            nv = last_v if t == T - 1 else buf_v[t + 1]
            nonterm = 1.0 - buf_d[t]
            delta = buf_r[t] + a.gamma * nv * nonterm - buf_v[t]
            gae = delta + a.gamma * a.lam * nonterm * gae
            adv[t] = gae
        ret = adv + buf_v
        fo, fc, fa = buf_o.flatten(0, 1), buf_c.flatten(0, 1), buf_a.flatten(0, 1)
        flp, fadv, fret = buf_lp.flatten(), adv.flatten(), ret.flatten()
        fadv = (fadv - fadv.mean()) / (fadv.std() + 1e-8)
        M = fo.shape[0]
        mb = M // a.minibatches
        kl_mean = 0.0
        for _ in range(a.epochs):
            perm = torch.randperm(M, device=dev)
            for k in range(a.minibatches):
                ix = perm[k * mb : (k + 1) * mb]
                d = net.dist(fo[ix])
                lp = d.log_prob(fa[ix]).sum(-1)
                ratio = torch.exp(lp - flp[ix])
                s1, s2 = ratio * fadv[ix], ratio.clamp(1 - a.clip, 1 + a.clip) * fadv[ix]
                v = net.value(fc[ix])
                loss = -torch.min(s1, s2).mean() + 0.5 * (v - fret[ix]).pow(2).mean() - a.entropy * d.entropy().sum(-1).mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(net.parameters(), 1.0)
                opt.step()
                with torch.no_grad():
                    if a.std_cap is not None:
                        net.log_std.clamp_(max=math.log(a.std_cap))
                    kl = (flp[ix] - lp).mean().item()
                    kl_mean = 0.9 * kl_mean + 0.1 * kl
                if idle_seconds:
                    time.sleep(idle_seconds)
        # Keep observation statistics identical in the rollout and update so
        # PPO's old and new log probabilities use the same observations.
        net.actor_norm.update(fo)
        net.critic_norm.update(fc)
        for g in opt.param_groups:  # adaptive learning rate on KL
            if kl_mean > 2 * a.kl:
                g["lr"] = max(1e-5, g["lr"] / 1.5)
            elif kl_mean < a.kl / 2:
                g["lr"] = min(1e-3, g["lr"] * 1.5)
        lv = env.level.float()
        stats = dict(zip(outcome_names, outcomes.cpu().tolist()))
        per_height = {
            cm: dict(zip(height_outcomes, counts))
            for cm, counts in enumerate(height_counts.T.cpu().tolist()) if counts[0]
        }
        elapsed = time.time() - t0
        row = {"iter": it, "reward": round(float(buf_r.mean()), 3), "episodes": stats["episodes"],
               "success": stats["success"], "fall": stats["fall"], "hit": stats["hit"], "timeout": stats["timeout"],
               "flat_success": stats["flat_success"], "stair_success": stats["stair_success"],
               "by_rise_cm": per_height,
               "climb_s": round(float(climb_time) / max(stats["success"], 1), 1),
               "rise_cm_mean": round(100 * float(rises[env.level].mean()), 1),
               "rise_cm_max": round(100 * float(rises[env.level].max()), 1),
               "std": round(float(net.log_std.detach().exp().mean()), 3), "lr": opt.param_groups[0]["lr"],
               "secs": round(elapsed, 2), "rollout_s": round(rollout_s, 2),
               "ppo_s": round(max(0, elapsed - rollout_s), 2), "steps_s": int(T * N / elapsed)}
        print(json.dumps(row), flush=True)
        logf.write(json.dumps(row) + "\n")
        logf.flush()
        tracks.flush()
        (live / "iterations.jsonl").open("a").write(json.dumps({"iteration": it, "transitions": (it + 1) * T * N,
                                                                "transitions_s": row["steps_s"]}) + "\n")  # fmt: skip
        ck = {"net": net.state_dict(), "optimizer": opt.state_dict(),
              "level": env.level.cpu(), "cfg": cfg.__dict__, "iter": it,
              "n_actor": obs.shape[1], "n_critic": cobs.shape[1]}  # fmt: skip
        if it % 10 == 0 or it == first_iteration + a.iters - 1:
            save_checkpoint(ck, out / "model.pt")
        score = row["success"] * float(lv.mean())
        if score > best and row["success"] > 0:
            best = score
            save_checkpoint(ck, out / "best.pt")
    return 0


if __name__ == "__main__":
    sys.exit(main())
