"""Train the blind stair-climbing policy on the GPU (PPO, thousands of robots).

    .runtime\\gpu-env\\Scripts\\python.exe robot_learning\\tools\\gpu_train.py
    ... --nworld 2048 --iters 3000          # bigger / longer
    ... --resume runs/gpu/<run>/model.pt    # continue

Live view while it trains (old environment, separate window):
    python robot_learning\\tools\\flight16_watch.py --stage runs\\gpu\\<run>\\live
Output in runs/gpu/<run>/: model.pt (latest), best.pt, log.jsonl, live/.
"""

import argparse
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
    p.add_argument("--kl", type=float, default=0.01)
    p.add_argument("--limiter", type=float, default=180.0)
    p.add_argument("--device", default="cuda:0" if torch.cuda.is_available() else "cpu")
    p.add_argument("--resume", type=Path, default=None)
    p.add_argument("--run", default=time.strftime("%Y%m%d-%H%M"))
    p.add_argument("--watch", type=int, default=6, help="worlds written to the live view")
    a = p.parse_args()
    out = ROOT / "runs" / "gpu" / a.run
    (out / "live").mkdir(parents=True, exist_ok=True)
    print(f"device {a.device}, {a.nworld} robots, limiter {a.limiter} deg/s -> {out}", flush=True)

    cfg = EnvConfig(nworld=a.nworld, limiter_speed=a.limiter, limiter_accel=5 * a.limiter)
    env = GpuStairs(cfg, device=a.device)
    obs, cobs = env.reset_all()
    dev = env.device
    net = ActorCritic(obs.shape[1], cobs.shape[1]).to(dev)
    opt = torch.optim.Adam(net.parameters(), lr=a.lr)
    if a.resume:
        ck = torch.load(a.resume, map_location=dev)
        net.load_state_dict(ck["net"])
        env.level[:] = ck.get("level", cfg.start_level)
    live = out / "live"
    (live / "manifest.json").write_text(json.dumps({"course": "stairs22-up-5", "envs": a.watch,
                                                    "kind": "gpu-ppo", "started": time.strftime("%Y-%m-%d %H:%M:%S")}))  # fmt: skip
    tracks = (live / "tracks.jsonl").open("a", encoding="utf-8")
    logf = (out / "log.jsonl").open("a", encoding="utf-8")
    ep_id = torch.zeros(a.watch, dtype=torch.long)
    best = -1e9
    T, N = a.steps, a.nworld
    for it in range(a.iters):
        t0 = time.time()
        buf_o = torch.zeros(T, N, obs.shape[1], device=dev)
        buf_c = torch.zeros(T, N, cobs.shape[1], device=dev)
        buf_a = torch.zeros(T, N, 18, device=dev)
        buf_lp = torch.zeros(T, N, device=dev)
        buf_r = torch.zeros(T, N, device=dev)
        buf_d = torch.zeros(T, N, device=dev)
        buf_v = torch.zeros(T, N, device=dev)
        stats = {"success": 0, "fall": 0, "hit": 0, "timeout": 0, "episodes": 0, "time_ok": 0.0}
        with torch.no_grad():
            for t in range(T):
                net.actor_norm.update(obs)
                net.critic_norm.update(cobs)
                d = net.dist(obs)
                act = d.sample()
                buf_o[t], buf_c[t], buf_a[t] = obs, cobs, act
                buf_lp[t] = d.log_prob(act).sum(-1)
                buf_v[t] = net.value(cobs)
                obs, cobs, r, done, info = env.step(act)
                buf_r[t], buf_d[t] = r, done.float()
                n_done = int(done.sum())
                if n_done:
                    stats["episodes"] += n_done
                    for k in ("success", "fall", "hit", "timeout"):
                        stats[k] += int((info[k] & done).sum())
                    stats["time_ok"] += float(info["time"][info["success"]].sum())
                if t % 5 == 0 and a.watch:
                    w = {}
                    qp = env.qpos[: a.watch].detach().cpu().numpy()
                    for i in range(a.watch):
                        if bool(done[i]):
                            ep_id[i] += 1
                        w[str(i)] = {"pose": qp[i].tolist(), "success": bool(info["success"][i]),
                                     "fallen": bool(info["fall"][i] or info["hit"][i]), "episode_id": int(ep_id[i]),
                                     "progress_m": float(env.qpos[i, 0] - env.qpos0[0]), "touchdowns": 0,
                                     "rise_m": float(env.rise[i]), "gait": f"{100 * float(env.rise[i]):.0f} cm"}  # fmt: skip
                    tracks.write(json.dumps({"workers": w}) + "\n")
            last_v = net.value(cobs)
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
                    kl = (flp[ix] - lp).mean().item()
                    kl_mean = 0.9 * kl_mean + 0.1 * kl
        for g in opt.param_groups:  # adaptive learning rate on KL
            if kl_mean > 2 * a.kl:
                g["lr"] = max(1e-5, g["lr"] / 1.5)
            elif kl_mean < a.kl / 2:
                g["lr"] = min(1e-3, g["lr"] * 1.5)
        lv = env.level.float()
        row = {"iter": it, "reward": round(float(buf_r.mean()), 3), "episodes": stats["episodes"],
               "success": stats["success"], "fall": stats["fall"], "hit": stats["hit"], "timeout": stats["timeout"],
               "climb_s": round(stats["time_ok"] / max(stats["success"], 1), 1),
               "rise_cm_mean": round(100 * float(torch.tensor(RISES, device=dev)[env.level].mean()), 1),
               "rise_cm_max": round(100 * float(torch.tensor(RISES, device=dev)[env.level].max()), 1),
               "std": round(float(net.log_std.exp().mean()), 3), "lr": opt.param_groups[0]["lr"],
               "secs": round(time.time() - t0, 2), "steps_s": int(T * N / (time.time() - t0))}  # fmt: skip
        print(json.dumps(row), flush=True)
        logf.write(json.dumps(row) + "\n")
        logf.flush()
        tracks.flush()
        (live / "iterations.jsonl").open("a").write(json.dumps({"iteration": it, "transitions": (it + 1) * T * N,
                                                                "transitions_s": row["steps_s"]}) + "\n")  # fmt: skip
        ck = {"net": net.state_dict(), "level": env.level.cpu(), "cfg": cfg.__dict__, "iter": it,
              "n_actor": obs.shape[1], "n_critic": cobs.shape[1]}  # fmt: skip
        if it % 20 == 0 or it == a.iters - 1:
            torch.save(ck, out / "model.pt")
        score = row["success"] * float(lv.mean())
        if score > best and row["success"] > 0:
            best = score
            torch.save(ck, out / "best.pt")
    return 0


if __name__ == "__main__":
    sys.exit(main())
