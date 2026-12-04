"""Record one fixed-height episode from a saved GPU PPO policy."""

import argparse
from dataclasses import fields
import json
from pathlib import Path

import numpy as np
import torch

from gpu_train import ActorCritic, EnvConfig, GpuStairs, RISES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--rise", type=int, default=14, choices=range(1, len(RISES)))
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--worlds", type=int, default=16)
    parser.add_argument("--seed", type=int, default=243)
    args = parser.parse_args()
    torch.manual_seed(args.seed)
    checkpoint = torch.load(args.checkpoint, map_location="cpu", weights_only=True)
    saved = checkpoint.get("cfg", {})
    config = {field.name: saved[field.name] for field in fields(EnvConfig) if field.name in saved}
    config.update(nworld=args.worlds, start_level=args.rise, max_level=args.rise,
                  seed=args.seed, obs_noise=0.0)
    env = GpuStairs(EnvConfig(**config), args.device)
    obs, critic = env.reset_all()
    net = ActorCritic(obs.shape[1], critic.shape[1]).to(env.device)
    net.load_state_dict(checkpoint["net"])
    net.eval()

    frames = [env.qpos.cpu().numpy().copy()]
    active = np.ones(args.worlds, dtype=bool)
    endpoints = np.full(args.worlds, 1)
    score = np.zeros(args.worlds)
    modes = torch.linspace(0.0, 0.35, args.worlds, device=env.device)[:, None]
    winner = None
    with torch.inference_mode():
        for _ in range(env.max_steps):
            dist = net.dist(obs)
            action = dist.mean + modes * torch.randn_like(dist.mean)
            obs, _, _, done, info = env.step(action)
            stopped = np.flatnonzero(done.cpu().numpy() & active)
            if len(stopped):
                passed = info["success"].cpu().numpy()
                progress = info["progress"].cpu().numpy()
                for i in stopped:
                    endpoints[i] = len(frames)  # the environment already reset done worlds
                    score[i] = progress[i]
                    active[i] = False
                    if passed[i]:
                        winner = i
                        break
            if winner is not None or not active.any():
                break
            frames.append(env.qpos.cpu().numpy().copy())
    success = winner is not None
    if winner is None:
        winner = int(np.argmax(score))
    pose = np.stack(frames)[: endpoints[winner], winner]
    metadata = dict(rise_cm=args.rise, success=success, world=int(winner),
                    checkpoint_iteration=checkpoint["iter"], dt=env.cfg.control_dt,
                    noise_std=float(modes[winner].item()))
    np.savez_compressed(args.output, pose=pose, metadata=json.dumps(metadata))
    print(json.dumps({**metadata, "recorded_seconds": len(pose) * env.cfg.control_dt}), flush=True)


if __name__ == "__main__":
    main()
