#!/usr/bin/env python3
"""Offline check of frontier exploration on recorded LiDAR data (no motion).

    python3 tools/explore_replay.py scans.jsonl.gz [--limit 300] [--png out.png]
    python3 tools/explore_replay.py saved_map.npz  [--png out.png]

``.jsonl.gz``: one scan per line, ``points`` = [[angle_rad, range_m, quality], ...]
(the slam_lab recorder format). Scans are fed through MappingEngine.ingest_lidar
exactly like the live mapping worker, then exploration selects a goal.
``.npz``: a saved MapArchive (log_odds/observed/hit_count/pose).

Prints the frontier clusters, candidate goals and the selected known-free
route, and verifies that the route never crosses an unknown or occupied cell.
Exit code 0 = selection behaved safely, 1 = a route crossed unknown/occupied.
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mapping_v2.contracts import LidarScan, Pose2D
from mapping_v2.engine import MappingEngine
from mapping_v2.exploration import frontier_mask, label_clusters


def load_scans(engine: MappingEngine, path: Path, limit: int) -> None:
    base = time.monotonic_ns()
    accepted = 0
    with gzip.open(path, "rt", encoding="utf-8") as handle:
        for index, line in enumerate(handle):
            if index >= limit:
                break
            record = json.loads(line)
            points = [(math.degrees(float(p[0])), float(p[1]) * 1000.0) for p in record["points"]]
            engine.ingest_lidar(LidarScan(base + index * 100_000_000, int(record.get("sequence", index)) + 1, points))
            accepted += int(engine.last_match.accepted)
    print(f"taramalar: {min(index + 1, limit)} okundu, {engine.grid.scan_count} haritaya işlendi, "
          f"{accepted} scan-match kabul, poz güvenilir={engine.pose.trusted}")


def load_npz(engine: MappingEngine, path: Path) -> None:
    data = np.load(path, allow_pickle=False)
    engine.grid.log_odds[:, :] = data["log_odds"]
    engine.grid.observed[:, :] = data["observed"]
    engine.grid.hit_count[:, :] = data["hit_count"]
    pose = data["pose"]
    engine.pose = Pose2D(float(pose[0]), float(pose[1]), float(pose[2]), True, "archive")
    print(f"arşiv: poz=({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f}°)")


def route_cells_ok(engine: MappingEngine, states: np.ndarray, path, start) -> bool:
    ok = True
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        n = max(1, math.ceil(math.hypot(x1 - x0, y1 - y0) / 0.025))
        for i in range(n + 1):
            x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
            if math.dist((x, y), start) <= engine.exploration_config.footprint_radius_m:
                continue
            gx, gy = engine.grid.world_to_grid(x, y)
            if states[gy, gx] != 0:
                print(f"  HATA: rota ({x:.2f}, {y:.2f}) hücresi durum={int(states[gy, gx])}")
                ok = False
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("source", type=Path)
    parser.add_argument("--limit", type=int, default=300)
    parser.add_argument("--max-path", type=float, default=3.1)
    parser.add_argument("--png", type=Path)
    args = parser.parse_args()

    engine = MappingEngine()
    engine.start_mapping_session("replay")
    if args.source.suffix == ".npz":
        load_npz(engine, args.source)
    else:
        load_scans(engine, args.source, args.limit)
    states = engine.grid.states()
    print(f"hücre: serbest={int((states == 0).sum())} dolu={int((states == 100).sum())} "
          f"gözlenmemiş={int((~engine.grid.observed).sum())}")
    labels, sizes = label_clusters(frontier_mask(engine.grid, states), engine.exploration_config.min_frontier_cells)
    for label, size in sorted(sizes.items(), key=lambda kv: -kv[1])[:10]:
        ys, xs = np.nonzero(labels == label)
        cx, cy = engine.grid.grid_to_world(int(xs.mean()), int(ys.mean()))
        print(f"  sınır kümesi: {size:4d} hücre, merkez ({cx:+.2f}, {cy:+.2f}) m")

    engine.start_exploration(args.max_path)
    start = (engine.pose.x_m, engine.pose.y_m)
    result = engine.explore_next_goal()
    status = engine.snapshot(include_grid=False)["exploration"]
    for cand in status["candidates"]:
        print(f"  aday: ({cand['x_m']:+.2f}, {cand['y_m']:+.2f}) yol {cand['path_m']:.2f} m, küme {cand['cluster_cells']}")
    print(f"SONUÇ: {result['status']} · {result['message']}")
    safe = True
    if result["status"] == "GOAL":
        plan = engine.plan
        print(f"  hedef {result['goal']} · rota {plan.length_m:.2f} m · {len(plan.path_world)} nokta · "
              f"bilinmeyen oranı {plan.unknown_ratio}")
        safe = route_cells_ok(engine, states, plan.path_world, start)
        print("  rota yalnız bilinen serbest hücrelerden geçiyor" if safe else "  ROTA GÜVENSİZ")

    if args.png:
        from PIL import Image  # optional dependency, only for the picture

        img = np.zeros(states.shape + (3,), np.uint8)
        img[states == 0] = (40, 90, 100)
        img[states == 100] = (255, 255, 255)
        img[(states < 0) & engine.grid.observed] = (90, 60, 0)
        img[labels > 0] = (0, 255, 0)
        if engine.plan and engine.plan.ok:
            for x, y in engine.plan.path_world:
                gx, gy = engine.grid.world_to_grid(x, y)
                img[max(0, gy - 1):gy + 2, max(0, gx - 1):gx + 2] = (255, 160, 0)
        gx, gy = engine.grid.world_to_grid(*start)
        img[max(0, gy - 2):gy + 3, max(0, gx - 2):gx + 3] = (230, 0, 0)
        Image.fromarray(img[::-1]).resize((states.shape[1] * 3, states.shape[0] * 3), 0).save(args.png)
        print(f"görsel: {args.png}")
    return 0 if safe else 1


if __name__ == "__main__":
    sys.exit(main())
