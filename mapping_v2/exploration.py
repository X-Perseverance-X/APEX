"""Frontier selection for supervised autonomous home exploration.

Pure functions over an :class:`OccupancyGrid`; no actuator or network access.

* A *frontier* cell is a known-free cell 4-adjacent to a cell the LiDAR has
  never observed.  Observed-but-uncertain cells are not information targets.
* Travel is restricted to known-free cells: unknown/uncertain cells are hard
  obstacles, dilated by ``unknown_clearance_m`` so the robot body does not
  brush unseen space.  Real obstacles are inflated by the robot footprint.
* The goal for a frontier cluster is a reachable free cell within
  ``approach_max_m`` of the cluster, chosen to minimise path length while
  rewarding larger clusters.  Previously attempted goals are skipped.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

import numpy as np

from .occupancy import OccupancyGrid


@dataclass(frozen=True)
class ExplorationConfig:
    footprint_radius_m: float = 0.38
    unknown_clearance_m: float = 0.15
    min_frontier_cells: int = 6
    approach_max_m: float = 0.60
    min_path_m: float = 0.30
    max_path_m: float = 3.10
    visited_radius_m: float = 0.35
    border_margin_m: float = 0.50
    cluster_bonus_m_per_cell: float = 0.02
    cluster_bonus_cap_m: float = 1.5
    approach_weight: float = 0.5
    max_candidates: int = 8


@dataclass(frozen=True)
class FrontierCandidate:
    goal_world: tuple[float, float]
    path_cost_m: float
    cluster_cells: int
    frontier_distance_m: float
    score: float


@dataclass
class FrontierSelection:
    status: str  # GOAL | COMPLETE | NO_REACHABLE
    message: str
    frontier_cells: int = 0
    clusters: int = 0
    candidates: list[FrontierCandidate] = field(default_factory=list)


_OFFSETS4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
_OFFSETS8 = _OFFSETS4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


def disk_offsets(radius_cells: int) -> list[tuple[int, int]]:
    r = int(radius_cells)
    return [(dx, dy) for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dx * dx + dy * dy <= r * r]


def dilate(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Binary disk dilation with numpy slices (no wrap-around)."""
    mask = np.asarray(mask, dtype=np.bool_)
    if radius_cells <= 0 or not mask.any():
        return mask.copy()
    h, w = mask.shape
    out = mask.copy()
    for dx, dy in disk_offsets(radius_cells):
        if dx == 0 and dy == 0:
            continue
        # out[y+dy, x+dx] |= mask[y, x]
        ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
        xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
        out[yd, xd] |= mask[ys, xs]
    return out


def _shift(values: np.ndarray, dx: int, dy: int, fill) -> np.ndarray:
    """result[y, x] = values[y - dy, x - dx] (out-of-range filled)."""
    h, w = values.shape
    out = np.full_like(values, fill)
    ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
    xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
    out[yd, xd] = values[ys, xs]
    return out


def clear_disk(values: np.ndarray, centre: tuple[int, int], radius_cells: int, fill, preserve=None) -> np.ndarray:
    out = values.copy()
    h, w = out.shape
    cx, cy = centre
    for dx, dy in disk_offsets(radius_cells):
        gx, gy = cx + dx, cy + dy
        if 0 <= gx < w and 0 <= gy < h and (gx, gy) != preserve:
            out[gy, gx] = fill
    return out


def blocked_mask(
    states: np.ndarray,
    start: tuple[int, int],
    footprint_cells: int,
    allow_unknown: bool = True,
    unknown_clearance_cells: int = 0,
    preserve: tuple[int, int] | None = None,
) -> np.ndarray:
    """Cells the robot centre may not occupy.

    The current footprint is cleared first (self-returns and the robot's own
    blind spot must not trap the start), exactly like the route planner.
    """
    planning = clear_disk(states, start, footprint_cells, 0, preserve=preserve)
    blocked = dilate(planning >= 100, footprint_cells)
    if not allow_unknown:
        blocked |= dilate(planning < 0, unknown_clearance_cells)
    return blocked


def frontier_mask(grid: OccupancyGrid, states: np.ndarray | None = None, border_margin_m: float = 0.5) -> np.ndarray:
    states = grid.states() if states is None else states
    free = states == 0
    unseen = ~grid.observed
    near_unseen = np.zeros_like(free)
    for dx, dy in _OFFSETS4:
        near_unseen |= _shift(unseen, dx, dy, False)
    frontier = free & near_unseen
    margin = math.ceil(border_margin_m / grid.config.resolution_m)
    if margin > 0:
        frontier[:margin, :] = False
        frontier[-margin:, :] = False
        frontier[:, :margin] = False
        frontier[:, -margin:] = False
    return frontier


def label_clusters(mask: np.ndarray, min_cells: int) -> tuple[np.ndarray, dict[int, int]]:
    """8-connected labelling; clusters smaller than ``min_cells`` are dropped."""
    labels = np.zeros(mask.shape, dtype=np.int32)
    sizes: dict[int, int] = {}
    h, w = mask.shape
    next_label = 0
    for y0, x0 in zip(*np.nonzero(mask)):
        if labels[y0, x0]:
            continue
        next_label += 1
        stack = [(int(x0), int(y0))]
        labels[y0, x0] = next_label
        members = []
        while stack:
            x, y = stack.pop()
            members.append((x, y))
            for dx, dy in _OFFSETS8:
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h and mask[ny, nx] and not labels[ny, nx]:
                    labels[ny, nx] = next_label
                    stack.append((nx, ny))
        if len(members) < min_cells:
            xs, ys = zip(*members)
            labels[np.asarray(ys), np.asarray(xs)] = -1
        else:
            sizes[next_label] = len(members)
    labels[labels < 0] = 0
    return labels, sizes


def _approach_labels(labels: np.ndarray, steps: int) -> tuple[np.ndarray, np.ndarray]:
    """Propagate cluster labels outward ``steps`` cells (8-neighbourhood).

    Returns (label, step distance); step 0 means the cell is a frontier cell.
    Distance is Chebyshev in cells which is conservative (≤ Euclidean·√2).
    """
    near = labels.copy()
    dist = np.where(labels > 0, 0, -1).astype(np.int16)
    for step in range(1, steps + 1):
        grown = near.copy()
        for dx, dy in _OFFSETS8:
            shifted = _shift(near, dx, dy, 0)
            take = (grown == 0) & (shifted > 0)
            grown[take] = shifted[take]
        dist[(grown > 0) & (dist < 0)] = step
        near = grown
    return near, dist


def path_costs(blocked: np.ndarray, start: tuple[int, int], max_cost_cells: float) -> np.ndarray:
    """Bounded 8-connected Dijkstra (no corner cutting), cost in cells."""
    h, w = blocked.shape
    cost = np.full(blocked.shape, np.inf, dtype=np.float64)
    sx, sy = start
    if not (0 <= sx < w and 0 <= sy < h) or blocked[sy, sx]:
        return cost
    cost[sy, sx] = 0.0
    heap = [(0.0, sx, sy)]
    diag = math.sqrt(2.0)
    while heap:
        c, x, y = heapq.heappop(heap)
        if c > cost[y, x]:
            continue
        for dx, dy in _OFFSETS8:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h) or blocked[ny, nx]:
                continue
            if dx and dy and (blocked[y, nx] or blocked[ny, x]):
                continue
            nc = c + (diag if dx and dy else 1.0)
            if nc > max_cost_cells or nc >= cost[ny, nx]:
                continue
            cost[ny, nx] = nc
            heapq.heappush(heap, (nc, nx, ny))
    return cost


def select_frontier_goals(
    grid: OccupancyGrid,
    start_world: tuple[float, float],
    config: ExplorationConfig | None = None,
    attempted_world: list[tuple[float, float]] | None = None,
) -> FrontierSelection:
    config = config or ExplorationConfig()
    res = grid.config.resolution_m
    states = grid.states()
    start = grid.world_to_grid(*start_world)
    if not grid.in_bounds(*start):
        return FrontierSelection("NO_REACHABLE", "Robot pozu haritanın dışında")

    frontier = frontier_mask(grid, states, config.border_margin_m)
    labels, sizes = label_clusters(frontier, config.min_frontier_cells)
    frontier_cells = int(sum(sizes.values()))
    if not sizes:
        return FrontierSelection("COMPLETE", "Bilinen serbest alanın sınırında keşfedilecek bilinmeyen kalmadı")

    footprint = max(1, math.ceil(config.footprint_radius_m / res))
    clearance = max(0, math.ceil(config.unknown_clearance_m / res))
    blocked = blocked_mask(states, start, footprint, allow_unknown=False, unknown_clearance_cells=clearance)
    costs = path_costs(blocked, start, config.max_path_m / res)
    near, near_dist = _approach_labels(labels, math.floor(config.approach_max_m / res))

    attempted = list(attempted_world or [])
    visited_r2 = config.visited_radius_m ** 2
    best: dict[int, FrontierCandidate] = {}
    ys, xs = np.nonzero(np.isfinite(costs) & (near > 0))
    for y, x in zip(ys.tolist(), xs.tolist()):
        path_m = float(costs[y, x]) * res
        if path_m < config.min_path_m:
            continue
        goal = grid.grid_to_world(x, y)
        if any((goal[0] - ax) ** 2 + (goal[1] - ay) ** 2 <= visited_r2 for ax, ay in attempted):
            continue
        label = int(near[y, x])
        size = sizes[label]
        approach_m = float(near_dist[y, x]) * res
        bonus = min(config.cluster_bonus_cap_m, config.cluster_bonus_m_per_cell * size)
        score = path_m + config.approach_weight * approach_m - bonus
        current = best.get(label)
        if current is None or score < current.score:
            best[label] = FrontierCandidate(
                (round(goal[0], 3), round(goal[1], 3)), round(path_m, 3), size, round(approach_m, 3), round(score, 3),
            )
    candidates = sorted(best.values(), key=lambda c: c.score)[: config.max_candidates]
    if not candidates:
        return FrontierSelection(
            "NO_REACHABLE",
            f"Ulaşılabilir sınır kalmadı: {len(sizes)} sınır kümesi bilinen serbest alandan "
            "güvenli erişim dışında (mobilya içi/altı, dar geçit veya harita kenarı)",
            frontier_cells, len(sizes),
        )
    return FrontierSelection("GOAL", "Keşif hedefi seçildi", frontier_cells, len(sizes), candidates)
