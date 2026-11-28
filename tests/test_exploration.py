"""Frontier exploration: selection, known-free routing, closed loop, API guards.

The closed-loop test drives a virtual robot through a synthetic three-room
apartment with a ray-cast LiDAR, re-planning only through known-free cells.
Optional recorded-data replay: set APEX_RECORDED_SCANS to a scans .jsonl.gz.
"""

from __future__ import annotations

import asyncio
import gzip
import json
import math
import os
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, patch

import numpy as np

# APEX_ROOT lets the robot test its installed copy from a separate stage dir.
ROOT = Path(os.environ.get("APEX_ROOT") or Path(__file__).resolve().parents[1])
sys.path.insert(0, str(ROOT))

from mapping_v2.contracts import LidarScan, Pose2D
from mapping_v2.engine import MappingEngine
from mapping_v2.exploration import (
    ExplorationConfig,
    dilate,
    frontier_mask,
    label_clusters,
    select_frontier_goals,
)
from mapping_v2.occupancy import OccupancyGrid
from mapping_v2.planner import inflate_obstacles, plan_route

# ─── virtual apartment ──────────────────────────────────────────────────────
# Outer 7 × 5 m; wall x=0 with a 1.0 m door; right half split at y=0.5 with
# a 1.0 m door; a sofa block in the left room.
WALLS = [
    ((-3.5, -2.5), (3.5, -2.5)), ((3.5, -2.5), (3.5, 2.5)),
    ((3.5, 2.5), (-3.5, 2.5)), ((-3.5, 2.5), (-3.5, -2.5)),
    ((0.0, -2.5), (0.0, -0.6)), ((0.0, 0.4), (0.0, 2.5)),
    ((0.0, 0.5), (1.5, 0.5)), ((2.5, 0.5), (3.5, 0.5)),
    ((-1.8, 0.8), (-1.2, 0.8)), ((-1.2, 0.8), (-1.2, 1.6)),
    ((-1.2, 1.6), (-1.8, 1.6)), ((-1.8, 1.6), (-1.8, 0.8)),
]
SEG = np.array([[a[0], a[1], b[0], b[1]] for a, b in WALLS], dtype=np.float64)
START = (-2.5, -1.0)


def cast_scan(x: float, y: float, yaw: float, max_range: float = 6.0) -> list[tuple[float, float]]:
    angles = np.radians(np.arange(0.0, 360.0, 1.0))
    world = angles + yaw
    dx, dy = np.cos(world)[:, None], np.sin(world)[:, None]
    ax, ay, bx, by = (SEG[:, i][None, :] for i in range(4))
    ex, ey = bx - ax, by - ay
    denom = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((ax - x) * ey - (ay - y) * ex) / denom
        u = ((ax - x) * dy - (ay - y) * dx) / denom
    valid = (np.abs(denom) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
    t = np.where(valid, t, np.inf).min(axis=1)
    return [(math.degrees(a), float(r) * 1000.0) for a, r in zip(angles, t) if r <= max_range]


def wall_distance(x: float, y: float) -> float:
    ax, ay, bx, by = SEG.T
    ex, ey = bx - ax, by - ay
    t = np.clip(((x - ax) * ex + (y - ay) * ey) / (ex * ex + ey * ey), 0.0, 1.0)
    return float(np.min(np.hypot(ax + t * ex - x, ay + t * ey - y)))


def inside_apartment_free(grid: OccupancyGrid) -> np.ndarray:
    """Cells that are truly free space inside the apartment (≥ 1 cell off walls)."""
    mask = np.zeros(grid.observed.shape, dtype=np.bool_)
    for gy in range(grid.config.height):
        for gx in range(grid.config.width):
            x, y = grid.grid_to_world(gx, gy)
            if -3.45 < x < 3.45 and -2.45 < y < 2.45 and not (-1.85 < x < -1.15 and 0.75 < y < 1.65):
                mask[gy, gx] = wall_distance(x, y) > 0.08
    return mask


def densify(path: list[tuple[float, float]], step: float = 0.025):
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        n = max(1, math.ceil(math.hypot(x1 - x0, y1 - y0) / step))
        for i in range(n + 1):
            yield x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n


class Sim:
    def __init__(self):
        self.engine = MappingEngine()
        self.engine.start_mapping_session("sim")
        self.x, self.y, self.yaw = START[0], START[1], 0.0
        self.seq = 0
        self.t_ns = 1_000_000_000
        self.min_clearance = math.inf

    def scan(self, count: int = 1) -> None:
        for _ in range(count):
            self.seq += 1
            self.t_ns += 100_000_000
            pose = Pose2D(self.x, self.y, self.yaw, True, "sim_truth")
            self.engine.grid.update_lidar(LidarScan(self.t_ns, self.seq, cast_scan(self.x, self.y, self.yaw)), pose)
            self.engine.pose = pose

    def drive(self, path: list[tuple[float, float]]) -> None:
        travelled = 0.0
        prev = (self.x, self.y)
        for px, py in densify(path):
            if math.dist(prev, (px, py)) > 1e-9:
                self.yaw = math.atan2(py - prev[1], px - prev[0])
            travelled += math.dist(prev, (px, py))
            prev = (px, py)
            self.x, self.y = px, py
            self.min_clearance = min(self.min_clearance, wall_distance(px, py))
            if travelled >= 0.2:
                travelled = 0.0
                self.scan()


def assert_route_known_free(test: unittest.TestCase, grid: OccupancyGrid, states: np.ndarray, path, start) -> None:
    for x, y in densify(path):
        if math.dist((x, y), start) <= 0.40:
            continue  # the robot's own footprint at the start (cleared like the planner)
        gx, gy = grid.world_to_grid(x, y)
        test.assertEqual(int(states[gy, gx]), 0, f"rota bilinmeyen/dolu hücreden geçiyor: {(x, y)}")


class ExplorationUnitTests(unittest.TestCase):
    def test_vectorised_inflation_matches_reference_disk(self):
        rng = np.random.default_rng(3)
        states = np.where(rng.random((41, 37)) < 0.03, 100, 0).astype(np.int8)
        r = 4
        ref = np.zeros(states.shape, dtype=bool)
        for gy, gx in np.argwhere(states >= 100):
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if dx * dx + dy * dy <= r * r and 0 <= gy + dy < 41 and 0 <= gx + dx < 37:
                        ref[gy + dy, gx + dx] = True
        np.testing.assert_array_equal(inflate_obstacles(states, r), ref)
        np.testing.assert_array_equal(dilate(states >= 100, 0), states >= 100)

    def _corridor_grid(self) -> OccupancyGrid:
        """Known free corridor shaped like a U; the unknown interior is a shortcut."""
        grid = OccupancyGrid()
        grid.log_odds[:, :] = 0.0
        grid.observed[:, :] = False
        def free(x0, x1, y0, y1):
            gx0, gy0 = grid.world_to_grid(x0, y0)
            gx1, gy1 = grid.world_to_grid(x1, y1)
            grid.log_odds[gy0:gy1 + 1, gx0:gx1 + 1] = -2.0
            grid.observed[gy0:gy1 + 1, gx0:gx1 + 1] = True
        free(-1.4, -0.4, -2.0, 2.0)   # left leg
        free(-1.4, 1.4, 1.0, 2.0)     # top bar
        free(0.4, 1.4, -2.0, 2.0)     # right leg
        return grid

    def test_exploration_route_never_enters_unknown_but_preview_still_may(self):
        grid = self._corridor_grid()
        start, goal = (-0.9, -1.5), (0.9, -1.5)
        states = grid.states()
        preview = plan_route(grid, start, goal, footprint_radius_m=0.2)
        self.assertTrue(preview.ok)
        crosses = any(states[grid.world_to_grid(x, y)[::-1]] < 0 for x, y in densify(preview.path_world))
        self.assertTrue(crosses, "varsayılan önizleme davranışı (bilinmeyene ceza ile izin) değişmemeli")
        strict = plan_route(grid, start, goal, footprint_radius_m=0.2, allow_unknown=False, unknown_clearance_m=0.1)
        self.assertTrue(strict.ok, strict.message)
        self.assertEqual(strict.unknown_ratio, 0.0)
        assert_route_known_free(self, grid, grid.states(), strict.path_world, start)
        self.assertGreater(strict.length_m, 6.0)

    def test_goal_in_unknown_is_rejected_for_exploration(self):
        grid = self._corridor_grid()
        result = plan_route(grid, (-0.9, -1.5), (0.0, 0.0), footprint_radius_m=0.2, allow_unknown=False)
        self.assertFalse(result.ok)
        self.assertEqual(result.status, "GOAL_UNKNOWN")

    def test_frontier_selection_targets_reachable_boundary_and_skips_attempted(self):
        grid = self._corridor_grid()
        cfg = ExplorationConfig(footprint_radius_m=0.2, unknown_clearance_m=0.1, max_path_m=3.0)
        selection = select_frontier_goals(grid, (-0.9, -1.5), cfg)
        self.assertEqual(selection.status, "GOAL")
        states = grid.states()
        for cand in selection.candidates:
            gx, gy = grid.world_to_grid(*cand.goal_world)
            self.assertEqual(states[gy, gx], 0)
            self.assertLessEqual(cand.path_cost_m, cfg.max_path_m + 1e-6)
            self.assertGreaterEqual(cand.path_cost_m, cfg.min_path_m)
        first = selection.candidates[0].goal_world
        again = select_frontier_goals(grid, (-0.9, -1.5), cfg, attempted_world=[first])
        self.assertTrue(all(math.dist(c.goal_world, first) > cfg.visited_radius_m for c in again.candidates))

    def test_small_frontier_specks_are_ignored(self):
        mask = np.zeros((20, 20), dtype=bool)
        mask[2, 2] = mask[2, 3] = True            # 2-cell speck
        mask[10, 5:15] = True                     # 10-cell frontier
        labels, sizes = label_clusters(mask, 6)
        self.assertEqual(list(sizes.values()), [10])
        self.assertEqual(labels[2, 2], 0)

    def test_fully_observed_closed_room_is_complete(self):
        grid = OccupancyGrid()
        sim_walls = [(-1.0, -1.0, 1.0, 1.0)]
        for x0, y0, x1, y1 in sim_walls:
            gx0, gy0 = grid.world_to_grid(x0, y0)
            gx1, gy1 = grid.world_to_grid(x1, y1)
            grid.log_odds[gy0:gy1 + 1, gx0:gx1 + 1] = -2.0
            grid.log_odds[gy0, gx0:gx1 + 1] = grid.log_odds[gy1, gx0:gx1 + 1] = 3.0
            grid.log_odds[gy0:gy1 + 1, gx0] = grid.log_odds[gy0:gy1 + 1, gx1] = 3.0
            grid.observed[gy0:gy1 + 1, gx0:gx1 + 1] = True
        self.assertFalse(frontier_mask(grid).any())
        self.assertEqual(select_frontier_goals(grid, (0.0, 0.0)).status, "COMPLETE")

    def test_engine_requires_mapping_session_and_replans_without_unknown(self):
        engine = MappingEngine()
        with self.assertRaises(ValueError):
            engine.start_exploration()
        engine.start_mapping_session("t")
        engine.start_exploration(2.5)
        self.assertTrue(engine.exploring())
        self.assertEqual(engine.snapshot(include_grid=False)["exploration"]["max_path_m"], 2.5)
        engine.stop_exploration("ilk sebep", "ABORTED")
        engine.stop_exploration("ikinci sebep")
        status = engine.snapshot(include_grid=False)["exploration"]
        self.assertEqual((status["state"], status["message"]), ("ABORTED", "ilk sebep"))
        self.assertIsNone(engine.goal)


class ClosedLoopExplorationTests(unittest.TestCase):
    def test_virtual_apartment_is_explored_without_unknown_routes_or_collision(self):
        sim = Sim()
        sim.scan(6)
        engine = sim.engine
        engine.start_exploration(3.1)
        legs = 0
        final = None
        while legs < 40:
            states = engine.grid.states()
            start = (sim.x, sim.y)
            result = engine.explore_next_goal()
            if result["status"] != "GOAL":
                final = result
                break
            plan = engine.plan
            self.assertTrue(plan.ok)
            self.assertEqual(plan.unknown_ratio, 0.0)
            self.assertLessEqual(plan.length_m, 3.1 + 1e-6)
            assert_route_known_free(self, engine.grid, states, plan.path_world, start)
            sim.drive(plan.path_world)
            sim.scan(10)  # settle: robot stands, map updates and confirms walls
            engine.exploration_leg_finished("COMPLETED", "sim")
            engine.clear_goal()
            legs += 1
        self.assertIsNotNone(final, "keşif bacak sınırında bitmemeli")
        # Remaining frontiers may only be unreachable pockets (inside the sofa
        # block, grazing-ray leaks through the outer wall): never a whole room.
        self.assertIn(final["status"], {"COMPLETE", "NO_REACHABLE"}, final["message"])
        truth = inside_apartment_free(engine.grid)
        coverage = (engine.grid.observed & truth).sum() / truth.sum()
        self.assertGreater(coverage, 0.93, f"kapsama {coverage:.2%}, {legs} bacak")
        self.assertGreater(sim.min_clearance, 0.30, "robot merkezi duvara fazla yaklaştı")
        # All three rooms were entered.
        visited = [tuple(p) for p in engine.snapshot(include_grid=False)["exploration"]["attempted"]]
        self.assertTrue(any(x > 0.2 and y > 0.7 for x, y in visited))
        self.assertTrue(any(x > 0.2 and y < 0.3 for x, y in visited))


@unittest.skipUnless(os.environ.get("APEX_RECORDED_SCANS"), "APEX_RECORDED_SCANS ayarlı değil")
class RecordedScanReplayTests(unittest.TestCase):
    def test_recorded_scans_yield_known_free_goal_or_complete(self):
        path = Path(os.environ["APEX_RECORDED_SCANS"])
        engine = MappingEngine()
        engine.start_mapping_session("replay")
        base = time.monotonic_ns()
        with gzip.open(path, "rt", encoding="utf-8") as handle:
            for index, line in enumerate(handle):
                if index >= int(os.environ.get("APEX_RECORDED_SCAN_LIMIT", "300")):
                    break
                record = json.loads(line)
                points = [(math.degrees(float(a)), float(r) * 1000.0) for a, r, *_ in record["points"]]
                engine.ingest_lidar(LidarScan(base + index * 100_000_000, int(record.get("sequence", index + 1)), points))
        self.assertGreater(engine.grid.scan_count, 3)
        engine.start_exploration(3.1)
        states = engine.grid.states()
        result = engine.explore_next_goal()
        self.assertIn(result["status"], {"GOAL", "COMPLETE", "NO_REACHABLE"})
        if result["status"] == "GOAL":
            self.assertEqual(engine.plan.unknown_ratio, 0.0)
            assert_route_known_free(self, engine.grid, states, engine.plan.path_world,
                                    (engine.pose.x_m, engine.pose.y_m))


# ─── server guards ──────────────────────────────────────────────────────────
import httpx
from fastapi.responses import JSONResponse

import apex_server as server

GOOD_TELEMETRY = {
    "outputsArmed": True, "pcaRightOnline": True, "pcaLeftOnline": True, "configValid": True,
    "homeSet": True, "failsafe": False, "spineState": "STAND", "mpuOnline": True,
    "mpuP": 0.0, "mpuR": 0.0, "batR": 7.6, "batL": 0.0,
}


class ExplorationApiTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.engine = MappingEngine()
        self.patches = [
            patch.object(server, "_mapping_engine", self.engine),
            patch.object(server, "_navigation_read_telemetry", AsyncMock(return_value=dict(GOOD_TELEMETRY))),
            patch.object(server, "_proxy_to_esp32", AsyncMock(return_value=JSONResponse({"ok": True}))),
        ]
        for item in self.patches:
            item.start()
        server._navigation_platform_status.clear()
        server._navigation_platform_status.update(state="IDLE", active=False)
        server._navigation_explore_task = None
        server._navigation_platform_task = None
        self.client = httpx.AsyncClient(transport=httpx.ASGITransport(app=server.app), base_url="http://test")

    async def asyncTearDown(self):
        await server._stop_navigation_exploration("test bitti")
        await self.client.aclose()
        for item in reversed(self.patches):
            item.stop()

    async def _start_idle_exploration(self):
        self.engine.start_mapping_session("t")
        async def idle_loop():
            await asyncio.sleep(3600)
        with patch.object(server, "_run_navigation_exploration", idle_loop):
            response = await self.client.post("/api/navigation/explore", json={"action": "start"})
        self.assertEqual(response.status_code, 200, response.text)
        self.assertTrue(server._navigation_exploring())

    async def test_start_opens_mapping_session_and_refuses_frozen_map(self):
        async def idle_loop():
            await asyncio.sleep(3600)
        with patch.object(server, "_set_lidar_motor", AsyncMock(return_value={"applied": True})) as motor, \
                patch.object(server, "_run_navigation_exploration", idle_loop):
            response = await self.client.post("/api/navigation/explore", json={"action": "start"})
        self.assertEqual(response.status_code, 200, response.text)
        motor.assert_awaited_once_with(True)
        self.assertEqual(self.engine.mapping_state, "MAPPING")
        self.assertTrue(server._navigation_exploring())
        await server._stop_navigation_exploration("test")
        self.engine.mapping_state = "FROZEN"
        response = await self.client.post("/api/navigation/explore", json={"action": "start"})
        self.assertEqual(response.status_code, 409)
        self.assertFalse(server._navigation_exploring())

    async def test_start_fails_closed_when_lidar_motor_does_not_start(self):
        with patch.object(server, "_set_lidar_motor", AsyncMock(return_value={"applied": False, "error": "x"})):
            response = await self.client.post("/api/navigation/explore", json={"action": "start"})
        self.assertEqual(response.status_code, 409)
        self.assertFalse(server._navigation_exploring())
        self.assertEqual(self.engine.mapping_state, "LIVE_PREVIEW")

    async def test_start_blocked_by_esp_failsafe_without_recovery(self):
        self.engine.start_mapping_session("t")
        server._navigation_read_telemetry.return_value = {**GOOD_TELEMETRY, "failsafe": True}
        with patch.object(server, "_motion_start_telemetry", AsyncMock()) as recovery:
            response = await self.client.post("/api/navigation/explore", json={"action": "start"})
        self.assertEqual(response.status_code, 409)
        self.assertEqual(response.json()["exploration"]["state"], "BLOCKED")
        recovery.assert_not_awaited()

    async def test_operator_nonzero_joy_stops_exploration_zero_joy_does_not(self):
        await self._start_idle_exploration()
        zero = await self.client.get("/joy", params={"x": "0", "y": "0", "r": "0"})
        self.assertNotEqual(zero.status_code, 500)
        self.assertTrue(server._navigation_exploring())
        moved = await self.client.get("/joy", params={"x": "0", "y": "0.3", "r": "0"})
        self.assertEqual(moved.status_code, 409)
        self.assertFalse(server._navigation_exploring())
        status = self.engine.snapshot(include_grid=False)["exploration"]
        self.assertIn("/joy", status["message"])

    async def test_mode_and_goal_commands_stop_exploration(self):
        await self._start_idle_exploration()
        await self.client.get("/mode", params={"m": "idle"})
        self.assertFalse(server._navigation_exploring())
        await self._start_idle_exploration()
        await self.client.post("/api/navigation/goal", json={"x_m": 0.5, "y_m": 0.0})
        self.assertFalse(server._navigation_exploring())

    async def test_stop_endpoint_and_gimbal_is_not_intervention(self):
        await self._start_idle_exploration()
        await self.client.get("/setGimbal", params={"pan": "90"})
        self.assertTrue(server._navigation_exploring())
        response = await self.client.post("/api/navigation/explore", json={"action": "stop", "reason": "PS3 L1"})
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json()["exploration"]["message"], "PS3 L1")
        self.assertFalse(server._navigation_exploring())

    async def test_leg_failure_or_failsafe_aborts_and_completion_finishes(self):
        self.engine.start_mapping_session("t")
        self.engine.start_exploration(3.0)
        selections = iter([
            {"status": "GOAL", "message": "", "goal": {"x_m": 1.0, "y_m": 0.0}},
            {"status": "COMPLETE", "message": "bitti"},
        ])

        async def leg(exploration=False):
            self.assertTrue(exploration)
            server._navigation_platform_status.update(state="COMPLETED", active=False, message="ok")
            return {}

        with patch.object(server, "_navigation_exploration_wait_ready", AsyncMock()), \
                patch.object(self.engine, "explore_next_goal", lambda: next(selections)), \
                patch.object(server, "_begin_navigation_execution", leg), \
                patch.object(server, "NAV_EXPLORE_SETTLE_S", 0.0):
            await server._run_navigation_exploration()
        status = self.engine.snapshot(include_grid=False)["exploration"]
        self.assertEqual((status["state"], status["legs"]), ("COMPLETE", 1))

        self.engine.start_exploration(3.0)
        async def failsafe_leg(exploration=False):
            raise ValueError("Omurilik failsafe durumunda")
        with patch.object(server, "_navigation_exploration_wait_ready", AsyncMock()), \
                patch.object(self.engine, "explore_next_goal",
                             lambda: {"status": "GOAL", "message": "", "goal": {"x_m": 1.0, "y_m": 0.0}}), \
                patch.object(server, "_begin_navigation_execution", failsafe_leg):
            await server._run_navigation_exploration()
        status = self.engine.snapshot(include_grid=False)["exploration"]
        self.assertEqual(status["state"], "ABORTED")
        self.assertIn("failsafe", status["message"])

        self.engine.start_exploration(3.0)
        async def obstacle_leg(exploration=False):
            server._navigation_platform_status.update(
                state="ABORTED", active=False, message="Güvenli duruş: Rota koridorunda 0.30 m engel algılandı")
            return {}
        with patch.object(server, "_navigation_exploration_wait_ready", AsyncMock()), \
                patch.object(self.engine, "explore_next_goal",
                             lambda: {"status": "GOAL", "message": "", "goal": {"x_m": 1.0, "y_m": 0.0}}), \
                patch.object(server, "_begin_navigation_execution", obstacle_leg):
            await server._run_navigation_exploration()
        status = self.engine.snapshot(include_grid=False)["exploration"]
        self.assertEqual(status["state"], "ABORTED")
        self.assertIn("engel", status["message"])

    async def test_stale_lidar_stops_before_goal_selection(self):
        self.engine.start_mapping_session("t")
        self.engine.start_exploration(3.0)
        with patch.object(server, "NAV_EXPLORE_READY_TIMEOUT_S", 0.05), \
                patch.object(self.engine, "explore_next_goal", AsyncMock()) as select:
            await server._run_navigation_exploration()
        status = self.engine.snapshot(include_grid=False)["exploration"]
        self.assertEqual(status["state"], "ABORTED")
        self.assertIn("bayat", status["message"])
        select.assert_not_called()

    async def test_begin_execution_for_exploration_never_clears_failsafe(self):
        self.engine.start_mapping_session("t")
        server._navigation_read_telemetry.return_value = {**GOOD_TELEMETRY, "failsafe": True}
        snapshot = {"route_ok": True, "route": [[0.0, 0.0], [0.5, 0.0]], "goal": {"x_m": 0.5, "y_m": 0.0}}
        with patch.object(self.engine, "snapshot", lambda include_grid=False: snapshot), \
                patch.object(server, "_motion_start_telemetry", AsyncMock()) as recovery:
            with self.assertRaises(ValueError) as raised:
                await server._begin_navigation_execution(exploration=True)
        self.assertIn("failsafe", str(raised.exception))
        recovery.assert_not_awaited()

    async def test_route_heartbeat_keeps_feeding_deadman_while_snapshot_is_slow(self):
        """Regression 2026-11-28: a busy engine lock delayed the first JOY > 750 ms,
        the ESP latched its motion failsafe and refused JOY (JOY_STATE_OR_RANGE)."""
        sent = []
        calls = {"n": 0}

        async def fake_direct(client, path, query, *, timeout=None):
            sent.append((time.monotonic(), path, dict(query)))
            return httpx.Response(200, text='{"ok":true}', request=httpx.Request("GET", "http://spine"))

        def slow_snapshot(include_grid=False):
            calls["n"] += 1
            if calls["n"] == 3:
                time.sleep(1.0)  # engine lock held by mapping/ws work
            server._lidar_last_scan_ts = time.monotonic()
            x = min(0.3, 0.03 * calls["n"])
            return {
                "pose": {"x_m": x, "y_m": 0.0, "yaw_rad": 0.0, "trusted": True},
                "local_slam": {"state": "TRACKING"}, "sensors": {"lidar": {"fresh": True}},
                "goal": {"x_m": 0.3, "y_m": 0.0}, "approval_mode": "manual", "route_ok": True,
                "route": [[0.0, 0.0], [0.3, 0.0]],
            }

        with patch.object(server, "_navigation_direct_request", fake_direct), \
                patch.object(self.engine, "snapshot", slow_snapshot), \
                patch.object(server, "_get_lidar_distance_at_angle", lambda *a: 2.0), \
                patch.object(server, "_lidar_points", [(float(a), 1500.0) for a in range(360)]), \
                patch.object(server, "_lidar_online", True):
            await server._run_navigation_platform_test(
                [[0.0, 0.0], [0.3, 0.0]], {"z": -60.0, "len": 40.0, "lift": 20.0, "spd": 1000.0})
        self.assertEqual(server._navigation_platform_status["state"], "COMPLETED",
                         server._navigation_platform_status.get("message"))
        mode_at = next(t for t, path, q in sent if path == "/mode")
        joys = [(t, q) for t, path, q in sent if path == "/joy" and t > mode_at]
        self.assertLess(joys[0][0] - mode_at, 0.15)
        gaps = [b[0] - a[0] for a, b in zip(joys, joys[1:])]
        self.assertLess(max(gaps), 0.30, f"en uzun JOY boşluğu {max(gaps):.2f} s")
        stalled = [q for t, q in joys if any(float(q[k]) for k in "xyr")]
        self.assertTrue(stalled, "rota hiç hareket komutu üretmedi")
        # While the snapshot stalled for 1 s the stale command was replaced by zero.
        zeros_mid = [q for t, q in joys if all(float(q[k]) == 0.0 for k in "xyr")]
        self.assertGreaterEqual(len(zeros_mid), 5)

    def test_pivot_sign_matches_mirrored_lidar_frame_and_arrival_radius(self):
        left = server._navigation_heading_error([0, 0], [0.0, 1.0], 0.0)
        self.assertAlmostEqual(math.degrees(left), 90.0)
        self.assertEqual(server.NAV_ROUTE_TURN_SIGN, -1.0)
        # Map is mirrored (RPLIDAR CW angles): +yaw in the map is a real RIGHT
        # turn, i.e. firmware +r. Live 2026-11-28 the opposite sign turned away.
        x, y, r = server._navigation_pivot_command(+1.0)
        self.assertEqual((x, y), (0.0, 0.0))
        self.assertGreater(r, 0.0)
        self.assertLess(server._navigation_pivot_command(-1.0)[2], 0.0)
        _, _, arc_r = server._navigation_arc_command([0, 0], [1.0, 0.3], 0.0, 0.25)
        self.assertGreater(arc_r, 0.0, "yürürken düzeltme de aynı işareti kullanmalı")
        self.assertGreater(abs(math.degrees(server._navigation_heading_error([0, 0], [-1.0, 0.0], 0.0))),
                           server.NAV_ROUTE_PIVOT_START_DEG)
        self.assertAlmostEqual(server.NAV_ROUTE_GOAL_TOLERANCE_M, 0.10)

    async def test_pivot_commits_direction_and_stops_when_turning_the_wrong_way(self):
        sent = []
        yaw = {"v": 0.0}

        async def fake_direct(client, path, query, *, timeout=None):
            sent.append((path, dict(query)))
            if path == "/joy":
                r = float(query["r"])
                # Simulated robot obeys the WRONG sign: +r lowers map yaw.
                yaw["v"] -= 0.04 * r
            return httpx.Response(200, text='{"ok":true}', request=httpx.Request("GET", "http://spine"))

        def snapshot(include_grid=False):
            server._lidar_last_scan_ts = time.monotonic()
            return {
                "pose": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": yaw["v"], "trusted": True},
                "local_slam": {"state": "TRACKING"}, "sensors": {"lidar": {"fresh": True}},
                "goal": {"x_m": -1.0, "y_m": 0.05}, "approval_mode": "manual", "route_ok": True,
            }

        with patch.object(server, "_navigation_direct_request", fake_direct), \
                patch.object(self.engine, "snapshot", snapshot), \
                patch.object(server, "_get_lidar_distance_at_angle", lambda *a: 2.0), \
                patch.object(server, "_lidar_points", [(float(a), 1500.0) for a in range(360)]), \
                patch.object(server, "_lidar_online", True):
            await server._run_navigation_platform_test(
                [[0.0, 0.0], [-1.0, 0.05]], {"z": -60.0, "len": 40.0, "lift": 20.0, "spd": 1000.0})
        status = server._navigation_platform_status
        self.assertEqual(status["state"], "ABORTED")
        self.assertIn("ters yöne", status["message"])
        turns = {math.copysign(1, float(q["r"])) for p, q in sent if p == "/joy" and float(q["r"])}
        self.assertEqual(len(turns), 1, "yerinde dönüş yön değiştirip titrememeli")

    def test_battery_gate_is_2s_and_ignores_unconnected_input(self):
        ok = dict(GOOD_TELEMETRY)
        self.assertIsNone(server._navigation_telemetry_error(ok))
        self.assertIn("6.8", server._navigation_telemetry_error({**ok, "batR": 6.7}))
        self.assertIsNotNone(server._navigation_telemetry_error({**ok, "batR": 0.0}))
        self.assertEqual(server.NAV_PLATFORM_TEST_MIN_BATTERY_V, 6.8)

    def test_exploration_leg_fits_executor_limits(self):
        budget = server.NAV_ROUTE_MAX_DURATION_S * server.NAV_ROUTE_FULL_SPEED_MPS * server.NAV_ROUTE_JOY_MAG
        self.assertLess(server.NAV_EXPLORE_MAX_PATH_M, budget)
        self.assertLess(server.NAV_EXPLORE_MAX_PATH_M, server.NAV_ROUTE_MAX_LENGTH_M)


if __name__ == "__main__":
    unittest.main()
