"""Thread-safe mapping and route-decision engine for guarded execution."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import asdict

import numpy as np

from .contracts import ImuSample, LidarScan, Pose2D, TofSample
from .exploration import ExplorationConfig, select_frontier_goals
from .filters import LidarOutlierFilter
from .occupancy import GridConfig, OccupancyGrid, rle_encode
from .planner import PlanResult, plan_route
from .pointcloud import project_lidar_scan
from .pose_graph import PoseGraph
from .scan_matcher import CorrelativeScanMatcher, MatchResult, normalize_angle


class MappingEngine:
    """Sensor/route state only; actuator transport remains in apex_server."""

    EXECUTION_LOCKED = False
    MIN_BOOTSTRAP_ENDPOINT_CELLS = 40

    def __init__(self, config: GridConfig | None = None):
        self._lock = threading.RLock()
        self.grid = OccupancyGrid(config)
        self.pose = Pose2D()
        self.goal: tuple[float, float] | None = None
        self.plan: PlanResult | None = None
        self.approval_mode = "manual"
        self.approved = False
        self.decision = "NO_GOAL"
        self.last_lidar_ns = 0
        self.last_map_update_ns = 0
        self.last_imu: ImuSample | None = None
        self.last_tof: TofSample | None = None
        self.last_camera_ns = 0
        self.camera_healthy = False
        self._revision = 0
        # model_parameters.yaml içindeki sensör pozları hâlâ provisional.
        # Ölçülmüş dış kalibrasyon gelmeden 3D/renk füzyonu güvenilir sayılmaz.
        self.extrinsics_trusted = False
        self.camera_calibrated = False
        self.scan_matcher = CorrelativeScanMatcher()
        self.outlier_filter = LidarOutlierFilter()
        self._latest_cloud_xyz = np.empty((0, 3), dtype=np.float32)
        self._latest_cloud_sequence = 0
        self.pose_graph = PoseGraph()
        self._archived_global_slam = False
        self._archived_global_status: dict | None = None
        self.last_match = MatchResult(False, self.pose, 0.0, 0.0, 0, reason="WAITING_FIRST_SCAN")
        self._last_lidar_imu_yaw_deg: float | None = None
        self._imu_yaw_sign: int | None = None
        self._imu_sign_candidate: int | None = None
        self._imu_sign_votes = 0
        self._accepted_matches = 0
        self._rejected_matches = 0
        self._last_input_key: tuple[int, int] | None = None
        self.mapping_state = "LIVE_PREVIEW"
        self.mapping_label = ""
        self.mapping_started_at: float | None = None
        self.mapping_finished_at: float | None = None
        self.mapping_archive_id: str | None = None
        self.mapping_saved_at: str | None = None
        self.exploration_config = ExplorationConfig()
        self._exploration = self._idle_exploration()

    def ingest_lidar(self, scan: LidarScan) -> bool:
        with self._lock:
            input_key = (int(scan.sequence), int(scan.timestamp_ns))
            if input_key == self._last_input_key:
                return False
            self._last_input_key = input_key

            imu_delta_rad: float | None = None
            yaw_delta_deg: float | None = None
            current_imu_yaw: float | None = None
            if self.last_imu and self.last_imu.valid:
                current_imu_yaw = float(self.last_imu.yaw_deg)
                if self._last_lidar_imu_yaw_deg is not None:
                    delta_deg = (current_imu_yaw - self._last_lidar_imu_yaw_deg + 180.0) % 360.0 - 180.0
                    if abs(delta_deg) <= 60.0:
                        yaw_delta_deg = delta_deg
                        imu_delta_rad = math.radians(delta_deg)

            scan = self.outlier_filter.filter(scan, yaw_delta_deg)

            # A motor-start fragment can contain many packets but cover only
            # a few distinct cells. Anchoring the whole map to it leaves every
            # subsequent full scan at LOW_CORRELATION forever.
            endpoint_cells = self._distinct_endpoint_cells(scan)
            quality_scan = len(scan.points) >= self.scan_matcher.config.min_scan_points
            if (self.grid.scan_count == 0 and quality_scan and
                    endpoint_cells < self.MIN_BOOTSTRAP_ENDPOINT_CELLS):
                self.last_match = MatchResult(False, self.pose, 0.0, 0.0,
                                              len(scan.points), reason="WAITING_FULL_SCAN")
                self.last_lidar_ns = scan.timestamp_ns
                if self.mapping_state != "FROZEN":
                    self._update_sparse_cloud_locked(scan)
                self._revision += 1
                return False

            if (self.mapping_state == "LIVE_PREVIEW" and self.goal is None and
                    self.grid.scan_count == 1 and self._accepted_matches == 0 and
                    self._rejected_matches >= 6 and
                    endpoint_cells >= self.MIN_BOOTSTRAP_ENDPOINT_CELLS):
                # Recover a previous bad one-scan preview without waiting for
                # an operator to clear it. Never reset an active/saved map.
                self._reset_map_locked()
                self._last_input_key = input_key

            first_scan = self.grid.scan_count == 0
            frozen = self.mapping_state == "FROZEN"
            pose_changed = False
            was_tracking = self.last_match.accepted
            if first_scan:
                changed = self.grid.update_lidar(scan, self.pose)
                self.last_match = MatchResult(False, self.pose, 0.0, 0.0, len(scan.points), reason="INITIALIZING_SUBMAP")
                if self.mapping_state == "MAPPING":
                    stored = self._copy_scan(scan)
                    observation = self.pose_graph.record_scan(self.pose, stored)
                    self.pose_graph.maybe_add_keyframe(self.pose, stored, force=True, observation_index=observation)
            else:
                match = self.scan_matcher.match(
                    scan, self.grid, self.pose, imu_yaw_delta_rad=imu_delta_rad, imu_sign=self._imu_yaw_sign,
                )
                self.last_match = match
                if match.accepted:
                    self._accepted_matches += 1
                    self._rejected_matches = 0
                    if match.imu_sign in (-1, 1) and imu_delta_rad is not None and abs(imu_delta_rad) >= math.radians(0.5):
                        if self._imu_sign_candidate == match.imu_sign:
                            self._imu_sign_votes += 1
                        else:
                            self._imu_sign_candidate = match.imu_sign
                            self._imu_sign_votes = 1
                        if self._imu_sign_votes >= 3:
                            self._imu_yaw_sign = match.imu_sign
                    next_pose = Pose2D(
                        x_m=match.pose.x_m,
                        y_m=match.pose.y_m,
                        yaw_rad=normalize_angle(match.pose.yaw_rad),
                        trusted=self._accepted_matches >= 3,
                        source="lidar_imu_correlative",
                    )
                    pose_changed = next_pose != self.pose
                    self.pose = next_pose
                    changed = False if frozen else self.grid.update_lidar(scan, self.pose)
                    if self.mapping_state == "MAPPING":
                        stored = self._copy_scan(scan)
                        observation = self.pose_graph.record_scan(self.pose, stored)
                        self.pose_graph.maybe_add_keyframe(self.pose, stored, observation_index=observation)
                elif match.reason == "INITIALIZING_SUBMAP":
                    # Bootstrap only: build enough geometry for matching. Once
                    # the submap is mature, rejected scans are never overlaid.
                    changed = False if frozen else self.grid.update_lidar(scan, self.pose)
                    if self.mapping_state == "MAPPING" and changed:
                        stored = self._copy_scan(scan)
                        observation = self.pose_graph.record_scan(self.pose, stored)
                        self.pose_graph.maybe_add_keyframe(self.pose, stored, observation_index=observation)
                else:
                    self._rejected_matches += 1
                    changed = False

            if current_imu_yaw is not None:
                self._last_lidar_imu_yaw_deg = current_imu_yaw
            # The browser accumulates sparse-cloud packets into a persistent
            # coloured map. Never publish a scan that local SLAM rejected;
            # doing so used the previous pose and painted duplicated/smeared
            # geometry even though the 2D occupancy grid correctly rejected it.
            cloud_admissible = first_scan or self.last_match.accepted or self.last_match.reason == "INITIALIZING_SUBMAP"
            if cloud_admissible and not frozen:
                self._update_sparse_cloud_locked(scan)
            self.last_lidar_ns = scan.timestamp_ns
            if changed:
                self.last_map_update_ns = scan.timestamp_ns
            tracking_state_changed = was_tracking != self.last_match.accepted
            if changed or pose_changed or tracking_state_changed:
                if self.goal is not None:
                    self._replan_locked(preserve_approval_if_same=True)
                self._revision += 1
            elif not first_scan and (
                self._rejected_matches in {1, 3} or self._rejected_matches % 10 == 0
            ):
                # Publish tracking/rejection diagnostics even when a weak scan
                # was intentionally kept out of the probability grid. Rate
                # limit repeated identical failures to avoid UI churn.
                self._revision += 1
            return changed

    def _distinct_endpoint_cells(self, scan: LidarScan) -> int:
        resolution = self.grid.config.resolution_m
        cells = set()
        for angle_deg, distance_mm in scan.points:
            distance_m = float(distance_mm) / 1000.0
            if not math.isfinite(distance_m) or not self.grid.config.min_range_m <= distance_m <= self.grid.config.max_range_m:
                continue
            angle = math.radians(float(angle_deg))
            cells.add((round(distance_m * math.cos(angle) / resolution),
                       round(distance_m * math.sin(angle) / resolution)))
        return len(cells)

    def _update_sparse_cloud_locked(self, scan: LidarScan) -> None:
        if not self.last_imu or not self.last_imu.valid or len(scan.points) < 1:
            self._latest_cloud_xyz = np.empty((0, 3), dtype=np.float32)
            return
        xyz = project_lidar_scan(
            scan,
            roll_rad=math.radians(float(self.last_imu.roll_deg)),
            pitch_rad=math.radians(float(self.last_imu.pitch_deg)),
            yaw_rad=float(self.pose.yaw_rad),
            translation_xyz_m=(float(self.pose.x_m), float(self.pose.y_m), 0.0),
            max_range_m=self.grid.config.max_range_m,
        )
        if len(xyz) > 720:
            xyz = xyz[:: max(1, math.ceil(len(xyz) / 720))][:720]
        self._latest_cloud_xyz = np.asarray(xyz, dtype=np.float32)
        self._latest_cloud_sequence = int(scan.sequence)

    @staticmethod
    def _copy_scan(scan: LidarScan) -> LidarScan:
        return LidarScan(
            timestamp_ns=int(scan.timestamp_ns), sequence=int(scan.sequence),
            points=tuple((float(angle), float(distance)) for angle, distance in scan.points),
            frame_id=str(scan.frame_id),
        )

    def ingest_imu(self, sample: ImuSample) -> None:
        with self._lock:
            self.last_imu = sample
            # MPU6050 yaw drifts and cannot become map yaw without scan/visual
            # odometry. Roll/pitch are retained for the future 3D projector.

    def ingest_tof(self, sample: TofSample) -> None:
        with self._lock:
            self.last_tof = sample
            if self.mapping_state != "FROZEN":
                self.grid.update_tof(sample, self.pose)

    def set_camera_health(self, healthy: bool, timestamp_ns: int | None = None) -> None:
        with self._lock:
            changed = self.camera_healthy != bool(healthy)
            self.camera_healthy = bool(healthy)
            self.last_camera_ns = int(timestamp_ns or time.monotonic_ns())
            if changed:
                self._revision += 1

    def revision(self) -> int:
        """Return a cheap monotonic state revision for event-driven publishers."""
        with self._lock:
            return self._revision

    def set_goal(self, x_m: float, y_m: float) -> dict:
        if not all(math.isfinite(v) for v in (x_m, y_m)):
            raise ValueError("goal coordinates must be finite")
        with self._lock:
            self.goal = (round(float(x_m), 3), round(float(y_m), 3))
            self.approved = False
            self._replan_locked()
            self._revision += 1
            return self._plan_status_locked()

    def set_approval_mode(self, mode: str) -> dict:
        if mode not in {"manual", "auto"}:
            raise ValueError("mode must be manual or auto")
        with self._lock:
            self.approval_mode = mode
            self.approved = False
            if self.goal is not None:
                self._replan_locked()
            self._revision += 1
            return self._plan_status_locked()

    def approve_preview(self) -> dict:
        with self._lock:
            if not self.plan or not self.plan.ok:
                raise ValueError("there is no valid route to approve")
            self.approved = True
            self.decision = "APPROVED_FOR_EXECUTION"
            self._revision += 1
            return self._plan_status_locked()

    def clear_goal(self) -> dict:
        with self._lock:
            self.goal = None
            self.plan = None
            self.approved = False
            self.decision = "NO_GOAL"
            self._revision += 1
            return self._plan_status_locked()

    def clear_map(self) -> None:
        with self._lock:
            self.stop_exploration("Harita temizlendi")
            self._reset_map_locked()
            self.mapping_state = "LIVE_PREVIEW"
            self.mapping_label = ""
            self.mapping_started_at = None
            self.mapping_finished_at = None
            self.mapping_archive_id = None
            self.mapping_saved_at = None
            self._revision += 1

    def _reset_map_locked(self) -> None:
        self.grid.clear()
        self.pose = Pose2D()
        self.last_map_update_ns = 0
        self.last_match = MatchResult(False, self.pose, 0.0, 0.0, 0, reason="WAITING_FIRST_SCAN")
        self._last_lidar_imu_yaw_deg = None
        self._imu_yaw_sign = None
        self._imu_sign_candidate = None
        self._imu_sign_votes = 0
        self._accepted_matches = 0
        self._rejected_matches = 0
        self._last_input_key = None
        self.outlier_filter.clear()
        self._latest_cloud_xyz = np.empty((0, 3), dtype=np.float32)
        self._latest_cloud_sequence = 0
        self.pose_graph.clear()
        self._archived_global_slam = False
        self._archived_global_status = None
        self.goal = None
        self.plan = None
        self.approved = False
        self.decision = "NO_GOAL"

    def start_mapping_session(self, label: str = "Ev Haritası") -> dict:
        with self._lock:
            self.stop_exploration("Yeni haritalama oturumu başlatıldı")
            self._reset_map_locked()
            self.mapping_state = "MAPPING"
            self.mapping_label = str(label).strip()[:80] or "Ev Haritası"
            self.mapping_started_at = time.time()
            self.mapping_finished_at = None
            self.mapping_archive_id = None
            self.mapping_saved_at = None
            self._revision += 1
            return self._mapping_status_locked()

    def finish_mapping_session(self) -> dict:
        with self._lock:
            if self.mapping_state == "FROZEN" and not self.mapping_archive_id:
                return self._mapping_status_locked()
            if self.mapping_state != "MAPPING":
                raise ValueError("aktif haritalama oturumu yok")
            if self.grid.scan_count < 3 or not np.any(self.grid.observed):
                raise ValueError("kaydetmek için yeterli LiDAR taraması yok")
            self.stop_exploration("Haritalama bitirildi")
            corrected_poses = self.pose_graph.finalize()
            if self.pose_graph.optimized and corrected_poses:
                # Loop constraints alter historic poses.  Rebuild once from
                # immutable keyframe scans instead of warping probability
                # cells, which avoids doubled walls after closing a circuit.
                rebuilt = OccupancyGrid(self.grid.config)
                for sequence, (observation, corrected) in enumerate(self.pose_graph.corrected_observations(corrected_poses), 1):
                    corrected_pose = Pose2D(
                        float(corrected[0]), float(corrected[1]), normalize_angle(float(corrected[2])),
                        True, "global_pose_graph",
                    )
                    rebuilt.update_lidar(LidarScan(
                        timestamp_ns=observation.timestamp_ns,
                        sequence=sequence,
                        points=observation.polar_points,
                        frame_id=observation.frame_id,
                    ), corrected_pose)
                self.grid = rebuilt
                final = corrected_poses[-1]
                self.pose = Pose2D(float(final[0]), float(final[1]), normalize_angle(float(final[2])), True, "global_pose_graph")
                self.grid.pose = self.pose
                self.last_map_update_ns = time.monotonic_ns()
            self.mapping_state = "FROZEN"
            self.mapping_finished_at = time.time()
            self._revision += 1
            return self._mapping_status_locked()

    def export_archive(self) -> dict:
        with self._lock:
            if self.mapping_state != "FROZEN":
                raise ValueError("harita bitirilmeden arşivlenemez")
            return {
                "log_odds": self.grid.log_odds.copy(),
                "observed": self.grid.observed.copy(),
                "hit_count": self.grid.hit_count.copy(),
                "pose": np.asarray([self.pose.x_m, self.pose.y_m, self.pose.yaw_rad], dtype=np.float64),
                "metadata": {
                    "resolution_m": self.grid.config.resolution_m,
                    "origin_x_m": self.grid.origin_x_m,
                    "origin_y_m": self.grid.origin_y_m,
                    "scan_count": self.grid.scan_count,
                    "confirmed_cells": int(self.grid.confirmed_mask().sum()),
                    "mapping_started_at": self.mapping_started_at,
                    "mapping_finished_at": self.mapping_finished_at,
                    "global_slam": self._global_slam_ready_locked(),
                    "pose_graph": self.pose_graph.status(),
                },
            }

    def mark_archive_saved(self, metadata: dict) -> dict:
        with self._lock:
            self.mapping_archive_id = str(metadata["map_id"])
            self.mapping_saved_at = str(metadata["saved_at_utc"])
            self._revision += 1
            return self._mapping_status_locked()

    def load_archive(self, payload: dict) -> dict:
        with self._lock:
            metadata = dict(payload["metadata"])
            expected = (self.grid.config.height, self.grid.config.width)
            log_odds = np.asarray(payload["log_odds"], dtype=np.float32)
            observed = np.asarray(payload["observed"], dtype=np.bool_)
            hit_count = np.asarray(payload["hit_count"], dtype=np.uint16)
            pose = np.asarray(payload["pose"], dtype=np.float64)
            if log_odds.shape != expected or observed.shape != expected or hit_count.shape != expected:
                raise ValueError("harita boyutu bu robot yapılandırmasıyla uyuşmuyor")
            if not math.isclose(float(metadata.get("resolution_m", -1.0)), self.grid.config.resolution_m, abs_tol=1e-9):
                raise ValueError("harita çözünürlüğü bu robot yapılandırmasıyla uyuşmuyor")
            if not math.isclose(float(metadata.get("origin_x_m", math.inf)), self.grid.origin_x_m, abs_tol=1e-9) \
                    or not math.isclose(float(metadata.get("origin_y_m", math.inf)), self.grid.origin_y_m, abs_tol=1e-9):
                raise ValueError("harita orijini bu robot yapılandırmasıyla uyuşmuyor")
            if pose.shape != (3,) or not np.all(np.isfinite(pose)) or not np.all(np.isfinite(log_odds)):
                raise ValueError("harita sayısal verisi geçersiz")
            self.stop_exploration("Kayıtlı harita yüklendi")
            self._reset_map_locked()
            self.grid.log_odds[:, :] = np.clip(log_odds, self.grid.config.log_min, self.grid.config.log_max)
            self.grid.observed[:, :] = observed
            self.grid.hit_count[:, :] = hit_count
            self.grid.scan_count = max(0, int(metadata.get("scan_count", 0)))
            self.pose = Pose2D(float(pose[0]), float(pose[1]), normalize_angle(float(pose[2])), False, "saved_map_seed")
            self.grid.pose = self.pose
            self.last_map_update_ns = time.monotonic_ns()
            self.mapping_state = "FROZEN"
            self.mapping_label = str(metadata.get("display_name") or "Kayıtlı Harita")
            self.mapping_started_at = metadata.get("mapping_started_at")
            self.mapping_finished_at = metadata.get("mapping_finished_at")
            self.mapping_archive_id = str(metadata.get("map_id"))
            self.mapping_saved_at = str(metadata.get("saved_at_utc"))
            self._archived_global_slam = bool(metadata.get("global_slam", False))
            archived_status = metadata.get("pose_graph")
            self._archived_global_status = dict(archived_status) if isinstance(archived_status, dict) else None
            self._revision += 1
            return self._mapping_status_locked()

    # ── Supervised frontier exploration (state only; motion is in apex_server) ──
    @staticmethod
    def _idle_exploration() -> dict:
        return {
            "active": False, "state": "IDLE", "message": "Keşif kapalı",
            "legs": 0, "started_at": None, "finished_at": None,
            "current_goal": None, "attempted": [], "candidates": [],
            "frontier_cells": 0, "clusters": 0,
        }

    def exploring(self) -> bool:
        with self._lock:
            return bool(self._exploration["active"])

    def start_exploration(self, max_path_m: float | None = None) -> dict:
        with self._lock:
            if self.mapping_state != "MAPPING":
                raise ValueError("keşif yalnız aktif haritalama oturumunda başlatılabilir")
            if self._exploration["active"]:
                raise ValueError("keşif zaten çalışıyor")
            if max_path_m is not None:
                if not math.isfinite(max_path_m) or max_path_m < 0.5:
                    raise ValueError("keşif rota sınırı geçersiz")
                cfg = self.exploration_config
                self.exploration_config = ExplorationConfig(**{**cfg.__dict__, "max_path_m": float(max_path_m)})
            self._exploration = {
                **self._idle_exploration(),
                "active": True, "state": "RUNNING", "message": "Keşif başlatıldı",
                "started_at": time.time(),
            }
            self.goal = None
            self.plan = None
            self.approved = False
            self.decision = "EXPLORATION"
            self._revision += 1
            return self._exploration_status_locked()

    def stop_exploration(self, message: str, state: str = "STOPPED") -> dict:
        """Idempotent: the first stop reason wins, later calls are no-ops."""
        with self._lock:
            if self._exploration["active"]:
                self._exploration.update(
                    active=False, state=state, message=str(message)[:200],
                    finished_at=time.time(),
                )
                self.goal = None
                self.plan = None
                self.approved = False
                self.decision = "NO_GOAL"
                self._revision += 1
            return self._exploration_status_locked()

    def explore_next_goal(self) -> dict:
        """Select the next frontier goal and plan a known-free route to it."""
        with self._lock:
            if not self._exploration["active"]:
                raise ValueError("keşif çalışmıyor")
            if self.mapping_state != "MAPPING":
                raise ValueError("haritalama oturumu aktif değil")
            cfg = self.exploration_config
            attempted = [tuple(point) for point in self._exploration["attempted"]]
            selection = select_frontier_goals(self.grid, (self.pose.x_m, self.pose.y_m), cfg, attempted)
            self._exploration.update(
                frontier_cells=selection.frontier_cells, clusters=selection.clusters,
                candidates=[
                    {"x_m": c.goal_world[0], "y_m": c.goal_world[1], "cluster_cells": c.cluster_cells,
                     "path_m": c.path_cost_m}
                    for c in selection.candidates
                ],
            )
            result = {"status": selection.status, "message": selection.message, "goal": None}
            for candidate in selection.candidates:
                plan = plan_route(
                    self.grid, (self.pose.x_m, self.pose.y_m), candidate.goal_world,
                    footprint_radius_m=cfg.footprint_radius_m,
                    allow_unknown=False, unknown_clearance_m=cfg.unknown_clearance_m,
                )
                self._exploration["attempted"].append(list(candidate.goal_world))
                if plan.ok and plan.unknown_ratio == 0.0 and plan.length_m <= cfg.max_path_m:
                    self.goal = candidate.goal_world
                    self.plan = plan
                    self.approved = False
                    self.decision = "EXPLORATION_GOAL"
                    self._exploration.update(
                        current_goal={"x_m": candidate.goal_world[0], "y_m": candidate.goal_world[1],
                                      "cluster_cells": candidate.cluster_cells, "path_m": plan.length_m},
                        message=f"Keşif hedefi {len(self._exploration['attempted'])}: "
                                f"{plan.length_m:.2f} m, sınır {candidate.cluster_cells} hücre",
                    )
                    result.update(status="GOAL", goal=dict(self._exploration["current_goal"]),
                                  route_length_m=plan.length_m)
                    break
            else:
                if selection.status == "GOAL":
                    result.update(status="NO_REACHABLE",
                                  message="Aday sınır hedeflerinin hiçbirine bilinen serbest alandan rota yok")
            del self._exploration["attempted"][:-60]
            self._revision += 1
            return result

    def exploration_leg_finished(self, state: str, message: str) -> dict:
        with self._lock:
            if self._exploration["active"]:
                self._exploration["legs"] += 1
                self._exploration["message"] = f"Bacak {self._exploration['legs']}: {state} · {message}"[:200]
                self._exploration["current_goal"] = None
                self._revision += 1
            return self._exploration_status_locked()

    def _exploration_status_locked(self) -> dict:
        status = dict(self._exploration)
        status["attempted"] = [list(p) for p in self._exploration["attempted"][-30:]]
        status["candidates"] = list(self._exploration["candidates"])
        status["max_path_m"] = self.exploration_config.max_path_m
        return status

    def _global_slam_ready_locked(self) -> bool:
        return bool(self._archived_global_slam or (self.pose_graph.optimized and self.pose_graph.loop_count > 0))

    def _pose_graph_status_locked(self) -> dict:
        if self._archived_global_status is not None:
            return dict(self._archived_global_status)
        return self.pose_graph.status()

    def _mapping_status_locked(self) -> dict:
        return {
            "state": self.mapping_state,
            "label": self.mapping_label or None,
            "started_at": self.mapping_started_at,
            "finished_at": self.mapping_finished_at,
            "archive_id": self.mapping_archive_id,
            "saved_at": self.mapping_saved_at,
            "confirmed_cells": int(self.grid.confirmed_mask().sum()),
            "global_slam": self._global_slam_ready_locked(),
            "pose_graph": self._pose_graph_status_locked(),
        }

    @staticmethod
    def _route_signature(plan: PlanResult | None) -> tuple[tuple[float, float], ...]:
        if not plan or not plan.ok:
            return ()
        return tuple((round(x, 2), round(y, 2)) for x, y in plan.path_world)

    def _replan_locked(self, preserve_approval_if_same: bool = False) -> None:
        if self.goal is None:
            return
        old_signature = self._route_signature(self.plan)
        was_approved = self.approved
        if self._exploration["active"]:
            cfg = self.exploration_config
            self.plan = plan_route(
                self.grid, (self.pose.x_m, self.pose.y_m), self.goal,
                footprint_radius_m=cfg.footprint_radius_m,
                allow_unknown=False, unknown_clearance_m=cfg.unknown_clearance_m,
            )
        else:
            self.plan = plan_route(self.grid, (self.pose.x_m, self.pose.y_m), self.goal)
        same_route = old_signature == self._route_signature(self.plan)
        self.approved = bool(preserve_approval_if_same and was_approved and same_route)
        if not self.plan.ok:
            self.decision = self.plan.status
        elif self.approval_mode == "manual":
            self.decision = "APPROVED_FOR_EXECUTION" if self.approved else "WAITING_OPERATOR_APPROVAL"
        elif self.plan.unknown_ratio <= 0.35:
            self.approved = True
            self.decision = "AUTO_APPROVED_FOR_EXECUTION"
        else:
            self.decision = "AUTO_REVIEW_UNKNOWN_SPACE"

    def _plan_status_locked(self) -> dict:
        plan = self.plan
        return {
            "goal": None if self.goal is None else {"x_m": self.goal[0], "y_m": self.goal[1]},
            "route": [] if not plan else [[round(x, 3), round(y, 3)] for x, y in plan.path_world],
            "route_ok": bool(plan and plan.ok),
            "route_status": None if not plan else plan.status,
            "route_message": None if not plan else plan.message,
            "route_length_m": 0.0 if not plan else plan.length_m,
            "unknown_ratio": 1.0 if not plan else plan.unknown_ratio,
            "expanded_nodes": 0 if not plan else plan.expanded_nodes,
            "approval_mode": self.approval_mode,
            "approved": self.approved,
            "decision": self.decision,
            "execution_locked": self.EXECUTION_LOCKED,
        }

    @staticmethod
    def _age_s(timestamp_ns: int) -> float | None:
        if not timestamp_ns:
            return None
        return round(max(0.0, (time.monotonic_ns() - timestamp_ns) / 1e9), 3)

    def snapshot(self, include_grid: bool = True) -> dict:
        with self._lock:
            states = self.grid.states()
            observed = int(self.grid.observed.sum())
            occupied = int((states >= 100).sum())
            confirmed = self.grid.confirmed_mask()
            lidar_age_s = self._age_s(self.last_lidar_ns)
            map_age_s = self._age_s(self.last_map_update_ns)
            if self.mapping_state == "FROZEN":
                navigation_ready = bool(
                    self.last_match.accepted and self.pose.trusted
                    and lidar_age_s is not None and lidar_age_s < 1.0
                )
            else:
                navigation_ready = bool(
                    map_age_s is not None and map_age_s < 1.0 and self._rejected_matches < 3
                )
            result = {
                "type": "navigation",
                "schema": "apex.mapping.v2",
                "map_mode": "GLOBAL_SLAM" if self._global_slam_ready_locked() else ("LOCAL_ONLY" if not self.pose.trusted else "LOCAL_SLAM"),
                "pose": asdict(self.pose),
                "grid": {
                    "width": self.grid.config.width,
                    "height": self.grid.config.height,
                    "resolution_m": self.grid.config.resolution_m,
                    "origin_x_m": self.grid.origin_x_m,
                    "origin_y_m": self.grid.origin_y_m,
                    "scan_count": self.grid.scan_count,
                    "observed_cells": observed,
                    "occupied_cells": occupied,
                    "confirmed_cells": int(confirmed.sum()),
                },
                "sensors": {
                    "lidar": {"fresh": lidar_age_s is not None and lidar_age_s < 1.0, "age_s": lidar_age_s},
                    "imu": {
                        "valid": bool(self.last_imu and self.last_imu.valid),
                        "age_s": None if not self.last_imu else self._age_s(self.last_imu.timestamp_ns),
                        "roll_deg": None if not self.last_imu else self.last_imu.roll_deg,
                        "pitch_deg": None if not self.last_imu else self.last_imu.pitch_deg,
                        "yaw_deg": None if not self.last_imu else self.last_imu.yaw_deg,
                    },
                    "tof": {"valid": bool(self.last_tof and self.last_tof.valid), "distance_mm": None if not self.last_tof else self.last_tof.distance_mm, "age_s": None if not self.last_tof else self._age_s(self.last_tof.timestamp_ns)},
                    "camera": {"healthy": self.camera_healthy, "age_s": self._age_s(self.last_camera_ns)},
                },
                "local_slam": {
                    "state": "TRACKING" if self.last_match.accepted else self.last_match.reason,
                    "score": round(self.last_match.score, 3),
                    "in_bounds_ratio": round(self.last_match.in_bounds_ratio, 3),
                    "points_used": self.last_match.points_used,
                    "accepted_matches": self._accepted_matches,
                    "consecutive_rejections": self._rejected_matches,
                    "imu_yaw_sign": self._imu_yaw_sign,
                    "imu_sign_votes": self._imu_sign_votes,
                    "map_age_s": map_age_s,
                },
                "lidar_filter": self.outlier_filter.status(),
                "sparse_cloud": {
                    "sequence": self._latest_cloud_sequence,
                    "points": np.round(self._latest_cloud_xyz, 3).tolist(),
                    "provisional": True,
                    "frame": "map",
                    "color_source": "camera_snapshot_approximate",
                },
                "pose_graph": self._pose_graph_status_locked(),
                "mapping_session": self._mapping_status_locked(),
                "exploration": self._exploration_status_locked(),
                "fusion_readiness": {
                    "navigation_2d": navigation_ready,
                    "local_slam": self.pose.trusted,
                    "global_slam": self._global_slam_ready_locked(),
                    "sparse_3d": bool(self.last_imu and self.last_imu.valid and self.extrinsics_trusted),
                    "camera_semantic": bool(self.camera_healthy and self.camera_calibrated and self.extrinsics_trusted),
                    "blockers": [
                        label for blocked, label in (
                            (not self.pose.trusted, "GÜVENİLİR ODOMETRİ YOK"),
                            (not self._global_slam_ready_locked(), "DOĞRULANMIŞ GLOBAL LOOP CLOSURE YOK"),
                            (self.pose_graph.observation_overflow, "GLOBAL TARAMA TAMPONU DOLDU; LOKAL HARİTA KORUNDU"),
                            (not (self.last_imu and self.last_imu.valid), "IMU YOK/GEÇERSİZ"),
                            (not self.extrinsics_trusted, "SENSÖR DIŞ KALİBRASYONU PROVISIONAL"),
                            (not self.camera_calibrated, "KAMERA INTRINSICS KALİBRE DEĞİL"),
                        ) if blocked
                    ],
                },
                **self._plan_status_locked(),
            }
        if include_grid:
            # states/confirmed are fresh arrays: encode outside the engine lock
            # so route heartbeats and LiDAR ingestion are never held up by it.
            result["grid"]["encoding"] = "rle-v1"
            result["grid"]["cells_rle"] = rle_encode(states)
            result["grid"]["confirmed_rle"] = rle_encode(confirmed.astype(np.int8))
        return result
