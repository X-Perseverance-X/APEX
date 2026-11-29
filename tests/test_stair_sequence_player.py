"""The stair player against a fake USB bridge: preflight, POSE stream, guard stop."""

import importlib.util
import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("player", ROOT / "tools" / "apex_stair_sequence_player.py")
player = importlib.util.module_from_spec(spec)
spec.loader.exec_module(player)


class FakeRobot:
    def __init__(self):
        self.mode = 0
        self.state = "STAND"
        self.battery = 8.0
        self.pitch = 0.0
        self.pitch_after_pose = None  # body attitude once the legs start moving
        self.poses = []
        self.lock = threading.Lock()

    def telemetry(self):
        return {
            "connected": True, "spine_age_s": 0.05, "imu_age_s": 0.02,
            "imu": {"online": True, "rpy_deg": [0.0, self.pitch, 0.0]},
            "spine": {"outputs_armed": True, "mode": self.mode, "pca_right_online": True,
                      "pca_left_online": True, "config_valid": True, "home_set": True,
                      "firmware_version": player.FIRMWARE, "spine_state": self.state,
                      "battery_right_v": self.battery},
        }

    def command(self, device, action, value):
        with self.lock:
            if device == "SPINE" and action == "PARAMS":
                return {"ok": True, "message": "PARAMS_-100.0_60.0_40.0_1.0"}
            if device == "LEG_LAB" and action == "POSE":
                self.poses.append(value)
                self.mode = 2
                if self.pitch_after_pose is not None:
                    self.pitch = self.pitch_after_pose
                return {"ok": True, "message": "LEG_LAB_POSE"}
            if device == "SPINE" and action == "MODE":
                self.mode = 0
                return {"ok": True, "message": "IDLE_READY"}
        return {"ok": False, "message": "command not allowed"}


@pytest.fixture
def robot(monkeypatch):
    fake = FakeRobot()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            url = urlparse(self.path)
            if url.path == "/command":
                q = {k: v[0] for k, v in parse_qs(url.query).items()}
                body = fake.command(q.get("device"), q.get("action"), q.get("value", ""))
            else:
                body = fake.telemetry()
            data = json.dumps(body).encode()
            self.send_response(200 if body.get("ok", True) else 409)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    monkeypatch.setattr(player, "BRIDGE", f"http://127.0.0.1:{server.server_port}")
    yield fake
    server.shutdown()


def sequence(n=12, pitch_deg=0.0):
    stand = player.stand_angles()
    frames = []
    for i in range(n):
        angles = list(stand)
        angles[1] += 0.5 * i  # RF femur moves
        frames.append([angles, pitch_deg, 0 if i < n // 2 else 1])
    return {"format": "apex-stair-sequence-1", "firmware": player.FIRMWARE, "rate_hz": 10,
            "variant": "up", "labels": ["start", "01 RF adım"], "frames": frames,
            "com_range_m": [0.0, 0.05], "report": {"frames": n, "duration_min": 0.0},
            "robot_model": player.ROBOT_MODELS[0]}


def test_stand_angles_match_firmware_ik():
    stand = player.stand_angles()
    assert stand[0] == pytest.approx(135.0) and stand[3] == pytest.approx(90.0)
    assert stand[9] == pytest.approx(45.0)
    # Mirror symmetry of the joint directions.
    assert stand[1] + stand[10] == pytest.approx(180.0)


def test_preflight_ok_and_refusals(robot):
    seq = sequence()
    assert player.preflight(seq) == []
    robot.battery = 7.0
    assert any("pil" in p for p in player.preflight(seq))
    robot.battery, robot.state = 8.0, "WALK"
    assert any("STAND" in p for p in player.preflight(seq))
    robot.state = "STAND"
    old = dict(seq)
    old.pop("robot_model")  # the 2026-11-29 ball-foot sequences
    assert any("eski simülasyon" in p for p in player.preflight(old))


def test_play_streams_changed_legs_only(robot):
    seq = sequence()
    sent = player.play(seq, dry_run=False, guard_deg=12.0, start_frame=0, use_contacts=False)
    # Frame 0 sends all six legs, later frames only RF (leg 0).
    assert sent == 6 + len(seq["frames"]) - 1
    assert all(p.startswith("0,") for p in robot.poses[6:])


def test_guard_stops_on_tilt(robot):
    seq = sequence(n=30)
    robot.pitch_after_pose = 20.0  # body pitches far from the planned 0 deg
    with pytest.raises(RuntimeError, match="eğim"):
        player.play(seq, dry_run=False, guard_deg=12.0, start_frame=0, use_contacts=False)


def test_low_battery_stops(robot):
    seq = sequence(n=30)
    robot.battery = 6.7
    with pytest.raises(RuntimeError, match="pil"):
        player.play(seq, dry_run=False, guard_deg=12.0, start_frame=0, use_contacts=False)


def test_pitch_sign_learning(robot, capsys):
    seq = sequence(n=12, pitch_deg=10.0)
    robot.pitch_after_pose = -10.0  # IMU reports nose-up as negative
    player.play(seq, dry_run=False, guard_deg=12.0, start_frame=0, use_contacts=False)
    assert "işareti öğrenildi: -1" in capsys.readouterr().out
    assert math.isfinite(robot.pitch)
