"""Fail-stop behaviour of the PS3 gateway, without a controller or a robot."""

import importlib.util
import os
import pathlib
import sys

import pytest

# APEX_ROOT lets the robot test its installed copy from a separate stage dir.
ROOT = pathlib.Path(os.environ.get("APEX_ROOT") or pathlib.Path(__file__).resolve().parents[1])
spec = importlib.util.spec_from_file_location("apex_ps3_gateway", ROOT / "tools" / "apex_ps3_gateway.py")
gw = importlib.util.module_from_spec(spec)
sys.modules["apex_ps3_gateway"] = gw
spec.loader.exec_module(gw)

K, A = gw.KEY, gw.AXIS


def axes(**raw):
    values = {"lx": 128, "ly": 128, "rx": 128, "ry": 128} | raw
    return {A[name]: gw.Axis(0, 255, 15, value) for name, value in values.items()}


class Rig:
    """A gateway with a fake clock, bridge, HUD and spine state."""

    def __init__(self, keys=(), spine="STAND", heartbeat=True, **raw):
        self.sent, self.hud, self.now = [], [], 100.0
        self.spine = spine
        self.g = gw.Gateway(
            send=self._send,
            state_of_spine=lambda: self.spine,
            hud_call=lambda path, payload=None, timeout=1.0: self.hud.append((path, payload)) or {"ok": False},
            log=lambda message: None,
        )
        self.g.attach(self.now, set(keys), axes(**raw), heartbeat=heartbeat)

    def _send(self, device, action, value=""):
        self.sent.append((action, value))
        if action == "MODE" and value == "1":
            self.spine = "WALK"
        if action == "MODE" and value == "0":
            self.spine = "STAND"
        return {"ok": True}

    def run(self, seconds, heartbeat=True):
        for _ in range(round(seconds / gw.PERIOD)):
            self.now += gw.PERIOD
            if heartbeat:
                self.g.heartbeat(self.now)
            self.g.tick(self.now)

    def key(self, name, down):
        self.g.event(self.now, gw.EV_KEY, K[name], int(down))

    def stick(self, name, raw):
        self.g.event(self.now, gw.EV_ABS, A[name], raw)

    def drive(self):
        """Controller at rest long enough, then L1 pressed and the left stick forward."""
        self.run(1.0)
        self.key("l1", True)
        self.stick("ly", 0)
        self.run(0.5)

    def motion(self):
        return [s for s in self.sent if s[0] == "JOY" and s[1] != "0.000,0.000,0.000" and s[1] != "0,0,0"]


def test_state_read_at_connection_never_moves_the_robot():
    rig = Rig(keys={K["l1"]}, ly=0)  # L1 held and stick pushed while the device opens
    rig.run(3.0)
    assert rig.sent == []
    rig.stick("ly", 128)
    rig.key("l1", False)
    rig.run(1.0)
    rig.key("l1", True)
    rig.stick("ly", 0)
    rig.run(0.5)
    assert rig.motion(), "after rest and a fresh L1 press the stick drives"


def test_releasing_l1_stops_at_once():
    rig = Rig()
    rig.drive()
    assert rig.spine == "WALK" and rig.motion()
    rig.sent.clear()
    rig.key("l1", False)
    rig.run(0.1)
    assert rig.sent[:2] == [("JOY", "0,0,0"), ("MODE", "0")]


def test_lost_controller_and_dropped_input_stop_motion():
    rig = Rig()
    rig.drive()
    rig.sent.clear()
    rig.g.detach(rig.now, "ENODEV")
    assert rig.sent == [("JOY", "0,0,0"), ("MODE", "0")]

    rig = Rig()
    rig.drive()
    rig.sent.clear()
    rig.g.resync(rig.now, {K["l1"]}, axes(ly=0))  # SYN_DROPPED: state re-read
    rig.run(2.0)
    assert rig.sent[:2] == [("JOY", "0,0,0"), ("MODE", "0")] and not rig.motion()


def test_silent_heartbeat_stops_motion():
    rig = Rig()
    rig.drive()
    rig.sent.clear()
    rig.run(1.0, heartbeat=False)
    stop = rig.sent.index(("JOY", "0,0,0"))
    assert rig.sent[stop + 1] == ("MODE", "0")
    assert stop <= round(gw.HEARTBEAT_S / gw.PERIOD)  # at most the heartbeat window of commands
    assert all(s[0] != "JOY" or s[1] == "0,0,0" for s in rig.sent[stop:])


def test_button_noise_stops_and_needs_quiet_rest():
    rig = Rig()
    rig.drive()
    rig.sent.clear()
    for i in range(10):
        rig.key("square", i % 2 == 0)
    rig.run(0.1)
    assert rig.sent[:2] == [("JOY", "0,0,0"), ("MODE", "0")]
    rig.key("l1", False)
    rig.stick("ly", 128)
    rig.run(1.0)
    rig.key("l1", True)
    rig.stick("ly", 0)
    rig.run(1.0)
    assert not rig.motion(), "noise keeps input untrusted for the quiet period"
    rig.key("l1", False)
    rig.stick("ly", 128)
    rig.run(4.0)
    rig.key("l1", True)
    rig.stick("ly", 0)
    rig.run(0.5)
    assert rig.motion()


def test_out_of_range_axis_counts_as_corrupt_input():
    rig = Rig()
    rig.drive()
    rig.sent.clear()
    rig.stick("ly", 400)
    rig.run(0.1)
    assert rig.sent[:2] == [("JOY", "0,0,0"), ("MODE", "0")]


def test_select_start_never_touches_the_network():
    rig = Rig()
    rig.run(1.0)
    rig.key("select", True)
    rig.key("start", True)
    rig.run(5.0)
    assert rig.sent == [] and rig.hud == []
    assert not hasattr(gw, "network_toggle")


def test_triggers_and_right_stick_y_do_not_turn_the_robot():
    rig = Rig()
    rig.run(1.0)
    rig.key("l1", True)
    rig.key("l2", True)  # trigger buttons only pan the camera
    rig.stick("ry", 0)
    rig.stick("ly", 0)
    rig.run(0.5)
    joy = [s for s in rig.sent if s[0] == "JOY"]
    assert joy and all(float(v.split(",")[2]) == 0.0 for _, v in joy)


def test_cross_and_circle_stop_and_l1_press_stops_exploration():
    rig = Rig()
    rig.drive()
    assert ("/api/navigation/explore", {"action": "stop", "reason": "PS3 L1"}) in rig.hud
    rig.sent.clear()
    rig.key("cross", True)
    rig.run(0.1)
    assert rig.sent[:2] == [("JOY", "0,0,0"), ("MODE", "0")]


def test_first_test_limits_one_short_movement_per_l1_hold(monkeypatch):
    monkeypatch.setattr(gw, "TEST_MOVE_S", 1.0)
    rig = Rig()
    rig.drive()
    rig.run(3.0)
    moving = rig.motion()
    assert 9 <= len(moving) <= 12  # about one second of non-zero commands
    assert rig.sent[-2:] == [("JOY", "0,0,0"), ("MODE", "0")] or rig.spine == "STAND"


def test_capability_bitmap_word_size():
    assert gw._bitmap("1 0", word_bits=32) == {32}
    assert gw._bitmap("1 0", word_bits=64) == {64}
    keys = gw._bitmap("7fdb000000000000 0 0 0 0", word_bits=64)
    assert {K["cross"], K["l1"]} <= keys


def test_device_discovery_by_name_and_capabilities(tmp_path):
    def node(name, label, phys, keys, abs_):
        d = tmp_path / name / "device"
        (d / "capabilities").mkdir(parents=True)
        (d / "name").write_text(label + "\n")
        (d / "phys").write_text(phys + "\n")
        (d / "capabilities" / "key").write_text(keys + "\n")
        (d / "capabilities" / "abs").write_text(abs_ + "\n")

    keybits = 0
    for code in (K["l1"], K["cross"]):
        keybits |= 1 << (code - 256)
    node("event3", "Sony PLAYSTATION(R)3 Controller", "aa:bb", f"{keybits:x} 0 0 0 0", "3f")
    node("event4", "Sony PLAYSTATION(R)3 Controller Motion Sensors", "aa:bb", "0", "7")
    node("event1", "Logitech Keyboard", "usb-1", "ffff", "0")
    main, motion = gw.find_devices(str(tmp_path))
    assert main.path.endswith("event3") and motion.path.endswith("event4")


@pytest.mark.parametrize("raw,expected", [(128, 0.0), (140, 0.0), (255, 1.0), (0, -1.0)])
def test_stick_normalisation_uses_the_axis_range(raw, expected):
    value = gw.shaped(gw.Axis(0, 255, 15, raw).normal())
    assert value == pytest.approx(expected, abs=0.02)
