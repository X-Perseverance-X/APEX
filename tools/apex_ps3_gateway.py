#!/usr/bin/env python3
"""Sony DualShock 3 -> local USB spine bridge, with fail-stop input handling.

Motion is opt-in. L1 is a deadman: motion only while L1 is held after it was
pressed during this connection, with the controller seen at rest first.
L1+Cross held two seconds requests STAND; the ESP never arms on a controller
packet alone. Any of these stops motion at once (JOY 0, then IDLE):

* L1 released, Cross, Circle or PS pressed;
* the controller disappears, a read fails, or the kernel reports dropped
  input (SYN_DROPPED);
* a burst of button changes (noise), or values outside the axis range;
* the controller's continuous motion-sensor stream (the link heartbeat)
  goes quiet;
* the bridge rejects a motion command.

After any of them the controller must be seen at rest (L1 and Cross up,
sticks centred) before input counts again. The state read when a device is
opened never produces button presses. SELECT+START does nothing to the
network. Devices and buttons are found by kernel name and evdev code, never by
/dev/input/js0 or joystick indices.

    apex_ps3_gateway.py              # normal service
    apex_ps3_gateway.py --dry-run    # read the controller, print decisions, send nothing
    APEX_PS3_TEST_MOVE_S=1.5 APEX_PS3_MAX_SPEED=0.10 apex_ps3_gateway.py
                                     # first test: one short, slow movement per L1 hold
"""

from __future__ import annotations

import argparse
import errno
import fcntl
import glob
import json
import math
import os
import re
import select
import struct
import time
import urllib.parse
import urllib.request
from collections import deque
from dataclasses import dataclass, field

BRIDGE = os.environ.get("APEX_SPINE_USB_URL", "http://127.0.0.1:8091")
HUD = os.environ.get("APEX_HUD_URL", "http://127.0.0.1:8080")
PERIOD = 0.1

# Linux input event codes (include/uapi/linux/input-event-codes.h).
EV_SYN, EV_KEY, EV_ABS = 0x00, 0x01, 0x03
SYN_REPORT, SYN_DROPPED = 0, 3
KEY = {
    "cross": 0x130, "circle": 0x131, "triangle": 0x133, "square": 0x134,  # BTN_SOUTH/EAST/NORTH/WEST
    "l1": 0x136, "r1": 0x137, "l2": 0x138, "r2": 0x139,  # BTN_TL/TR/TL2/TR2
    "select": 0x13A, "start": 0x13B, "ps": 0x13C, "l3": 0x13D, "r3": 0x13E,
    "up": 0x220, "down": 0x221, "left": 0x222, "right": 0x223,  # BTN_DPAD_*
}
AXIS = {"lx": 0x00, "ly": 0x01, "rx": 0x03, "ry": 0x04}  # ABS_X, ABS_Y, ABS_RX, ABS_RY
NAME = re.compile(r"PLAYSTATION\(R\)3|Sony.*Controller", re.IGNORECASE)

DEADZONE = 0.13
REST_S = 0.5  # controller seen at rest this long before input counts
NOISE_CHANGES, NOISE_WINDOW_S, NOISE_QUIET_S = 8, 1.0, 3.0
HEARTBEAT_S = float(os.environ.get("APEX_PS3_HEARTBEAT_S", "0.5"))
STAND_HOLD_S = 2.0
DEFAULT_SPEED = 0.18
MAX_SPEED = min(0.35, float(os.environ.get("APEX_PS3_MAX_SPEED", "0.35")))
TEST_MOVE_S = float(os.environ.get("APEX_PS3_TEST_MOVE_S", "0") or 0)


# --------------------------------------------------------------------- device
def _ioc(direction: int, kind: str, number: int, size: int) -> int:
    return (direction << 30) | (size << 16) | (ord(kind) << 8) | number


KEY_BYTES = 0x2FF // 8 + 1
EVIOCGKEY = _ioc(2, "E", 0x18, KEY_BYTES)
ABSINFO = struct.Struct("6i")  # value, minimum, maximum, fuzz, flat, resolution
EVENT = struct.Struct("llHHi")  # struct input_event with the native timeval


def EVIOCGABS(code: int) -> int:
    return _ioc(2, "E", 0x40 + code, ABSINFO.size)


def _bitmap(text: str, word_bits: int = struct.calcsize("L") * 8) -> set[int]:
    """Parse a sysfs capability bitmap: hex words of the kernel's unsigned long,
    most significant first (32-bit words on armhf, 64-bit on arm64)."""
    bits = set()
    for index, word in enumerate(reversed(text.split())):
        value = int(word, 16)
        for bit in range(word_bits):
            if value >> bit & 1:
                bits.add(index * word_bits + bit)
    return bits


def _read(path: str) -> str:
    with open(path) as handle:
        return handle.read().strip()


@dataclass(frozen=True)
class DeviceInfo:
    path: str
    name: str
    phys: str


def find_devices(root: str = "/sys/class/input") -> tuple[DeviceInfo | None, DeviceInfo | None]:
    """Return the controller's (button/stick device, motion-sensor device)."""
    main = motion = None
    for node in sorted(glob.glob(f"{root}/event*")):
        try:
            name = _read(f"{node}/device/name")
            phys = _read(f"{node}/device/phys")
        except OSError:
            continue
        if not NAME.search(name):
            continue
        info = DeviceInfo(f"/dev/input/{os.path.basename(node)}", name, phys)
        if "motion" in name.lower():
            motion = motion or info
            continue
        try:
            keys = _bitmap(_read(f"{node}/device/capabilities/key"))
            axes = _bitmap(_read(f"{node}/device/capabilities/abs"))
        except OSError:
            continue
        if {KEY["l1"], KEY["cross"]} <= keys and {AXIS["lx"], AXIS["ly"]} <= axes:
            main = main or info
    if main and motion and main.phys.split("/")[0] != motion.phys.split("/")[0]:
        motion = None  # a different controller's sensors are no heartbeat for this one
    return main, motion


@dataclass
class Axis:
    minimum: int
    maximum: int
    flat: int
    value: int

    def normal(self, raw: int | None = None) -> float:
        raw = self.value if raw is None else raw
        centre = (self.minimum + self.maximum) / 2
        half = max(1.0, (self.maximum - self.minimum) / 2)
        return max(-1.0, min(1.0, (raw - centre) / half))


class InputDevice:
    def __init__(self, path: str):
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)

    def keys(self) -> set[int]:
        buffer = bytearray(KEY_BYTES)
        fcntl.ioctl(self.fd, EVIOCGKEY, buffer)
        return {i * 8 + b for i, byte in enumerate(buffer) for b in range(8) if byte >> b & 1}

    def axis(self, code: int) -> Axis:
        buffer = bytearray(ABSINFO.size)
        fcntl.ioctl(self.fd, EVIOCGABS(code), buffer)
        value, minimum, maximum, _fuzz, flat, _res = ABSINFO.unpack(buffer)
        return Axis(minimum, maximum, flat, value)

    def read(self) -> list[tuple[int, int, int]]:
        try:
            data = os.read(self.fd, EVENT.size * 64)
        except BlockingIOError:
            return []
        if not data or len(data) % EVENT.size:
            raise OSError(errno.EIO, "short or empty evdev read")
        return [EVENT.unpack_from(data, i)[2:] for i in range(0, len(data), EVENT.size)]

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass


# ------------------------------------------------------------- bridge / HUD
def command(device: str, action: str, value: str = "", timeout: float = 0.35) -> dict:
    query = urllib.parse.urlencode({"device": device, "action": action, "value": value})
    try:
        with urllib.request.urlopen(f"{BRIDGE}/command?{query}", timeout=timeout) as response:
            return json.load(response)
    except Exception as exc:  # noqa: BLE001 - any bridge/HUD failure is a refusal
        return {"ok": False, "message": str(exc)}


def spine_state() -> str | None:
    try:
        with urllib.request.urlopen(f"{BRIDGE}/telemetry", timeout=0.25) as response:
            raw = json.load(response)
        if not raw.get("ok") or raw.get("spine_age_s", 99) > 0.3:
            return None
        return (raw.get("spine") or {}).get("spine_state")
    except Exception:  # noqa: BLE001 - unknown state blocks motion
        return None


def hud(path: str, payload: dict | None = None, timeout: float = 1.0) -> dict:
    try:
        body = None if payload is None else json.dumps(payload).encode()
        request = urllib.request.Request(
            HUD + path, data=body, headers={"Content-Type": "application/json"} if body else {}
        )
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return json.load(response)
    except Exception as exc:  # noqa: BLE001 - any bridge/HUD failure is a refusal
        return {"ok": False, "message": str(exc)}


def stop_exploration(call: callable, reason: str) -> None:
    """Operator intervention: ask the HUD to stop autonomous exploration (best effort)."""
    call("/api/navigation/explore", {"action": "stop", "reason": reason}, 0.3)


# --------------------------------------------------------------------- logic
def shaped(value: float) -> float:
    if abs(value) < DEADZONE:
        return 0.0
    value = math.copysign((abs(value) - DEADZONE) / (1 - DEADZONE), value)
    return value * abs(value)


@dataclass
class Gateway:
    """Controller state to bridge commands. All I/O goes through the callables."""

    send: callable
    state_of_spine: callable = spine_state
    hud_call: callable = hud
    log: callable = print
    keys: set[int] = field(default_factory=set)
    axes: dict[int, Axis] = field(default_factory=dict)
    speed: float = DEFAULT_SPEED

    def __post_init__(self):
        self.connected = False
        self.rest_since: float | None = None
        self.trusted = False  # input counts only after the controller was seen at rest
        self.l1_armed = False  # L1 pressed (an event, not the opening state) while trusted
        self.walking = False
        self.moving = False
        self.changes: deque[float] = deque()
        self.quiet_until = 0.0
        self.heartbeat_at: float | None = None
        self.expect_heartbeat = False
        self.stand_since: float | None = None
        self.stand_latched = False
        self.edges: set[int] = set()
        self.move_time = 0.0
        self.move_spent = False
        self.camera_pan = self.camera_tilt = 90.0
        self.last_camera = 0.0
        self.lidar_enabled = self.ai_enabled = False
        self.approval_mode = "manual"

    # -- inputs
    def attach(self, now: float, keys: set[int], axes: dict[int, Axis], heartbeat: bool) -> None:
        """A device was opened: its present state is a snapshot, never a press."""
        self.connected = True
        self.keys, self.axes = set(keys), dict(axes)
        self.expect_heartbeat = heartbeat
        self.heartbeat_at = now if heartbeat else None
        self._distrust(now, "controller attached")

    def detach(self, now: float, reason: str) -> None:
        self.connected = False
        self._stop(f"controller lost: {reason}")
        self.trusted = self.l1_armed = False
        self.keys.clear()

    def resync(self, now: float, keys: set[int], axes: dict[int, Axis]) -> None:
        self.keys, self.axes = set(keys), dict(axes)
        self._distrust(now, "kernel dropped input; state re-read")

    def heartbeat(self, now: float) -> None:
        self.heartbeat_at = now

    def event(self, now: float, kind: int, code: int, value: int) -> None:
        if kind == EV_KEY:
            down = value != 0
            if down != (code in self.keys):
                self.changes.append(now)
                if down:
                    self.keys.add(code)
                    if self.trusted:
                        self.edges.add(code)
                        if code == KEY["l1"]:
                            self.l1_armed = True
                            self.move_spent = False
                            self.move_time = 0.0
                else:
                    self.keys.discard(code)
                    if code == KEY["l1"]:
                        self.l1_armed = False
        elif kind == EV_ABS and code in self.axes:
            axis = self.axes[code]
            if not axis.minimum <= value <= axis.maximum:
                self._noise(now, f"axis {code} value {value} outside {axis.minimum}..{axis.maximum}")
                return
            axis.value = value

    # -- helpers
    def _distrust(self, now: float, reason: str) -> None:
        self._stop(reason)
        self.trusted = self.l1_armed = False
        self.rest_since = None
        self.edges.clear()
        self.log(f"[PS3] {reason}; waiting for the controller at rest")

    def _noise(self, now: float, reason: str) -> None:
        if now >= self.quiet_until:
            self.log(f"[PS3] noisy input ({reason}); motion inhibited")
        self.quiet_until = now + NOISE_QUIET_S
        self._distrust(now, "noisy input")

    def _stop(self, reason: str) -> None:
        if self.walking or self.moving:
            self.send("SPINE", "JOY", "0,0,0")
            self.send("SPINE", "MODE", "0")
            self.log(f"[PS3] stop: {reason}")
        self.walking = self.moving = False
        self.stand_since = None

    def _stick(self, name: str) -> float:
        axis = self.axes.get(AXIS[name])
        return 0.0 if axis is None else shaped(axis.normal())

    def _at_rest(self) -> bool:
        return (
            KEY["l1"] not in self.keys
            and KEY["cross"] not in self.keys
            and all(abs(self._stick(n)) == 0.0 for n in ("lx", "ly", "rx", "ry"))
        )

    # -- 10 Hz decision
    def tick(self, now: float) -> None:
        pressed, self.edges = self.edges, set()
        while self.changes and now - self.changes[0] > NOISE_WINDOW_S:
            self.changes.popleft()
        if len(self.changes) >= NOISE_CHANGES:
            self.changes.clear()
            self._noise(now, f"{NOISE_CHANGES}+ button changes in {NOISE_WINDOW_S:.0f} s")
            return
        if not self.connected:
            return
        if self.expect_heartbeat and (self.heartbeat_at is None or now - self.heartbeat_at > HEARTBEAT_S):
            if self.trusted or self.walking or self.moving:
                self._distrust(now, f"controller link heartbeat older than {HEARTBEAT_S:.1f} s")
            return
        if not self.trusted:
            if now < self.quiet_until or not self._at_rest():
                self.rest_since = None
                return
            self.rest_since = self.rest_since or now
            if now - self.rest_since >= REST_S:
                self.trusted = True
                self.log("[PS3] controller at rest; input trusted (hold L1 to drive)")
            return

        held = self.l1_armed and KEY["l1"] in self.keys
        cross = KEY["cross"] in self.keys
        if KEY["l1"] in pressed:
            # The operator takes over: autonomous exploration must stop.
            stop_exploration(self.hud_call, "PS3 L1")
        if KEY["ps"] in pressed or KEY["circle"] in pressed:
            self._stop("PS/Circle")
            stop_exploration(self.hud_call, "PS3 stop")
            self.stand_latched = True
            return
        self._buttons(now, pressed)
        state = self.state_of_spine()

        if held and cross and state == "DISARMED" and not self.moving:
            self.stand_since = self.stand_since or now
            if now - self.stand_since >= STAND_HOLD_S and not self.stand_latched:
                result = self.send("SPINE", "STAND")
                self.stand_latched = True
                self.log(f"[PS3] STAND: {result}")
        else:
            self.stand_since = None
            if not cross:
                self.stand_latched = False
        if cross:
            self._stop("Cross")
            return
        if not held or state not in {"STAND", "WALK"}:
            self._stop("L1 released" if not held else f"spine state {state}")
            return
        if self.move_spent:
            self._stop("test movement used; release L1")
            return
        x = self._stick("lx") * self.speed
        y = -self._stick("ly") * self.speed
        r = self._stick("rx") * self.speed
        if state == "STAND":
            if max(abs(x), abs(y), abs(r)) <= 0.02:
                return
            result = self.send("SPINE", "MODE", "1")
            if not result.get("ok"):
                self.log(f"[PS3] WALK refused: {result.get('message')}")
                self._distrust(now, "WALK refused")
                return
            self.walking = True
        if abs(y) > 0.02:  # keep a forward arc; pure yaw only with the left stick centred
            r = max(-abs(y) * 0.8, min(abs(y) * 0.8, r))
        result = self.send("SPINE", "JOY", f"{x:.3f},{y:.3f},{r:.3f}")
        if not result.get("ok"):
            self.log(f"[PS3] JOY refused: {result.get('message')}")
            self.moving = True  # make _stop send the zero command and IDLE
            self._distrust(now, "JOY refused")
            return
        self.moving = max(abs(x), abs(y), abs(r)) > 0.02
        if self.moving and TEST_MOVE_S > 0:
            self.move_time += PERIOD
            if self.move_time >= TEST_MOVE_S:
                self.move_spent = True
                self._stop(f"test movement limit {TEST_MOVE_S:.1f} s")

    def _buttons(self, now: float, pressed: set[int]) -> None:
        if KEY["select"] in self.keys and KEY["start"] in self.keys:
            if pressed & {KEY["select"], KEY["start"]}:
                self.log("[PS3] SELECT+START ignored (network is not changed from the controller)")
            return
        if KEY["triangle"] in pressed:
            result = self.hud_call(f"/lidar/motor?state={0 if self.lidar_enabled else 1}")
            if result.get("applied"):
                self.lidar_enabled = bool(result.get("enabled"))
        if KEY["square"] in pressed:
            result = self.hud_call(f"/ai_tracking?state={0 if self.ai_enabled else 1}")
            if "enabled" in result:
                self.ai_enabled = bool(result["enabled"])
        if KEY["r3"] in pressed:
            self.camera_pan = self.camera_tilt = 90.0
            self.send("CAM_GIMBAL", "CENTER")
        if KEY["l3"] in pressed and not self.moving:
            self.speed = 0.10 if self.speed > 0.12 else min(DEFAULT_SPEED, MAX_SPEED)
        if KEY["select"] in pressed:
            self.log(f"[PS3] state={self.state_of_spine()} speed={self.speed:.2f} "
                     f"lidar={self.lidar_enabled} ai={self.ai_enabled}")  # fmt: skip
        if KEY["start"] in pressed and not self.moving:
            target = "auto" if self.approval_mode == "manual" else "manual"
            if self.hud_call("/api/navigation/mode", {"mode": target}).get("ok"):
                self.approval_mode = target
        for name, step in (("left", -3.0), ("right", 3.0)):
            if KEY[name] in pressed:
                self.camera_pan = max(45.0, min(135.0, self.camera_pan + step))
                self.send("CAM_PAN", "SET", f"{self.camera_pan:.1f}")
        if KEY["up"] in pressed and not self.moving:
            self.speed = min(MAX_SPEED, self.speed + 0.01)
        if KEY["down"] in pressed and not self.moving:
            self.speed = max(0.08, self.speed - 0.01)
        self.speed = min(self.speed, MAX_SPEED)
        if now - self.last_camera >= 0.3:
            pan = int(KEY["r2"] in self.keys) - int(KEY["l2"] in self.keys)
            tilt = self._stick("ry")
            if pan:
                self.camera_pan = max(45.0, min(135.0, self.camera_pan + 2.0 * pan))
                self.send("CAM_PAN", "SET", f"{self.camera_pan:.1f}")
            if abs(tilt) > 0.05:
                self.camera_tilt = max(45.0, min(135.0, self.camera_tilt + 2.0 * tilt))
                self.send("CAM_TILT", "SET", f"{self.camera_tilt:.1f}")
            self.last_camera = now


# ---------------------------------------------------------------------- loop
def run(dry_run: bool = False) -> None:
    def send(device: str, action: str, value: str = "") -> dict:
        if dry_run:
            print(f"[PS3] would send {device} {action} {value}", flush=True)
            return {"ok": True}
        return command(device, action, value)

    def call_hud(path: str, payload: dict | None = None, timeout: float = 1.0) -> dict:
        if dry_run:
            print(f"[PS3] would call HUD {path} {payload or ''}", flush=True)
            return {"ok": False}
        return hud(path, payload, timeout)

    gateway = Gateway(send=send, hud_call=call_hud, log=lambda m: print(m, flush=True),
                      state_of_spine=(lambda: "STAND") if dry_run else spine_state)  # fmt: skip
    allow_no_heartbeat = os.environ.get("APEX_PS3_ALLOW_NO_HEARTBEAT") == "1"
    while True:
        main, motion = find_devices()
        if main is None:
            time.sleep(1.0)
            continue
        if motion is None and not allow_no_heartbeat:
            print("[PS3] controller found without its motion-sensor heartbeat; motion disabled", flush=True)
        devices: list[InputDevice] = []
        try:
            stick = InputDevice(main.path)
            devices.append(stick)
            sensor = InputDevice(motion.path) if motion else None
            if sensor:
                devices.append(sensor)
            axes = {code: stick.axis(code) for code in AXIS.values()}
            now = time.monotonic()
            gateway.attach(now, stick.keys(), axes, heartbeat=sensor is not None)
            if sensor is None and not allow_no_heartbeat:
                gateway.expect_heartbeat = True  # never satisfied: input stays untrusted
            print(f"[PS3] {main.name} at {main.path} ({main.phys}); heartbeat "
                  f"{motion.path if motion else 'none'}", flush=True)  # fmt: skip
            next_tick = now
            while True:
                timeout = max(0.0, next_tick - time.monotonic())
                readable, _, broken = select.select([d.fd for d in devices], [], [d.fd for d in devices], timeout)
                now = time.monotonic()
                if broken:
                    raise OSError(errno.EIO, "input device error")
                if sensor and sensor.fd in readable and sensor.read():
                    gateway.heartbeat(now)
                if stick.fd in readable:
                    for kind, code, value in stick.read():
                        if kind == EV_SYN and code == SYN_DROPPED:
                            gateway.resync(now, stick.keys(), {c: stick.axis(c) for c in AXIS.values()})
                        else:
                            gateway.event(now, kind, code, value)
                if now >= next_tick:
                    gateway.tick(now)
                    next_tick = now + PERIOD
        except OSError as exc:
            gateway.detach(time.monotonic(), str(exc))
        finally:
            for device in devices:
                device.close()
            time.sleep(0.5)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dry-run", action="store_true", help="read the controller and print decisions only")
    args = parser.parse_args()
    run(dry_run=args.dry_run)


if __name__ == "__main__":
    main()
