#!/usr/bin/env python3
"""Play a simulated stair sequence on META-1 through the local USB bridge.

Runs on the Pi, stdlib only. The sequence file (``apex-stair-sequence-1``,
written by ``robot_learning/tools/flight16_export.py``) holds, at 10 Hz, the
18 ESP command angles of every frame, the planned body pitch and a label.
Each frame is sent with ``LEG_LAB POSE`` (one command per leg whose target
changed); the ESP's MANUAL mode moves every joint with its own limiter
(24 deg/s, 60 deg/s^2), exactly as in the simulation.

Safety (the plan is open loop; these are the only feedback):

* preflight: bridge connected, telemetry and IMU fresh, outputs armed, STAND
  in IDLE mode, both PCA boards, valid config and home, firmware version,
  2S battery >= 7.2 V, level body, STAND height -100 mm, PS3 gateway stopped,
  first frame within 3 degrees of the STAND command angles;
* while playing, every frame: MANUAL mode, outputs armed, no failsafe,
  battery >= 6.8 V, roll within ``--guard-deg`` of the start and pitch within
  ``--guard-deg`` of the planned body pitch (the IMU's pitch sign is learnt on
  the first clearly pitched frames). Any failure STOPS sending: the ESP keeps
  holding the last pose (MANUAL mode has no timeout). The player never sends
  IDLE on the stairs, because IDLE walks the legs back to STAND;
* Ctrl+C stops the same way.

Usage on the Pi (robot in STAND, at the start mark):

    python3 apex_stair_sequence_player.py SEQUENCE.json --check      # preflight only
    python3 apex_stair_sequence_player.py SEQUENCE.json --dry-run    # no commands
    python3 apex_stair_sequence_player.py SEQUENCE.json --play       # asks to confirm
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode
from urllib.request import urlopen

BRIDGE = "http://127.0.0.1:8091"
FIRMWARE = "v57.38-box-narrow-com"
LEGS = ("RF", "RM", "RR", "LF", "LM", "LR")
MODE_IDLE, MODE_MANUAL = 0, 2
START_MIN_V = 7.2
RUN_MIN_V = 6.8  # owner's 2S limit


def get(path: str, timeout: float = 1.0) -> dict:
    try:
        with urlopen(f"{BRIDGE}/{path}", timeout=timeout) as response:
            return json.load(response)
    except HTTPError as error:
        with error:
            return json.load(error)


def command(device: str, action: str, value: str = "", timeout: float = 1.5) -> dict:
    query = {"device": device, "action": action}
    if value:
        query["value"] = value
    return get("command?" + urlencode(query), timeout=timeout)


def stand_angles() -> list[float]:
    """ESP command angles of STAND (firmware IK of the 150 mm / -100 mm footprint)."""
    a, b, l = 103.24, 168.41, 69.66
    dirs = ((-1, 1, 1),) * 3 + ((1, -1, -1),) * 3
    out = []
    for leg in range(6):
        coxa = 45.0 if leg in (0, 3) else (90.0 if leg in (1, 4) else 135.0)
        r = 150.0 - l
        c = math.hypot(100.0, r)
        femur = math.degrees(math.atan2(r, 100.0) + math.acos((a * a + c * c - b * b) / (2 * a * c)))
        tibia = 180.0 - math.degrees(math.acos((a * a + b * b - c * c) / (2 * a * b)))
        out += [90.0 + d * (g - 90.0) for d, g in zip(dirs[leg], (coxa, femur, tibia))]
    return out


def check_ready(data: dict, modes: set[int]) -> list[str]:
    problems = []
    spine = data.get("spine") or {}
    imu = data.get("imu") or {}
    if not data.get("connected"):
        problems.append("USB köprüsü ESP'ye bağlı değil")
    if (data.get("spine_age_s") or 9.0) > 0.5:
        problems.append("omurilik telemetrisi bayat")
    if (data.get("imu_age_s") or 9.0) > 0.3 or not imu.get("online"):
        problems.append("IMU bayat/çevrimdışı")
    if not spine.get("outputs_armed"):
        problems.append("servo çıkışları kapalı")
    if spine.get("mode") not in modes:
        problems.append(f"mod {spine.get('mode')} (beklenen {sorted(modes)})")
    if "FAIL" in str(spine.get("spine_state", "")).upper():
        problems.append(f"ESP güvenlik durumu: {spine.get('spine_state')}")
    if not (spine.get("pca_right_online") and spine.get("pca_left_online")):
        problems.append("PCA kartı çevrimdışı")
    if not spine.get("config_valid") or not spine.get("home_set"):
        problems.append("kalibrasyon/HOME geçersiz")
    if spine.get("firmware_version") != FIRMWARE:
        problems.append(f"firmware {spine.get('firmware_version')} (beklenen {FIRMWARE})")
    return problems


def battery(data: dict) -> float:
    return float((data.get("spine") or {}).get("battery_right_v") or 0.0)


def attitude(data: dict) -> tuple[float, float]:
    rpy = (data.get("imu") or {}).get("rpy_deg") or [0.0, 0.0, 0.0]
    return float(rpy[0]), float(rpy[1])


def preflight(seq: dict) -> list[str]:
    problems = []
    try:
        data = get("telemetry")
    except (URLError, OSError) as error:
        return [f"USB köprüsüne ulaşılamadı: {error}"]
    problems += check_ready(data, {MODE_IDLE})
    if seq.get("_use_contacts", True):
        problem = contacts_problem(data)
        if problem:
            problems.append(f"STAND'de {problem} (switch kabloları/bağlantı?)")
    spine = data.get("spine") or {}
    if spine.get("spine_state") != "STAND":
        problems.append(f"omurilik durumu {spine.get('spine_state')} (STAND olmalı)")
    if battery(data) < START_MIN_V:
        problems.append(f"pil {battery(data):.2f} V < {START_MIN_V} V")
    roll, pitch = attitude(data)
    if max(abs(roll), abs(pitch)) > 4.0:
        problems.append(f"gövde düz değil (roll {roll:+.1f}, pitch {pitch:+.1f})")
    params = command("SPINE", "PARAMS")
    if not str(params.get("message", "")).startswith("PARAMS_-100.0_"):
        problems.append(f"STAND yüksekliği -100 mm değil: {params.get('message')}")
    for unit in ("apex-ps3-gateway", "apex-command-center"):
        try:
            active = subprocess.run(["systemctl", "is-active", unit], capture_output=True,
                                    text=True, timeout=5).stdout.strip() == "active"  # fmt: skip
        except (OSError, subprocess.SubprocessError):
            active = False
        if active:
            problems.append(f"{unit} çalışıyor; başka bir komut kaynağı olmasın "
                            f"(sudo systemctl stop {unit})")  # fmt: skip
    first = seq["frames"][0][0]
    worst = max(abs(x - y) for x, y in zip(first, stand_angles()))
    if worst > 3.0:
        problems.append(f"sekansın ilk karesi STAND'den {worst:.1f}° farklı")
    if seq.get("firmware") != FIRMWARE:
        problems.append(f"sekans {seq.get('firmware')} için üretilmiş")
    if seq.get("robot_model") not in ROBOT_MODELS:
        problems.append("sekans eski simülasyon modeliyle (switch'li silikon ayaklardan önceki ayak) "
                        "üretilmiş; bacak boyu farklı, çalıştırma")  # fmt: skip
    return problems


def contacts_problem(data: dict) -> str | None:
    """None when all six foot switches report contact, else what is wrong."""
    foot = data.get("foot")
    age = data.get("foot_age_s")
    if not foot or age is None or age > 0.5:
        return "ayak switch verisi gelmiyor (@FOOT1)"
    off = [LEGS[i] for i, on in enumerate(foot.get("contacts", [])) if not on]
    return f"ayak teması yok: {', '.join(off)}" if off else None


class SwitchGuard:
    """Same rule as the simulation's ``flight_sequence.SwitchGuard``.

    A leg that lifts (``NN LEG adım|kaldır``) must close its switch at least
    once after it lands; when a body shift (``gövde``) ends, and at the end,
    every leg standing on the stairs must have done so, else the player stops.
    """

    def __init__(self):
        self.seen = [True] * 6

    def step(self, label, contacts, first, ends, last):
        parts = label.split()
        leg = LEGS.index(parts[1]) if len(parts) > 2 and parts[1] in LEGS else -1
        if first and leg >= 0 and parts[2] in ("adım", "kaldır"):
            self.seen[leg] = False
        self.seen = [s or bool(c) for s, c in zip(self.seen, contacts)]
        if not (ends and ("gövde" in label or last)):
            return []
        lifted = leg if label.endswith("gövde-2") else -1
        return [LEGS[k] for k in range(6) if k != lifted and not self.seen[k]]


def wait_contacts(guard, label, first, last, timeout: float = 0.8) -> None:
    """At the end of a body shift: wait briefly for any sole still missing."""
    end = time.monotonic() + timeout
    while True:
        data = get("telemetry", timeout=0.5)
        problem = contacts_problem(data)
        if problem and "gelmiyor" in problem:
            off = None
        else:
            off = guard.step(label, (data.get("foot") or {}).get("contacts", [False] * 6), first, True, last)
        if off == []:
            return
        if time.monotonic() > end:
            raise RuntimeError(problem if off is None else f"ayak teması yok: {', '.join(off)}")
        time.sleep(0.05)


# Simulation robot models whose sequences may run on the robot. 2026-12-03:
# switch feet (Ø32 silicone caps 61 mm past the tibia tip hole), curved
# femur/tibia. Earlier sequences (bare CAD tip, 18 mm balls) had shorter legs.
ROBOT_MODELS = ("meta1-switchfoot-bowedlinks-2026-12-03",)


def send_frame(pool, angles, last):
    """POSE for every leg whose target moved; returns the legs sent, raises on refusal."""
    jobs = []
    for leg in range(6):
        target = angles[3 * leg : 3 * leg + 3]
        if last is not None and max(abs(x - y) for x, y in zip(target, last[3 * leg : 3 * leg + 3])) < 0.05:
            continue
        value = f"{leg}," + ",".join(f"{v:.2f}" for v in target)
        jobs.append((leg, pool.submit(command, "LEG_LAB", "POSE", value)))
    for leg, job in jobs:
        result = job.result()
        if not result.get("ok"):
            raise RuntimeError(f"{LEGS[leg]} POSE reddedildi: {result.get('message')}")
    return len(jobs)


def play(seq: dict, *, dry_run: bool, guard_deg: float, start_frame: int, use_contacts: bool,
         fast: bool = False, contacts_stop: bool = True):
    frames, labels = seq["frames"], seq["labels"]
    rate = float(seq.get("rate_hz", 10))
    roll0 = pitch0 = 0.0
    if not dry_run:
        roll0, pitch0 = attitude(get("telemetry"))
    sign = None  # IMU pitch sign relative to the planned (nose-up positive) pitch
    last = None
    sent = 0
    t0 = time.monotonic()
    label = None
    guard = SwitchGuard()
    with ThreadPoolExecutor(max_workers=6) as pool:
        for i in range(start_frame, len(frames)):
            angles, planned_pitch, label_index = frames[i]
            first = labels[label_index] != label
            if labels[label_index] != label:
                label = labels[label_index]
                print(f"[{i:5d}/{len(frames)}] {time.monotonic() - t0:7.1f}s  {label}", flush=True)
            last_of_label = i + 1 == len(frames) or labels[frames[i + 1][2]] != label
            if not dry_run:
                sent += send_frame(pool, angles, last)
                last = angles
                data = get("telemetry", timeout=0.5)
                problems = check_ready(data, {MODE_MANUAL})
                if battery(data) < RUN_MIN_V:
                    problems.append(f"pil {battery(data):.2f} V < {RUN_MIN_V} V")
                roll, pitch = attitude(data)
                d_roll, d_pitch = roll - roll0, pitch - pitch0
                if sign is None and abs(planned_pitch) >= 6.0 and abs(d_pitch) >= 3.0:
                    sign = 1.0 if d_pitch * planned_pitch > 0 else -1.0
                    print(f"  IMU pitch işareti öğrenildi: {sign:+.0f}", flush=True)
                if sign is None:
                    pitch_err = min(abs(d_pitch - planned_pitch), abs(d_pitch + planned_pitch))
                else:
                    pitch_err = abs(d_pitch - sign * planned_pitch)
                if abs(d_roll) > guard_deg or pitch_err > guard_deg:
                    problems.append(
                        f"eğim: roll {d_roll:+.1f}°, pitch farkı {pitch_err:.1f}° (sınır {guard_deg}°)"
                    )
                if problems:
                    raise RuntimeError(f"kare {i} ({label}): " + "; ".join(problems))
                if use_contacts:
                    problem = contacts_problem(data)
                    if problem and "gelmiyor" in problem:
                        raise RuntimeError(f"kare {i} ({label}): {problem}")
                    contacts = (data.get("foot") or {}).get("contacts", [False] * 6)
                    if last_of_label and ("gövde" in label or i + 1 == len(frames)):
                        if guard.step(label, contacts, first, True, i + 1 == len(frames)):
                            try:
                                wait_contacts(guard, label, False, i + 1 == len(frames))
                            except RuntimeError as error:
                                if contacts_stop:
                                    raise RuntimeError(f"kare {i} ({label}): {error}") from None
                                # Simulation 2026-12-03: a lightly loaded sole often stays
                                # below the switch force while standing on its tread, so by
                                # default this is reported, not a stop (--contacts-stop).
                                print(f"  UYARI kare {i} ({label}): {error}", flush=True)
                    else:
                        guard.step(label, contacts, first, False, False)
            if fast:
                continue
            target_time = t0 + (i - start_frame + 1) / rate
            time.sleep(max(0.0, target_time - time.monotonic()))
    return sent


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("sequence")
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true", help="preflight only")
    mode.add_argument("--dry-run", action="store_true", help="walk the frames without sending")
    mode.add_argument("--play", action="store_true", help="move the robot (asks to confirm)")
    p.add_argument("--guard-deg", type=float, default=12.0)
    p.add_argument("--start-frame", type=int, default=0, help="resume only from where it stopped")
    p.add_argument("--yes", action="store_true", help="skip the typed confirmation")
    p.add_argument("--fast", action="store_true", help="dry run without waiting (self-check)")
    p.add_argument("--com-cm", type=float, help="measured centre-of-mass offset ahead of the body centre, cm")
    p.add_argument("--no-contacts", action="store_true",
                   help="do not read the foot switches at all (STAND preflight included)")
    p.add_argument("--contacts-stop", action="store_true",
                   help="stop when a landed sole has not closed its switch by the end of the next "
                        "body shift (default: print a warning; see docs/STAIRS_FLIGHT16_2026-12-03.md)")
    a = p.parse_args()
    a.use_contacts = not a.no_contacts
    with open(a.sequence, encoding="utf-8") as handle:
        seq = json.load(handle)
    if seq.get("format") != "apex-stair-sequence-1":
        print("bilinmeyen sekans biçimi", file=sys.stderr)
        return 2
    report = seq.get("report", {})
    print(f"sekans: {seq['variant']} · {report.get('frames')} kare · {report.get('duration_min')} dk · "
          f"{seq.get('start_note', '')}")  # fmt: skip
    com_range = seq.get("com_range_m")
    if com_range:
        lo, hi = (100 * v for v in com_range)
        print(f"sekans, kütle merkezi gövde ortasının {lo:.0f}–{hi:.0f} cm önündeyken eğitildi")
        if a.com_cm is not None and not lo - 0.25 <= a.com_cm <= hi + 0.25:
            print(f"ölçülen kütle merkezi {a.com_cm:.1f} cm bu aralıkta değil — başlatılmadı.")
            return 1
        if a.com_cm is None and a.play:
            print("uyarı: --com-cm verilmedi (süpürge sapı testiyle ölç, README'ye bak)")
    if a.dry_run:
        play(seq, dry_run=True, guard_deg=a.guard_deg, start_frame=a.start_frame,
             use_contacts=False, fast=a.fast)  # fmt: skip
        print("DRY-RUN tamam (komut gönderilmedi)")
        return 0
    seq["_use_contacts"] = a.use_contacts
    problems = preflight(seq) if a.start_frame == 0 else []
    for problem in problems:
        print(f"ÖN KONTROL: {problem}")
    if problems:
        print("ÖN KONTROL BAŞARISIZ — robot hareket ettirilmedi.")
        return 1
    print("ön kontrol tamam")
    if a.check:
        return 0
    if not a.yes:
        word = "YUKARI" if "up" in seq["variant"] else "ASAGI"
        answer = input(f"Robot başlangıç işaretinde ve yanında biri var mı? Başlatmak için {word} yaz: ")
        if answer.strip().upper() != word:
            print("iptal")
            return 1
    try:
        sent = play(seq, dry_run=False, guard_deg=a.guard_deg, start_frame=a.start_frame,
                    use_contacts=a.use_contacts, contacts_stop=a.contacts_stop)  # fmt: skip
    except (RuntimeError, KeyboardInterrupt, URLError, OSError) as error:
        print(f"\nDURDURULDU: {error}")
        print("ESP son pozu tutuyor (MANUAL). Robotu elle destekle; merdivendeyken IDLE/STAND GÖNDERME.")
        return 3
    print(f"SEKANS TAMAM ({sent} POSE komutu). Robot son STAND pozunda, MANUAL modda bekliyor.")
    data = get("telemetry")
    roll, pitch = attitude(data)
    if max(abs(roll), abs(pitch)) < 4.0:
        result = command("SPINE", "MODE", "0")
        print(f"Düz zeminde: IDLE/STAND'e dönüldü ({result.get('message')}).")
    else:
        print("Gövde düz değil; MANUAL'de bırakıldı.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
