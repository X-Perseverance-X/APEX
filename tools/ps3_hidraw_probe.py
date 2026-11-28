#!/usr/bin/env python3
"""Locate where PS3 phantom inputs come from (no motion, gateway untouched).

    sudo python3 ps3_hidraw_probe.py [--seconds 20] [--evtest /tmp/ps3cap-bt-*/idle.txt]

1. Identifies the controller (HID id, driver, Bluetooth name) - clones differ.
2. Reads the raw HID reports from /dev/hidrawN while the controller lies
   untouched and counts, per report byte, how often it changed:
     bytes 2-4   digital button bits (select/start/PS... and L1/X/...)
     bytes 6-9   sticks LX LY RX RY
     bytes 14-25 analog pressure of d-pad, L2 R2 L1 R1, triangle circle cross square
   If the digital bits flip in the RAW report the controller (or radio) sends
   them; if they are stable here but evtest shows presses, the kernel mapping
   is at fault and a hidraw-based reader could fix it in software.
3. With --evtest, measures phantom press durations from an evtest capture.
"""

from __future__ import annotations

import argparse
import glob
import os
import re
import select
import statistics
import subprocess
import time

BUTTON_BITS = {
    2: ["select", "L3", "R3", "start", "up", "right", "down", "left"],
    3: ["L2", "R2", "L1", "R1", "triangle", "circle", "cross", "square"],
    4: ["PS", "-", "-", "-", "-", "-", "-", "-"],
}
BYTE_NAMES = {6: "LX", 7: "LY", 8: "RX", 9: "RY"}
BYTE_NAMES.update({14 + i: f"p_{n}" for i, n in enumerate(
    ["up", "right", "down", "left", "L2", "R2", "L1", "R1", "triangle", "circle", "cross", "square"])})


def read(path: str) -> str:
    try:
        with open(path, encoding="utf-8", errors="replace") as handle:
            return handle.read().strip()
    except OSError:
        return ""


def find_hidraw() -> list[tuple[str, dict]]:
    found = []
    for node in sorted(glob.glob("/sys/class/hidraw/hidraw*")):
        uevent = dict(line.split("=", 1) for line in read(f"{node}/device/uevent").splitlines() if "=" in line)
        if re.search(r"PLAYSTATION|Sony|Shanwan|PS3", uevent.get("HID_NAME", ""), re.I):
            found.append(("/dev/" + os.path.basename(node), uevent))
    return found


def identify(found) -> None:
    for dev, uevent in found:
        print(f"hidraw: {dev} name={uevent.get('HID_NAME')} id={uevent.get('HID_ID')} "
              f"driver={uevent.get('DRIVER')} phys={uevent.get('HID_PHYS')} uniq={uevent.get('HID_UNIQ')}")
        mac = uevent.get("HID_UNIQ", "")
        if re.fullmatch(r"([0-9a-f]{2}:){5}[0-9a-f]{2}", mac, re.I):
            try:
                info = subprocess.run(["bluetoothctl", "info", mac], capture_output=True, text=True, timeout=5).stdout
                keep = [ln.strip() for ln in info.splitlines() if re.match(r"\s*(Name|Alias|Modalias|Connected|RSSI)", ln)]
                print("  bt: " + " | ".join(keep))
            except (OSError, subprocess.TimeoutExpired):
                pass
    try:
        dmesg = subprocess.run(["dmesg"], capture_output=True, text=True, timeout=5).stdout.splitlines()
        lines = [ln for ln in dmesg if re.search(r"sony|sixaxis|PLAYSTATION|shanwan", ln, re.I)][-6:]
        for ln in lines:
            print("  dmesg: " + ln[:160])
    except (OSError, subprocess.TimeoutExpired):
        pass


def capture(dev: str, seconds: float) -> None:
    fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
    reports, prev, changes, mins, maxs = 0, None, {}, {}, {}
    bit_flips: dict[tuple[int, int], int] = {}
    sizes = set()
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            readable, _, _ = select.select([fd], [], [], 0.2)
            if not readable:
                continue
            try:
                data = os.read(fd, 128)
            except BlockingIOError:
                continue
            if not data:
                continue
            reports += 1
            sizes.add((len(data), data[0]))
            for i, b in enumerate(data):
                mins[i] = min(mins.get(i, 255), b)
                maxs[i] = max(maxs.get(i, 0), b)
            if prev is not None and len(prev) == len(data):
                for i, (a, b) in enumerate(zip(prev, data)):
                    if a != b:
                        changes[i] = changes.get(i, 0) + 1
                        if i in BUTTON_BITS:
                            for bit in range(8):
                                if (a ^ b) >> bit & 1:
                                    bit_flips[(i, bit)] = bit_flips.get((i, bit), 0) + 1
            prev = data
    finally:
        os.close(fd)
    print(f"[hidraw {dev} {seconds:.0f} s DOKUNMADAN] rapor={reports} ({reports/seconds:.0f}/s) boyut/id={sorted(sizes)}")
    flips = {f"{BUTTON_BITS[i][bit]}": n for (i, bit), n in sorted(bit_flips.items())}
    print("  dijital buton bit değişimi: " + (", ".join(f"{k}={v}" for k, v in flips.items()) or "YOK (temiz)"))
    for i in sorted(set(BYTE_NAMES) & set(mins)):
        if changes.get(i) or maxs[i] != mins[i]:
            print(f"  bayt {i:2d} {BYTE_NAMES[i]:10s} değişim={changes.get(i, 0):5d} min={mins[i]:3d} max={maxs[i]:3d}")
    other = [i for i in changes if i not in BYTE_NAMES and i not in BUTTON_BITS and i < 41]
    if other:
        print("  diğer değişen baytlar (<41): " + ", ".join(f"{i}:{changes[i]}" for i in sorted(other)))


def evtest_durations(path: str) -> None:
    pat = re.compile(r"time ([0-9.]+), type 1 \(EV_KEY\), code (\d+) \((\w+)\), value (\d)")
    down: dict[str, float] = {}
    lengths: dict[str, list[float]] = {}
    for line in open(path, encoding="utf-8", errors="replace"):
        m = pat.search(line)
        if not m:
            continue
        t, name, value = float(m.group(1)), m.group(3), m.group(4)
        if value == "1":
            down[name] = t
        elif value == "0" and name in down:
            lengths.setdefault(name, []).append((t - down.pop(name)) * 1000.0)
    print(f"[evtest {path}] hayalet basış süreleri (ms):")
    for name, values in sorted(lengths.items()):
        print(f"  {name:15s} n={len(values):3d} min={min(values):6.1f} medyan={statistics.median(values):6.1f} "
              f"max={max(values):7.1f}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--evtest", nargs="*", default=[])
    args = parser.parse_args()
    print("===== GERİ GÖNDERİLECEK ÖZET (hidraw) =====")
    for path in args.evtest:
        if os.path.exists(path):
            evtest_durations(path)
    found = find_hidraw()
    if not found:
        print("PS3 hidraw aygıtı yok (kumanda bağlı değil mi? PS tuşuna bas)")
    identify(found)
    for dev, _ in found:
        print(f">>> {args.seconds:.0f} s kola DOKUNMA ...", flush=True)
        capture(dev, args.seconds)
    for ev in sorted(glob.glob("/sys/class/input/event*")):
        name = read(f"{ev}/device/name")
        if "PLAYSTATION" in name or "Sony" in name:
            print(f"input: {os.path.basename(ev)} '{name}' phys={read(ev + '/device/phys')}")
    print("===== ÖZET SONU =====")


if __name__ == "__main__":
    main()
