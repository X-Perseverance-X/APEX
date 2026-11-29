"""Convert a simulated stair sequence into ESP servo commands (LEG_LAB POSE).

The ESP v57.38 MANUAL lab mode takes, per leg, three *command* angles in
degrees (before the per-servo calibration offset, which the ESP applies
itself). This tool maps the simulated joint angles to those angles with the
firmware's own conventions and cross-checks every frame against a port of
``calculateBodyIkTargets``:

    geometric coxa  = 90 - q_coxa (right legs) or 90 + q_coxa (left legs)
    geometric femur = 90 + q_femur (shoulder elevation)
    geometric tibia = -q_tibia
    command angle   = 90 + jointServoDir[leg][joint] * (geometric - 90)

    python robot_learning/tools/flight16_export.py runs/flight16/sequence-up.json deploy/stairs/flight16-up.json
"""

import argparse
import hashlib
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
FIRMWARE = ROOT / "firmware" / "v57_spine_safe_boot" / "v57_spine_safe_boot.ino"
FIRMWARE_VERSION = "v57.38-box-narrow-com"
LEGS = ("RF", "RM", "RR", "LF", "LM", "LR")
SERVO_DIR = ((-1, 1, 1),) * 3 + ((1, -1, -1),) * 3  # jointServoDir in v57.38
A, B, L = 103.24, 168.41, 69.66  # firmware link lengths, mm
HIP_X = (125.0, 0.0, -125.0, 125.0, 0.0, -125.0)
HIP_Y = (-98.0, -98.0, -98.0, 98.0, 98.0, 98.0)
MIN_DEG, MAX_DEG = 5.0, 175.0
SAFE_MARGIN = 3.0  # keep commands this far inside the firmware clamp
MAX_STEP_DEG = 2.4  # 24 deg/s MANUAL cap at 10 Hz


def check_firmware_constants(path=FIRMWARE):
    """The mapping's constants must match the firmware source (servo directions, links).

    The robot runs v57.38 (its source lives in the Windows project); the
    repository copy may be older. Both share these constants. The player
    checks the version the robot itself reports.
    """
    src = path.read_text(encoding="utf-8", errors="replace")
    if f'"{FIRMWARE_VERSION}"' not in src:
        print(f"note: {path.name} is not {FIRMWARE_VERSION}; checking the shared constants only",
              file=sys.stderr)  # fmt: skip
    dirs = re.search(r"jointServoDir\[6\]\[3\] = \{(.*?)\};", src, re.S).group(1)
    nums = [int(v) for v in re.findall(r"[+-]1", dirs)]
    assert tuple(tuple(nums[i : i + 3]) for i in range(0, 18, 3)) == SERVO_DIR, dirs
    for name, value in (("a", A), ("b", B), ("l", L)):
        assert re.search(rf"const float {name} = {value};", src), name


def command_angles(q):
    """Simulated joint angles (rad, 18) -> firmware command angles (deg, 18)."""
    q = np.degrees(np.asarray(q, float)).reshape(6, 3)
    out = np.zeros((6, 3))
    for leg in range(6):
        right = leg < 3
        geometric = (
            90.0 - q[leg, 0] if right else 90.0 + q[leg, 0],
            90.0 + q[leg, 1],
            -q[leg, 2],
        )
        for joint in range(3):
            out[leg, joint] = 90.0 + SERVO_DIR[leg][joint] * (geometric[joint] - 90.0)
    return out.reshape(-1)


def foot_body_mm(q):
    """Forward kinematics of the simulated joints, body frame, mm (firmware geometry)."""
    q = np.asarray(q, float).reshape(6, 3)
    out = np.zeros((6, 3))
    for leg in range(6):
        c, s, k = q[leg]
        radial = L + A * math.cos(s) + B * math.cos(s + k)
        z = A * math.sin(s) + B * math.sin(s + k)
        forward = radial * math.sin(c) if leg < 3 else -radial * math.sin(c)
        outward = radial * math.cos(c)
        y = -outward if leg < 3 else outward
        out[leg] = (HIP_X[leg] + forward, HIP_Y[leg] + y, z)
    return out


def firmware_ik(leg, foot):
    """Port of calculateBodyIkTargets (level body, no gait limits)."""
    ik_x = foot[0] - HIP_X[leg]
    dy = foot[1] - HIP_Y[leg]
    ik_y = -dy if leg < 3 else dy
    ik_z = foot[2]
    d = math.hypot(ik_x, ik_y)
    r = max(d - L, 5.0)
    c = min(max(math.hypot(ik_z, r), abs(A - B) * 1.001), (A + B) * 0.999)
    coxa = math.degrees(math.atan2(ik_y, ik_x))
    cos_f = min(max((A * A + c * c - B * B) / (2 * A * c), -1), 1)
    cos_t = min(max((A * A + B * B - c * c) / (2 * A * B), -1), 1)
    femur = math.degrees(math.atan2(r, -ik_z) + math.acos(cos_f))
    tibia = 180.0 - math.degrees(math.acos(cos_t))
    return [90.0 + SERVO_DIR[leg][j] * (g - 90.0) for j, g in enumerate((coxa, femur, tibia))]


def ik_domain(leg, foot):
    ik_x = foot[0] - HIP_X[leg]
    dy = foot[1] - HIP_Y[leg]
    return math.hypot(ik_x, dy) - L >= 10.0


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("sequence", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--start-note", default="")
    p.add_argument("--firmware", type=Path, default=FIRMWARE, help="firmware source to check against")
    a = p.parse_args()
    check_firmware_constants(a.firmware)
    blob = json.loads(a.sequence.read_text(encoding="utf-8"))
    meta, rows = blob["meta"], blob["frames"]
    labels, frames = [], []
    worst_ik, worst_step, skipped = 0.0, 0.0, 0
    prev = None
    lo, hi = np.full(18, 999.0), np.full(18, -999.0)
    for row in rows:
        angles = command_angles(row["q"])
        feet = foot_body_mm(row["q"])
        check = np.array([firmware_ik(leg, feet[leg]) for leg in range(6)]).reshape(-1)
        diff = np.abs(check - angles).reshape(6, 3)
        # The firmware IK clamps the horizontal reach beyond the coxa link at
        # 5 mm; a sole tucked under the coxa (allowed: angles are sent, not
        # positions) is outside its domain, so it cannot cross-check that leg.
        valid = np.array([ik_domain(leg, feet[leg]) for leg in range(6)])
        skipped += int((~valid).sum())
        if valid.any():
            worst_ik = max(worst_ik, float(diff[valid].max()))
        if prev is not None:
            worst_step = max(worst_step, float(np.abs(angles - prev).max()))
        prev = angles
        lo, hi = np.minimum(lo, angles), np.maximum(hi, angles)
        if not labels or labels[-1] != row["label"]:
            labels.append(row["label"])
        frames.append([np.round(angles, 2).tolist(), round(math.degrees(row["pitch"]), 2),
                       len(labels) - 1])  # fmt: skip
    outside = [
        f"{LEGS[i // 3]}-{('coxa', 'femur', 'tibia')[i % 3]} {lo[i]:.1f}..{hi[i]:.1f}"
        for i in range(18)
        if lo[i] < MIN_DEG + SAFE_MARGIN or hi[i] > MAX_DEG - SAFE_MARGIN
    ]
    stand = command_angles(rows[0]["q"])
    report = {
        "frames": len(frames),
        "duration_min": round(len(frames) / 10 / 60, 1),
        "firmware_ik_max_diff_deg": round(worst_ik, 4),
        "firmware_ik_legs_not_checkable": skipped,
        "max_step_deg_per_frame": round(worst_step, 2),
        "range_deg": {f"{LEGS[i // 3]}-{('coxa', 'femur', 'tibia')[i % 3]}":
                      [round(lo[i], 1), round(hi[i], 1)] for i in range(18)},  # fmt: skip
        "outside_safe_range": outside,
        "first_frame_deg": np.round(stand, 2).tolist(),
    }
    if worst_ik > 0.05:
        sys.exit(f"mapping disagrees with the firmware IK by {worst_ik:.3f} deg")
    if outside:
        sys.exit(f"commands too close to the firmware clamp: {outside}")
    if worst_step > MAX_STEP_DEG + 0.2:
        print(f"warning: {worst_step:.2f} deg in one frame exceeds the MANUAL cap; "
              "the ESP limiter will lag", file=sys.stderr)  # fmt: skip
    source = hashlib.sha256(a.sequence.read_bytes()).hexdigest()[:16]
    out = {
        "format": "apex-stair-sequence-1",
        "firmware": FIRMWARE_VERSION,
        "rate_hz": 10,
        "servo_order": [f"{leg}-{j}" for leg in LEGS for j in ("coxa", "femur", "tibia")],
        "variant": meta["variant"],
        "course": meta["course"],
        "params": meta.get("params"),
        "trained": meta.get("trained", False),
        "com_range_m": meta.get("com_range_m"),
        "weak_steps": meta.get("weak_steps"),
        "robot_model": meta.get("robot_model"),
        "source_sha256_16": source,
        "start_note": a.start_note,
        "labels": labels,
        "report": report,
        "frames": frames,
    }
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
    print(json.dumps(report | {"output": str(a.output)}, indent=1))


if __name__ == "__main__":
    main()
