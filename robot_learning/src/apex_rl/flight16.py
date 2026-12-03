"""Straight 16 cm marble flight (second home staircase). Simulation only.

Owner's measurements (2026-11-29): risers about 16 cm, treads 26-27 cm,
clear width about 115 cm. From the photograph and the owner's count: floor,
seven treads, landing -> eight risers (1.28 m floor to landing). Wall on the
right and an open baluster railing on the left when walking up (on the left
and right respectively when looking down from the landing, as in the photo).

Everything not measured is a parameter: the marble nosing (1.5 cm overhang,
3 cm slab) and the landing depths.

Two course families:

* ``flight16-up-N``   robot on the floor in front of the first riser,
                      goal: all six soles on tread/landing ``N``.
* ``flight16-down-N`` robot on the landing facing down,
                      goal: all six soles ``N`` levels lower.

``home_stairs.py``, ``home_flight.py`` and the recorded policies are not touched;
this module only registers new course names.
"""

from __future__ import annotations

import os

import dataclasses
import math
import xml.etree.ElementTree as ET
from bisect import bisect_right
from dataclasses import dataclass

from .body_visual import fmt
from .locomotion import COURSES, Course

MARBLE = "0.86 0.80 0.68 1"
MARBLE_EDGE = "0.78 0.72 0.60 1"
WALL = "0.80 0.84 0.88 1"
RAIL = "0.05 0.05 0.05 1"
# Polished marble under printed/rubber soles; the episode randomises around it.
FRICTION = "0.8 0.005 0.0001"


@dataclass(frozen=True)
class StraightFlight:
    rise_m: float = 0.16
    tread_m: float = 0.265
    risers: int = 8
    width_m: float = 1.15
    nosing_m: float = 0.015
    slab_m: float = 0.03
    floor_m: float = 1.6
    landing_m: float = 1.4

    @property
    def total_rise(self) -> float:
        return self.rise_m * self.risers

    def edges(self, first: float) -> tuple[float, ...]:
        """x of every nosing front edge, bottom to top, walking up along +x."""
        return tuple(first + i * self.tread_m for i in range(self.risers))

    def level_height(self, level: int) -> float:
        return self.rise_m * min(max(level, 0), self.risers)


@dataclass(frozen=True)
class FlightCourse(Course):
    """``descending`` False: walk up along +x; True: start on the landing, walk down +x."""

    flight: StraightFlight = StraightFlight()
    goal_levels: int = 8
    start_level: int = 0  # up frame level the robot spawns on (ascending courses)
    open_sides: bool = False  # no side wall / banister (open training ground, GPU RL)

    # ------------------------------------------------------------ geometry
    # The solids are built walking up along +x ("up frame"). A descending
    # course is the same flight mirrored in x, so the nosing overhangs the
    # direction of travel in both.
    @property
    def start_height(self) -> float:
        if self.descending:
            return self.flight.total_rise
        return self.flight.level_height(self.start_level)

    @property
    def step_edges(self) -> tuple[float, ...]:
        """Nosing edges in the direction of travel."""
        return self.flight.edges(self.edge_x)

    @property
    def _mirror_c(self) -> float:
        # up-frame x = c - x for a descending course; maps the first travelled
        # edge onto the top nosing of the up-frame flight starting at 0.
        f = self.flight
        return self.edge_x + (f.risers - 1) * f.tread_m

    def _up_x(self, x: float) -> float:
        return self._mirror_c - x if self.descending else x

    def _up_edges(self) -> tuple[float, ...]:
        return self.flight.edges(0.0 if self.descending else self.edge_x)

    @property
    def last_edge(self) -> float:
        return self.step_edges[self.goal_levels - 1]

    @property
    def goal(self) -> float:
        # Every sole past the last counted nosing; the body over that level.
        return self.last_edge + self.flight.tread_m * 0.5 + 0.30

    def height(self, x: float, y: float = 0.0) -> float:
        f = self.flight
        if abs(y) > f.width_m / 2:
            return 0.0
        ux = self._up_x(x)
        level = bisect_right(self._up_edges(), ux + 1e-9)
        return f.level_height(level)

    @property
    def terrain_names(self) -> tuple[str, ...]:
        return (
            *(f"course_step_{i + 1}" for i in range(self.flight.risers)),
            *(f"course_nosing_{i + 1}" for i in range(self.flight.risers)),
        )

    def up_frame_boxes(self):
        """(name, lo, hi, rgba) of every solid in the up frame."""
        f = self.flight
        half = f.width_m / 2
        edges = self._up_edges()
        out = []
        n = f.risers
        for i, edge in enumerate(edges):
            back = edges[i + 1] if i + 1 < n else edge + f.landing_m
            top = f.rise_m * (i + 1)
            out.append((f"course_step_{i + 1}", (edge + f.nosing_m, -half, 0.0), (back, half, top),
                        MARBLE))  # fmt: skip
            out.append((f"course_nosing_{i + 1}", (edge, -half, top - f.slab_m),
                        (edge + f.nosing_m, half, top), MARBLE_EDGE))  # fmt: skip
        return out

    # --------------------------------------------------------------- scene
    def scene(self, config: dict) -> str:
        base = Course.scene(dataclasses.replace(self, risers=0), config)
        root = ET.fromstring(base)
        world = root.find("worldbody")
        f = self.flight
        half = f.width_m / 2
        if self.start_height and not self.descending:
            # Course.scene already raised a descending robot; raise the others here.
            key = root.find("keyframe/key[@name='stand']")
            body = world.find("body[@name='base']")
            for element, attribute in ((key, "qpos"), (body, "pos")):
                values = element.attrib[attribute].split()
                values[2] = str(float(values[2]) + self.start_height)
                element.set(attribute, " ".join(values))
        marker = world.find("geom[@name='goal_marker']")
        if marker is not None:
            marker.set("pos", fmt([self.goal, 0.0, self.height(self.goal) + 0.001]))
            marker.set("size", fmt([0.009, half - 0.01, 0.001]))

        def place(name, lo, hi, rgba, collide=True):
            if self.descending:
                c = self._mirror_c
                lo, hi = (c - hi[0], lo[1], lo[2]), (c - lo[0], hi[1], hi[2])
            centre = [(a + b) / 2 for a, b in zip(lo, hi)]
            size = [(b - a) / 2 for a, b in zip(lo, hi)]
            extra = {} if collide else {"contype": "0", "conaffinity": "0"}
            ET.SubElement(
                world, "geom", name=name, type="box", pos=fmt(centre), size=fmt(size),
                friction=FRICTION, rgba=rgba, **extra,
            )  # fmt: skip

        for name, lo, hi, rgba in self.up_frame_boxes():
            place(name, lo, hi, rgba)
        # Wall on the right going up (-y in the up frame), railing on the left.
        # The descending course keeps the same building, seen facing down: the
        # wall is then on the robot's left (+y), as in the owner's photo.
        edges = self._up_edges()
        if self.open_sides:
            return ET.tostring(root, encoding="unicode")
        x0, x1 = edges[0] - f.floor_m, edges[-1] + f.landing_m
        wall_y = half if self.descending else -half
        rail_y = -wall_y
        place("course_wall", (x0, min(wall_y, wall_y + 0.1 * (1 if wall_y > 0 else -1)), 0.0),
              (x1, max(wall_y, wall_y + 0.1 * (1 if wall_y > 0 else -1)), f.total_rise + 1.0),
              WALL)  # fmt: skip  (collides: legs that drift must meet the wall, 2026-12-03)
        k = 0
        for i, edge in enumerate(edges):
            z0 = f.rise_m * (i + 1)
            for dx in (0.06, 0.06 + f.tread_m / 2):
                k += 1
                x = self._mirror_c - (edge + dx) if self.descending else edge + dx
                ET.SubElement(
                    world, "geom", name=f"course_baluster_{k}", type="cylinder",
                    pos=fmt([x, rail_y * 0.97, z0 + 0.45]), size="0.008 0.45", rgba=RAIL,
                    friction=FRICTION,
                )  # fmt: skip
        return ET.tostring(root, encoding="unicode")


# APEX_FLIGHT=20 selects the owner's home flight (2026-12-03): 20 cm risers,
# 27 cm treads (the measured first tread is 30 cm; 27 is the tighter case),
# 2 cm nosing, the five straight steps below the winders. Course names then
# start with "flight20". Unset: the 16 cm test flight, unchanged.
_FLIGHT_CM = os.environ.get("APEX_FLIGHT", "16").strip() or "16"
# APEX_FLIGHT=<cm> other than 16: the home flight's straight part at that rise
# (27 cm treads, 2 cm nosing, 5 risers, 90 cm wide), course names "flight<cm>".
FLIGHT_TAG = f"flight{int(_FLIGHT_CM)}"
FLIGHT16 = (
    StraightFlight()
    if FLIGHT_TAG == "flight16"
    else StraightFlight(rise_m=int(_FLIGHT_CM) / 100.0, tread_m=0.27, risers=5, width_m=0.90, nosing_m=0.02)
)


def _stand_front_x() -> float:
    """Front sole x of the firmware/simulation STAND pose, body origin at 0."""
    from .contract import load_contract

    cfg = load_contract()
    l, a, b = (cfg["links_m"][k] for k in ("coxa", "femur", "tibia"))
    fe, ti = cfg["stand_joint_rad"]["femur"], cfg["stand_joint_rad"]["tibia"]
    radius = l + a * math.cos(fe) + b * math.cos(fe + ti)
    return cfg["hip_xyz_m"]["RF"][0] + radius * math.cos(cfg["stand_coxa_rad"]["RF"])


def planned_sole_x(level: int, frac: float, f: StraightFlight = FLIGHT16, radius=0.018) -> float:
    """Sole centre x of the planner's grid (flight_planner.FlightPlanner.x_of), up frame."""
    edge = (level - 1) * f.tread_m
    lo = edge + radius + 0.007
    hi = edge + f.tread_m + f.nosing_m - radius - 0.015
    return lo + frac * (hi - lo)


STAND_FRONT_X = _stand_front_x()
# Start marks. The robot spawns at x = 0 in STAND. Going up its front soles
# stand START_FRONT_SETBACK_M behind the first nosing (see below). Going down facing
# downhill, the front soles sit on the reversed plan's first point near the
# top nosing. Walking down backwards replays the ascent in reverse, so its
# robot starts where the ascent ends: STAND with the rear soles on the
# ascent's last grid point, 4.7 cm behind the top nosing.
# 2026-11-30: the front tibiae bow ~5 cm ahead of their soles at nosing height
# in STAND, so 4 cm put them into the first nosing; the start mark is now
# 7 cm (the opening re-foot walks the front pair up to the plan's first cell).
START_FRONT_SETBACK_M = 0.07
UP_EDGE_X = STAND_FRONT_X + START_FRONT_SETBACK_M
DOWN_EDGE_X = STAND_FRONT_X + planned_sole_x(FLIGHT16.risers, 0.1) - (FLIGHT16.risers - 1) * FLIGHT16.tread_m
BACK_EDGE_X = -(planned_sole_x(FLIGHT16.risers, 0.1) + STAND_FRONT_X)
_FLAGS = {"link_contacts": True}
for _n in range(1, FLIGHT16.risers + 1):
    COURSES[f"{FLIGHT_TAG}-up-{_n}"] = FlightCourse(
        FLIGHT16.rise_m, FLIGHT16.risers, edge_x=UP_EDGE_X, tread_m=FLIGHT16.tread_m,
        flight=FLIGHT16, goal_levels=_n, **_FLAGS,
    )  # fmt: skip
    COURSES[f"{FLIGHT_TAG}-down-{_n}"] = FlightCourse(
        FLIGHT16.rise_m, FLIGHT16.risers, edge_x=DOWN_EDGE_X, tread_m=FLIGHT16.tread_m,
        descending=True, flight=FLIGHT16, goal_levels=_n, **_FLAGS,
    )  # fmt: skip
# Backwards descent: the ascent course, robot on the landing facing away from the stairs.
COURSES[f"{FLIGHT_TAG}-back-{FLIGHT16.risers}"] = FlightCourse(
    FLIGHT16.rise_m, FLIGHT16.risers, edge_x=BACK_EDGE_X, tread_m=FLIGHT16.tread_m,
    flight=FLIGHT16, goal_levels=FLIGHT16.risers, start_level=FLIGHT16.risers, **_FLAGS,
)  # fmt: skip

# Height curriculum (2026-12-03): the home flight's straight part (5 risers,
# 27 cm treads, 2 cm nosing, 90 cm wide) at every rise from 8 to 22 cm, for the
# continuous-gait climber (apex_rl.climb). Names: "stairs<cm>-up-5".
STAIR_RISES_CM = tuple(range(8, 23))
for _cm in STAIR_RISES_CM:
    _f = StraightFlight(rise_m=_cm / 100.0, tread_m=0.27, risers=5, width_m=0.90, nosing_m=0.02)
    COURSES[f"stairs{_cm}-up-5"] = FlightCourse(
        _f.rise_m, _f.risers, edge_x=UP_EDGE_X, tread_m=_f.tread_m, flight=_f, goal_levels=_f.risers,
        **_FLAGS,
    )  # fmt: skip
# Open training ground for the GPU policy: the same flight 2 m wide, no wall or
# banister ("open<cm>-up-5"); the GPU environment lowers it per world (0-22 cm).
for _cm in (22,):
    _f = StraightFlight(rise_m=_cm / 100.0, tread_m=0.27, risers=5, width_m=2.0, nosing_m=0.02)
    COURSES[f"open{_cm}-up-5"] = FlightCourse(
        _f.rise_m, _f.risers, edge_x=UP_EDGE_X, tread_m=_f.tread_m, flight=_f, goal_levels=_f.risers,
        open_sides=True, **_FLAGS,
    )  # fmt: skip
FLIGHT16_UP = f"{FLIGHT_TAG}-up-{FLIGHT16.risers}"
FLIGHT16_DOWN = f"{FLIGHT_TAG}-down-{FLIGHT16.risers}"
FLIGHT16_BACK = f"{FLIGHT_TAG}-back-{FLIGHT16.risers}"


# --------------------------------------------------------------------------
# Environment: the physics of LocomotionEnv (servo torque/voltage model, knee
# stops, leg link contacts) without its gait controllers. The flight
# sequence drives joint targets directly, exactly as the robot player will.
# --------------------------------------------------------------------------
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from .ascent_pose import apply_knee_stops  # noqa: E402
from .env import Meta1Env  # noqa: E402
from .leg_contacts import add_leg_contacts  # noqa: E402
from .locomotion import LocomotionEnv  # noqa: E402

# The owner reports the centre of mass is now further forward than the
# chassis centre, amount unknown: nominal 3 cm, every episode samples 0-6 cm.
COM_FORWARD_NOMINAL_M = 0.03
COM_FORWARD_RANGE_M = (0.0, 0.06)


@dataclass(frozen=True)
class FlightRandomization:
    friction: tuple[float, float] = (0.55, 1.0)  # marble vs. printed/rubber soles
    com_forward_m: tuple[float, float] = COM_FORWARD_RANGE_M
    body_mass: tuple[float, float] = (0.90, 1.10)
    supply_v: tuple[float, float] = (6.9, 8.2)  # 2S pack under load
    servo_strength: tuple[float, float] = (0.85, 1.0)  # per servo
    start_x_m: float = 0.02  # placement error of the robot at the start mark
    start_y_m: float = 0.02
    start_yaw_rad: float = math.radians(2.0)
    rise_m: float = 0.004  # per-riser height error of the real stair (+-)
    tread_m: float = 0.004  # per-tread depth error (+-)


# Foot tip, measured on the tibia CAD (mesh ``tibia_*``, tibia frame, x along
# the link from the knee): the tip is a 12 mm thick blade ending 5.5 mm past
# the link end (x = 0.1739 m) and 46 mm wide along the knee axis
# (y = -0.015 ... +0.031 m on left legs, mirrored on right legs), covered by
# ~1 mm of silicone. Contact shape: a capsule along the knee axis through the
# link end whose radius and end caps enclose the blade, corners included.
FOOT_TIP_RADIUS_M = 0.0075
FOOT_TIP_Y_M = (-0.0117, 0.0279)  # left legs; right legs use the negatives, swapped
# Horizontal clearance the planner keeps around a sole (setbacks from the
# nosings and risers); the blade reaches up to ~3 cm behind the link end.
FOOT_FOOTPRINT_M = 0.018

# 2026-12-02 switch foot (as printed and fitted): a box housing clamped on the
# tibia tip by the old tip screw, a 2.5 mm piston with a micro switch, a Ø29
# adapter and a Ø32 x 32 mm silicone chair cap. Tibia frame (right legs; left
# legs mirror y): the tip hole is at x = HOLE_X_M, the piston axis runs along
# +x through y = -FOOT_Y_OFF_M, z = 0; the cap bottom is 61 mm past the hole.
FOOT_CADTIP = "cadtip-2026-11-30"
FOOT_SWITCHCAP = "switchcap-2026-12-02"
HOLE_X_M = 0.1679
CAP_R_M = 0.016                    # silicone cap outer radius
CAP_HALF_M = 0.016                 # cap modelled as a Ø32 x 32 mm cylinder
CAP_BOTTOM_FROM_HOLE_M = 0.061
CAP_FOOT_X_M = HOLE_X_M + CAP_BOTTOM_FROM_HOLE_M - CAP_R_M   # foot point: 0.2129
FOOT_Y_OFF_M = 0.007575            # gap centre of the two tibia plates
HOUSING_X_M = (HOLE_X_M, HOLE_X_M + 0.024)     # box incl. cover, from the hole
HOUSING_HALF_M = (0.0236, 0.0128)              # along the knee axis, in the leg plane
BOSS_X_M = (HOLE_X_M + 0.024, HOLE_X_M + 0.031)  # guide boss + piston, Ø20
BOSS_R_M = 0.010
HOUSING_MASS_KG = 0.037            # housing, cover, piston, springs, switch, screws
CAP_MASS_KG = 0.018                # adapter + silicone cap
SWITCH_ON_N = 1.8                  # axial force that closes the switch (springs + lever)
SWITCH_OFF_N = 1.0                 # opens again below this (spring preload ~0.6 N)
CAP_FOOTPRINT_M = CAP_R_M + FOOT_Y_OFF_M + 0.004  # horizontal clearance around a cap
TIBIA_LINK_M = 0.16841             # contract tibia length (mass capsule, firmware IK)
FOOT_PART_COLORS = {"housing": "0.60 0.62 0.64 1", "cover": "0.60 0.62 0.64 1",
                    "piston": "0.86 0.24 0.10 1", "cap": "0.94 0.94 0.92 1"}  # as printed


def switch_foot_contacts(xml: str) -> str:
    """Each ``*_foot_geom`` becomes the Ø32 x 32 mm silicone cap (sole).

    The foot body sits at CAP_FOOT_X_M (``links_m.tibia`` of this
    environment); the tibia's own mass capsule keeps the contract length.
    """
    root = ET.fromstring(xml)
    for geom in root.iter("geom"):
        name = geom.get("name", "")
        if name.endswith("_foot_geom"):
            cy = FOOT_Y_OFF_M if name.startswith("l") else -FOOT_Y_OFF_M
            geom.set("type", "cylinder")
            geom.set("size", f"{CAP_R_M:.6g}")
            geom.set("fromto", f"{-CAP_HALF_M:.6g} {cy:.6g} 0 {CAP_HALF_M:.6g} {cy:.6g} 0")
            geom.set("mass", f"{CAP_MASS_KG:.6g}")
            geom.set("rgba", "0 0 0 0")  # drawn by the cap mesh below
            geom.attrib.pop("pos", None)
        elif name.endswith("_tibia_link"):
            geom.set("fromto", f"0 0 0 {TIBIA_LINK_M:.9g} 0 0")
    for site in root.iter("site"):
        if site.get("name", "").endswith("_foot_site"):
            site.set("size", "0.024")
    # The printed parts as visuals (assets/switch_foot, mm, the sensor's own
    # frame: origin at the tip hole, x toward the ground, y across the plates).
    assets = root.find("asset")
    for part in FOOT_PART_COLORS:
        ET.SubElement(assets, "mesh", name=f"switchfoot_{part}", file=f"switch_foot/{part}.stl",
                      scale="0.001 0.001 0.001")  # fmt: skip
    for body in root.iter("body"):
        name = body.get("name", "")
        if not name.endswith("_tibia"):
            continue
        cy = FOOT_Y_OFF_M if name.startswith("l") else -FOOT_Y_OFF_M
        for part, rgba in FOOT_PART_COLORS.items():
            ET.SubElement(body, "geom", name=f"{name}_switchfoot_{part}", type="mesh",
                          mesh=f"switchfoot_{part}", pos=f"{HOLE_X_M:.6g} {cy:.6g} 0", rgba=rgba,
                          mass="0", contype="0", conaffinity="0", group="2")  # fmt: skip
    return ET.tostring(root, encoding="unicode")


def housing_points(leg: str, step_m: float = 0.004) -> np.ndarray:
    """Tibia-frame points on the switch housing and guide boss (link clearance)."""
    cy = FOOT_Y_OFF_M if leg[0] == "L" else -FOOT_Y_OFF_M
    hw, hz = HOUSING_HALF_M
    pts = []
    for x in np.arange(HOUSING_X_M[0], BOSS_X_M[1] + 1e-9, step_m):
        if x <= HOUSING_X_M[1] + 1e-9:
            for y in (cy - hw, cy + hw):
                for z in (-hz, hz):
                    pts.append((x, y, z))
        else:
            for t in np.linspace(0, 2 * np.pi, 12, endpoint=False):
                pts.append((x, cy + BOSS_R_M * np.cos(t), BOSS_R_M * np.sin(t)))
    return np.array(pts)


def foot_tip_contacts(xml: str) -> str:
    """Replace each ``*_foot_geom`` ball by the foot-tip capsule."""
    root = ET.fromstring(xml)
    for geom in root.iter("geom"):
        name = geom.get("name", "")
        if not name.endswith("_foot_geom"):
            continue
        lo, hi = FOOT_TIP_Y_M
        if name.startswith("r"):
            lo, hi = -hi, -lo
        geom.set("type", "capsule")
        geom.set("size", f"{FOOT_TIP_RADIUS_M:.6g}")
        geom.set("fromto", f"0 {lo:.6g} 0 0 {hi:.6g} 0")
        geom.attrib.pop("pos", None)
    for site in root.iter("site"):
        if site.get("name", "").endswith("_foot_site"):
            site.set("size", "0.04")  # the touch sensor must cover the whole blade
    return ET.tostring(root, encoding="unicode")


# Femur and tibia are curved plates (the tibia bows ~5 cm to one side).
# Colliding their CAD meshes means colliding the convex hulls, whose flat
# chord across the inside of the bow touches nosings and the floor where the
# real part has air. Here each link collides as boxes, one per 2 cm slab along
# the link, each covering the mesh vertices of its slab (+-4 mm overlap); the
# CAD meshes stay visual. The tibia tip is the foot capsule.
SLAB_M = 0.02
SLAB_OVERLAP_M = 0.004
TIBIA_TIP_X_M = 0.160  # tibia frame; beyond it the foot capsule is the contact
# The silicone-covered foot is the last ~5 cm of the tibia, not only its end:
# an inclined tibia lands on the side of this region. Slab boxes past
# SOLE_X_M count (and grip) as sole, and the sequence builder places the
# lowest point of this region, not the link end, on the tread.
SOLE_X_M = 0.118
# The planner checks the tibia up to 3 cm before its end; below that the
# blade stands on the tread by design and is judged in the physics instead.
TIBIA_PROFILE_X_MAX_M = 0.138
LINK_FRICTION = "0.42 0.42 0.003"  # printed link on marble (was the hull pairs' value)
_POSITION_BIT = {"F": 4, "M": 8, "R": 16}


def is_sole_geom(name: str) -> bool:
    return name.endswith("_foot_geom") or "_tibia_sole" in name


def _mesh_slabs(model, geom_name, x_max=None):
    """(centre, half size) boxes in the link body frame covering a mesh geom."""
    g = model.geom(geom_name).id
    mesh = model.geom_dataid[g]
    start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, model.geom_quat[g])
    pts = model.mesh_vert[start : start + count] @ rot.reshape(3, 3).T + model.geom_pos[g]
    lo, hi = pts[:, 0].min(), pts[:, 0].max() if x_max is None else min(pts[:, 0].max(), x_max)
    out = []
    for x0 in np.arange(lo, hi, SLAB_M):
        x1 = min(x0 + SLAB_M, hi)
        sel = pts[(pts[:, 0] >= x0 - SLAB_OVERLAP_M) & (pts[:, 0] <= x1 + SLAB_OVERLAP_M)]
        if len(sel) < 3:
            continue
        a, b = sel.min(axis=0), sel.max(axis=0)
        a[0], b[0] = x0, x1
        out.append(((a + b) / 2, np.maximum((b - a) / 2, 0.002)))
    return out


def link_profiles(model, step_m=0.01, tibia_x_max=None, housing=False):
    """Curved femur/tibia profiles for ``ascent_planner.links_clearance``.

    Per leg (LEG_ORDER) and link, every ``step_m`` along the link: the slab's
    centre off the link line in the leg plane, its extent along the joint axis
    and its half thickness, from the CAD mesh. The tibia stops ``tibia_x_max``
    from the knee (the sole region is checked as the sole).
    """
    from .contract import LEG_ORDER

    out = {}
    for link in ("femur", "tibia"):
        rows = []
        for leg in LEG_ORDER:
            g = model.geom(f"{leg.lower()}_{link}_cad").id
            mesh = model.geom_dataid[g]
            start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            rot = np.zeros(9)
            mujoco.mju_quat2Mat(rot, model.geom_quat[g])
            pts = model.mesh_vert[start : start + count] @ rot.reshape(3, 3).T + model.geom_pos[g]
            if housing and link == "tibia":
                pts = np.vstack((pts, housing_points(leg)))
            hi = pts[:, 0].max() if (link == "femur" or tibia_x_max is None) else tibia_x_max
            prof = []
            for x in np.arange(max(pts[:, 0].min(), 0.0), hi + 1e-9, step_m):
                sel = pts[np.abs(pts[:, 0] - x) <= 0.5 * step_m + SLAB_OVERLAP_M]
                if len(sel) < 3:
                    continue
                a, b = sel.min(axis=0), sel.max(axis=0)
                prof.append((x, 0.5 * (a[2] + b[2]), a[1], b[1], 0.5 * (b[2] - a[2])))
            rows.append(np.array(prof))
        k = min(len(r) for r in rows)
        out[link] = np.stack([r[:k] for r in rows])
    return out


def link_slab_contacts(xml: str, terrain_names, foot: str = FOOT_CADTIP) -> str:
    """Leg link collision as slab boxes (see above), soles unchanged.

    Contact selection by bits (no explicit pairs, so the broad phase prunes):
    terrain (floor, steps, nosings) accepts bit 2, carried by every leg link;
    a leg's geoms carry its position bit (front/middle/rear) and accept the
    other two, so neighbouring legs collide but a leg never with itself.
    """
    from .contract import LEG_ORDER

    model = mujoco.MjModel.from_xml_string(xml)
    root = ET.fromstring(xml)
    bodies = {b.get("name"): b for b in root.iter("body")}
    geoms = {g.get("name"): g for g in root.iter("geom")}
    for name in ("floor", *terrain_names):
        geoms[name].set("conaffinity", "3")
    for name, g in geoms.items():  # side wall and banister: solid for links too (2026-12-03)
        if name and (name.startswith("course_wall") or name.startswith("course_baluster")):
            g.set("conaffinity", "3")
    for leg in LEG_ORDER:
        prefix = leg.lower()
        own = _POSITION_BIT[leg[1]]
        other = sum(_POSITION_BIT.values()) - own
        switch = foot == FOOT_SWITCHCAP
        tip_x = None if switch else TIBIA_TIP_X_M
        for link, x_max in (("femur", None), ("tibia", tip_x)):
            for k, (centre, half) in enumerate(_mesh_slabs(model, f"{prefix}_{link}_cad", x_max)):
                sole = (not switch) and link == "tibia" and centre[0] - half[0] >= SOLE_X_M - 1e-6
                ET.SubElement(
                    bodies[f"{prefix}_{link}"], "geom",
                    name=f"{prefix}_{link}_{'sole' if sole else 'box'}{k}", type="box",
                    pos=fmt(centre), size=fmt(half), density="0", group="3", rgba="0 0 0 0",
                    contype=str(2 | own), conaffinity=str(other), priority="1",
                    friction=LINK_FRICTION, condim="3", solref="0.009 1", margin="0.001",
                )  # fmt: skip
        if switch:
            cy = FOOT_Y_OFF_M if prefix[0] == "l" else -FOOT_Y_OFF_M
            hx = 0.5 * (HOUSING_X_M[1] - HOUSING_X_M[0])
            common = dict(contype=str(2 | own), conaffinity=str(other), priority="1",
                          friction=LINK_FRICTION, condim="3", solref="0.009 1", margin="0.001",
                          group="3", rgba="0 0 0 0")  # fmt: skip
            ET.SubElement(bodies[f"{prefix}_tibia"], "geom", name=f"{prefix}_tibia_housing", type="box",
                          pos=fmt([HOUSING_X_M[0] + hx, cy, 0.0]),
                          size=fmt([hx, HOUSING_HALF_M[0], HOUSING_HALF_M[1]]),
                          mass=f"{HOUSING_MASS_KG:.6g}", **common)  # fmt: skip
            ET.SubElement(bodies[f"{prefix}_tibia"], "geom", name=f"{prefix}_tibia_boss", type="cylinder",
                          fromto=fmt([BOSS_X_M[0], cy, 0.0, BOSS_X_M[1], cy, 0.0]),
                          size=f"{BOSS_R_M:.6g}", density="0", **common)  # fmt: skip
        coxa = geoms[f"{prefix}_coxa_cad"]
        coxa.set("contype", str(2 | own))
        coxa.set("conaffinity", str(other))
        coxa.set("priority", "1")
        coxa.set("friction", LINK_FRICTION)
        coxa.set("margin", "0.001")
        sole_geom = geoms[f"{prefix}_foot_geom"]
        sole_geom.set("contype", str(1 | own))
        sole_geom.set("conaffinity", str(1 | other))
    return ET.tostring(root, encoding="unicode")


# Hardware profiles. HW_LEGACY: the contract limits every recorded run used
# (BLS3225 numbers derated to ~55 %, 6.2 kg). HW_2026_12 (owner, 2026-12-03):
# coxa/tibia are DSSERVO BLS3235 (30 kg.cm, 0.13 s/60 deg at 7.4 V), femurs
# DS3240 (45 kg.cm, 0.17 s/60 deg at 6.8 V), used up to 75 % of stall; the robot
# weighs 4-5 kg; the coxa mounts have a little play (and the frame flexes).
HW_LEGACY = "legacy"
HW_2026_12 = "2026-12"
HW_STALL_NM_AT_8V2 = {"coxa": 0.30 * 9.80665 * 8.2 / 7.4, "femur": 0.45 * 9.80665,
                      "tibia": 0.30 * 9.80665 * 8.2 / 7.4}  # fmt: skip
HW_STALL_USE = 0.75
HW_RATE_DEG_S = {"coxa": 230.0, "femur": 170.0, "tibia": 230.0}  # about half the no-load speed
HW_MASS_KG = 4.5
HW_COXA_PLAY_DEG = (0.5, 2.0)  # half play per coxa, sampled per episode
HW_OTHER_PLAY_DEG = (0.0, 0.4)


class FlightEnv(LocomotionEnv):
    """Flight course physics; ``reset`` samples the robot and stair variation."""

    def __init__(self, course: str, *, randomize: bool = True,
                 randomization: FlightRandomization | None = None,
                 com_forward_m: float | None = None, supply_v: float | None = None,
                 foot: str = FOOT_SWITCHCAP, hardware: str | None = None):  # fmt: skip
        hardware = hardware or os.environ.get("APEX_HW", HW_LEGACY)
        if hardware not in (HW_LEGACY, HW_2026_12):
            raise ValueError(f"unknown hardware profile {hardware!r}")
        self.hardware = hardware
        if foot not in (FOOT_CADTIP, FOOT_SWITCHCAP):
            raise ValueError(f"unknown foot model {foot!r}")
        self.foot = foot
        self.randomization = randomization or FlightRandomization()
        self.fixed_com = com_forward_m
        self.fixed_supply_v = supply_v
        super().__init__(course, randomize=randomize, episode_steps=10**9)
        self._base_id = self.model.body("base").id
        self._nominal_ipos = self.model.body_ipos[self._base_id].copy()
        self._terrain_geom_ids = [self.model.geom(n).id for n in self.course.terrain_names]
        self._nominal_geom_pos = self.model.geom_pos.copy()
        self._nominal_geom_size = self.model.geom_size.copy()
        self._sole_ids = [g for g in range(self.model.ngeom)
                          if is_sole_geom(self.model.geom(g).name)]  # fmt: skip
        from .contract import LEG_ORDER

        self._foot_gid = np.array([self.model.geom(f"{leg.lower()}_foot_geom").id for leg in LEG_ORDER])
        self._foot_bid = np.array([self.model.body(f"{leg.lower()}_foot").id for leg in LEG_ORDER])
        self._switch = np.zeros(6, bool)
        # cap centre off the leg plane along the knee axis (LegGeometry.ik)
        self.foot_lateral_m = (
            np.array([FOOT_Y_OFF_M if leg[0] == "L" else -FOOT_Y_OFF_M for leg in LEG_ORDER])
            if foot == FOOT_SWITCHCAP else None
        )
        self.sample = {}
        self.backlash_rad = np.zeros(18)
        if hardware == HW_2026_12:
            self._apply_hardware_2026_12()

    def _apply_hardware_2026_12(self):
        joints = ("coxa", "femur", "tibia") * 6
        torque = np.array([HW_STALL_NM_AT_8V2[j] * HW_STALL_USE for j in joints])
        self._leg_force_range = np.c_[-torque, torque]
        self.model.actuator_forcerange[self._legs] = self._leg_force_range
        self._max_target_rate = np.deg2rad([HW_RATE_DEG_S[j] for j in joints])
        self._leg_target_rate = self._max_target_rate.copy()
        total = float(self.model.body_subtreemass[0])
        base = self._base_id
        self._nominal_body_mass[base] = max(0.5, self._nominal_body_mass[base] - (total - HW_MASS_KG))
        self.model.body_mass[base] = self._nominal_body_mass[base]
        mujoco.mj_setConst(self.model, self.data)

    def _apply_joint_targets(self, desired, *, observe_contacts=None):
        if self.hardware != HW_2026_12:
            return super()._apply_joint_targets(desired, observe_contacts=observe_contacts)
        # servo output follows the (rate-limited) target; the link has play
        # +-backlash around it: no torque inside the play (coxa mounts, 2026-12-03)
        delta = self._max_target_rate * self.model.opt.timestep
        servo = getattr(self, "_servo_out", None)
        if servo is None or servo.shape != desired.shape:
            servo = self.data.ctrl[self._legs].copy()
        qadr = self.model.jnt_qposadr[self.model.actuator_trnid[self._legs, 0]]
        for _ in range(self.control_steps):
            servo = np.clip(desired, servo - delta, servo + delta)
            q = self.data.qpos[qadr]
            err = servo - q
            b = self.backlash_rad
            self.data.ctrl[self._legs] = q + np.sign(err) * np.maximum(np.abs(err) - b, 0.0)
            mujoco.mj_step(self.model, self.data)
            if observe_contacts is not None:
                observe_contacts(self.data.contact)
        self._servo_out = servo

    def _model_xml(self) -> str:
        # The real foot is the printed tibia tip under thin silicone, not the
        # 18 mm ball of the shared model (that ball held the tip ~11 mm above
        # the tread). Only this environment changes; meta1.json is untouched.
        foot = getattr(self, "foot", FOOT_SWITCHCAP)
        if foot == FOOT_SWITCHCAP:
            # The silicone cap is the foot: the IK foot point is the cap centre,
            # CAP_R_M above its bottom (an upright tibia stands on the bottom).
            links = {**self.config["links_m"], "tibia": CAP_FOOT_X_M}
            self.config = {**self.config, "foot_radius_m": CAP_R_M, "links_m": links}
            xml = apply_knee_stops(self.course.scene(self.config))
            xml = switch_foot_contacts(xml)
            return link_slab_contacts(xml, self.course.terrain_names, foot)
        self.config = {**self.config, "foot_radius_m": FOOT_TIP_RADIUS_M}
        xml = apply_knee_stops(self.course.scene(self.config))
        xml = foot_tip_contacts(xml)
        return link_slab_contacts(xml, self.course.terrain_names)

    @property
    def footprint_m(self) -> float:
        """Horizontal clearance the planner keeps around a sole."""
        return CAP_FOOTPRINT_M if self.foot == FOOT_SWITCHCAP else FOOT_FOOTPRINT_M

    def foot_axial_force(self) -> np.ndarray:
        """Per leg (LEG_ORDER): contact force on the foot along the piston axis
        (toward the knee, N), what the switch springs feel."""
        m, d = self.model, self.data
        out = np.zeros(6)
        f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            for g, sign in ((c.geom2, 1.0), (c.geom1, -1.0)):
                hit = np.nonzero(self._foot_gid == g)[0]
                if not len(hit):
                    continue
                mujoco.mj_contactForce(m, d, i, f6)
                world = sign * (c.frame.reshape(3, 3).T @ f6[:3])
                leg = int(hit[0])
                axis = d.xmat[self._foot_bid[leg]].reshape(3, 3)[:, 0]
                out[leg] += -float(world @ axis)
        return out

    def foot_switches(self) -> np.ndarray:
        """Micro switch state per leg with the spring hysteresis (True = on ground)."""
        f = self.foot_axial_force()
        self._switch = np.where(self._switch, f > SWITCH_OFF_N, f > SWITCH_ON_N)
        return self._switch.copy()

    def _observation(self) -> np.ndarray:
        return Meta1Env._observation(self)

    @property
    def foot_tip_points(self):
        """Per leg (LEG_ORDER): tibia-frame CAD vertices of the foot region
        (x >= SOLE_X_M; ~1 mm of silicone lies over them) and points on the
        foot capsule surface, for placing the region's lowest point on a tread."""
        if getattr(self, "_tip_points", None) is None and self.foot == FOOT_SWITCHCAP:
            from .contract import LEG_ORDER

            ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
            out = []
            for leg in LEG_ORDER:
                cy = FOOT_Y_OFF_M if leg[0] == "L" else -FOOT_Y_OFF_M
                rim = lambda x: np.array([(x, cy + CAP_R_M * np.cos(t), CAP_R_M * np.sin(t)) for t in ang])
                # bottom rim (1 mm silicone inset applied by the builder) and top rim
                out.append((rim(CAP_FOOT_X_M + CAP_HALF_M), rim(CAP_FOOT_X_M - CAP_HALF_M)))
            self._tip_points = out
        if getattr(self, "_tip_points", None) is None:
            from .contract import LEG_ORDER

            out = []
            for leg in LEG_ORDER:
                g = self.model.geom(f"{leg.lower()}_tibia_cad").id
                mesh = self.model.geom_dataid[g]
                a, n = self.model.mesh_vertadr[mesh], self.model.mesh_vertnum[mesh]
                rot = np.zeros(9)
                mujoco.mju_quat2Mat(rot, self.model.geom_quat[g])
                pts = self.model.mesh_vert[a : a + n] @ rot.reshape(3, 3).T + self.model.geom_pos[g]
                pts = pts[pts[:, 0] >= SOLE_X_M]
                lo, hi = FOOT_TIP_Y_M if leg[0] == "L" else (-FOOT_TIP_Y_M[1], -FOOT_TIP_Y_M[0])
                # the capsule (lowest when the tibia stands upright) as rings of points
                ang = np.linspace(0, 2 * np.pi, 16, endpoint=False)
                ring = [(xb + FOOT_TIP_RADIUS_M * np.cos(t), yb, FOOT_TIP_RADIUS_M * np.sin(t))
                        for yb in np.linspace(lo, hi, 5) for t in ang
                        for xb in (float(self.config["links_m"]["tibia"]),)]  # fmt: skip
                out.append((pts, np.array(ring)))
            self._tip_points = out
        return self._tip_points

    @property
    def link_profiles(self):
        """Curved femur/tibia profiles for the planner's link clearance checks."""
        if getattr(self, "_link_profiles", None) is None:
            if self.foot == FOOT_SWITCHCAP:
                self._link_profiles = link_profiles(self.model, tibia_x_max=BOSS_X_M[1], housing=True)
            else:
                self._link_profiles = link_profiles(self.model, tibia_x_max=TIBIA_PROFILE_X_MAX_M)
        return self._link_profiles

    @property
    def total_mass(self) -> float:
        return float(self.model.body_mass.sum())

    def _set_com_forward(self, shift_m: float) -> None:
        """Move the chassis centre of mass so the whole robot's moves by ``shift_m``."""
        base_mass = float(self.model.body_mass[self._base_id])
        self.model.body_ipos[self._base_id] = self._nominal_ipos + np.array(
            [shift_m * self.total_mass / base_mass, 0.0, 0.0]
        )

    def _perturb_stairs(self, rng) -> dict:
        """Per-riser height and per-tread depth errors; the plan uses nominal values.

        Errors accumulate along the direction of travel from the first nosing
        met (whose position error is the start placement error instead).
        """
        m = self.model
        m.geom_pos[:] = self._nominal_geom_pos
        m.geom_size[:] = self._nominal_geom_size
        r = self.randomization
        n = self.course.flight.risers
        on = self.domain_randomization
        dz = rng.uniform(-r.rise_m, r.rise_m, n) if on else np.zeros(n)
        dx = rng.uniform(-r.tread_m, r.tread_m, n) if on else np.zeros(n)
        travel_x = np.concatenate(([0.0], np.cumsum(dx[1:])))  # by travel index
        top_err = np.cumsum(dz)  # up-frame block i top error (floor fixed)
        # Travel starts at the top for a descent and for the backward descent
        # (up geometry started on the landing): the first nosing met is the top one.
        from_top = self.course.descending or self.course.start_level >= n
        for i in range(n):
            k = n - 1 - i if from_top else i
            for name in (f"course_step_{i + 1}", f"course_nosing_{i + 1}"):
                gid = m.geom(name).id
                m.geom_pos[gid, 0] += travel_x[k]
                if name.startswith("course_step"):
                    m.geom_pos[gid, 2] += top_err[i] / 2
                    m.geom_size[gid, 2] += top_err[i] / 2
                else:
                    m.geom_pos[gid, 2] += top_err[i]
        on_top = self.course.descending or self.course.start_level >= n
        self.start_lift = float(top_err[-1]) if on_top else 0.0
        return {"rise_err_m": dz.round(4).tolist(), "tread_err_m": dx.round(4).tolist()}

    def reset(self, *, seed=None, options=None):
        obs, info = super().reset(seed=seed, options=options)
        rng, r = self.np_random, self.randomization
        sample = {}
        if self.domain_randomization:
            friction = float(rng.uniform(*r.friction))
            com = float(rng.uniform(*r.com_forward_m)) if self.fixed_com is None else self.fixed_com
            mass = float(rng.uniform(*r.body_mass))
            volts = float(rng.uniform(*r.supply_v))
            strength = rng.uniform(*r.servo_strength, size=18)
        else:
            friction, mass, volts = 0.8, 1.0, 7.6
            com = COM_FORWARD_NOMINAL_M if self.fixed_com is None else self.fixed_com
            strength = np.ones(18)
        if self.fixed_supply_v is not None:
            volts = float(self.fixed_supply_v)
        self.model.body_mass[self._base_id] = self._nominal_body_mass[self._base_id] * mass
        self.model.body_inertia[self._base_id] = self._nominal_body_inertia[self._base_id] * mass
        self._set_com_forward(com)
        self.model.geom_friction[0, 0] = friction
        self.model.geom_friction[self._terrain_ids, 0] = friction
        # MuJoCo uses the larger friction of the two geoms; the soles carry the
        # sampled value too, otherwise their own 1.0 would hide slippery marble.
        self.model.geom_friction[self._sole_ids, 0] = friction
        self.supply_scale = volts / 8.2
        self.pack_voltage_proxy_v = volts
        self.model.actuator_forcerange[self._legs] = (
            self._leg_force_range * self.supply_scale * strength[:, None]
        )
        sample.update(friction=round(friction, 3), com_forward_m=round(com, 4),
                      mass_scale=round(mass, 3), supply_v=round(volts, 2),
                      weakest_servo=round(float(strength.min()), 3))  # fmt: skip
        sample.update(self._perturb_stairs(rng))
        mujoco.mj_setConst(self.model, self.data)
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        if self.domain_randomization:
            dx = float(rng.uniform(-r.start_x_m, r.start_x_m))
            dy = float(rng.uniform(-r.start_y_m, r.start_y_m))
            yaw = float(rng.uniform(-r.start_yaw_rad, r.start_yaw_rad))
        else:
            dx = dy = yaw = 0.0
        self.data.qpos[0] += dx
        self.data.qpos[1] += dy
        self.data.qpos[2] += self.start_lift
        self.data.qpos[3:7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        sample.update(start_dx_m=round(dx, 4), start_dy_m=round(dy, 4),
                      start_yaw_deg=round(math.degrees(yaw), 2))  # fmt: skip
        mujoco.mj_forward(self.model, self.data)
        self._switch[:] = False
        self._servo_out = None
        if getattr(self, "hardware", HW_LEGACY) == HW_2026_12:
            lo = np.deg2rad([HW_COXA_PLAY_DEG[0], HW_OTHER_PLAY_DEG[0], HW_OTHER_PLAY_DEG[0]] * 6)
            hi = np.deg2rad([HW_COXA_PLAY_DEG[1], HW_OTHER_PLAY_DEG[1], HW_OTHER_PLAY_DEG[1]] * 6)
            self.backlash_rad = rng.uniform(lo, hi) if self.domain_randomization else 0.5 * (lo + hi)
            sample["coxa_play_deg"] = round(float(np.degrees(self.backlash_rad[0::3]).mean()), 2)
        self.sample = sample
        return self._observation(), info | {"sample": sample}
