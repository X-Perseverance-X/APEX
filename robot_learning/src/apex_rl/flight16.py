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
        x0, x1 = edges[0] - f.floor_m, edges[-1] + f.landing_m
        wall_y = half if self.descending else -half
        rail_y = -wall_y
        place("course_wall", (x0, min(wall_y, wall_y + 0.1 * (1 if wall_y > 0 else -1)), 0.0),
              (x1, max(wall_y, wall_y + 0.1 * (1 if wall_y > 0 else -1)), f.total_rise + 1.0),
              WALL, collide=False)  # fmt: skip
        k = 0
        for i, edge in enumerate(edges):
            z0 = f.rise_m * (i + 1)
            for dx in (0.06, 0.06 + f.tread_m / 2):
                k += 1
                x = self._mirror_c - (edge + dx) if self.descending else edge + dx
                ET.SubElement(
                    world, "geom", name=f"course_baluster_{k}", type="cylinder",
                    pos=fmt([x, rail_y * 0.97, z0 + 0.45]), size="0.008 0.45", rgba=RAIL,
                    contype="0", conaffinity="0",
                )  # fmt: skip
        return ET.tostring(root, encoding="unicode")


FLIGHT16 = StraightFlight()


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
# stand on the planner's first grid point (front pair at 90 % of the floor
# cell before the first riser, 4 cm behind the nosing). Going down facing
# downhill, the front soles sit on the reversed plan's first point near the
# top nosing. Walking down backwards replays the ascent in reverse, so its
# robot starts where the ascent ends: STAND with the rear soles on the
# ascent's last grid point, 4.7 cm behind the top nosing.
UP_EDGE_X = STAND_FRONT_X - planned_sole_x(0, 0.9)
DOWN_EDGE_X = STAND_FRONT_X + planned_sole_x(FLIGHT16.risers, 0.1) - (FLIGHT16.risers - 1) * FLIGHT16.tread_m
BACK_EDGE_X = -(planned_sole_x(FLIGHT16.risers, 0.1) + STAND_FRONT_X)
_FLAGS = {"link_contacts": True}
for _n in range(1, FLIGHT16.risers + 1):
    COURSES[f"flight16-up-{_n}"] = FlightCourse(
        FLIGHT16.rise_m, FLIGHT16.risers, edge_x=UP_EDGE_X, tread_m=FLIGHT16.tread_m,
        flight=FLIGHT16, goal_levels=_n, **_FLAGS,
    )  # fmt: skip
    COURSES[f"flight16-down-{_n}"] = FlightCourse(
        FLIGHT16.rise_m, FLIGHT16.risers, edge_x=DOWN_EDGE_X, tread_m=FLIGHT16.tread_m,
        descending=True, flight=FLIGHT16, goal_levels=_n, **_FLAGS,
    )  # fmt: skip
# Backwards descent: the ascent course, robot on the landing facing away from the stairs.
COURSES["flight16-back-8"] = FlightCourse(
    FLIGHT16.rise_m, FLIGHT16.risers, edge_x=BACK_EDGE_X, tread_m=FLIGHT16.tread_m,
    flight=FLIGHT16, goal_levels=FLIGHT16.risers, start_level=FLIGHT16.risers, **_FLAGS,
)  # fmt: skip
FLIGHT16_UP = f"flight16-up-{FLIGHT16.risers}"
FLIGHT16_DOWN = f"flight16-down-{FLIGHT16.risers}"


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


class FlightEnv(LocomotionEnv):
    """Flight course physics; ``reset`` samples the robot and stair variation."""

    def __init__(self, course: str, *, randomize: bool = True,
                 randomization: FlightRandomization | None = None,
                 com_forward_m: float | None = None, supply_v: float | None = None):  # fmt: skip
        self.randomization = randomization or FlightRandomization()
        self.fixed_com = com_forward_m
        self.fixed_supply_v = supply_v
        super().__init__(course, randomize=randomize, episode_steps=10**9)
        self._base_id = self.model.body("base").id
        self._nominal_ipos = self.model.body_ipos[self._base_id].copy()
        self._terrain_geom_ids = [self.model.geom(n).id for n in self.course.terrain_names]
        self._nominal_geom_pos = self.model.geom_pos.copy()
        self._nominal_geom_size = self.model.geom_size.copy()
        self.sample = {}

    def _model_xml(self) -> str:
        xml = apply_knee_stops(self.course.scene(self.config))
        return add_leg_contacts(xml, self.course.terrain_names)

    def _observation(self) -> np.ndarray:
        return Meta1Env._observation(self)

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
        self.sample = sample
        return self._observation(), info | {"sample": sample}
