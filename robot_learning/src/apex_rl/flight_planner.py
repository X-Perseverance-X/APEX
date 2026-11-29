"""Plan a whole straight flight one leg at a time. Simulation only.

Extends the periodic feasibility search of ``tools/stair_gait_search.py`` to a
start-to-goal plan with every detail the executor needs:

* the flight in an "up frame": first riser nosing at x = 0, level ``L``
  spans ``[(L-1)·tread, L·tread)``, height ``rise·clip(L, 0, risers)``; the
  floor and the landing are ordinary levels without a riser between them;
* a state is (level, position on the tread) for the front, middle and rear
  leg pair; a move carries one pair forward (right leg, then left leg);
* every single-leg lift is accepted only if a body pose ``(x, y, z, pitch)``
  holds the five planted soles (reach and joint margin, centre of mass inside
  the support polygon, joint torque, femur/tibia and chassis clearance to the
  steps) for **every** centre-of-mass position in ``com_shifts`` (the real
  robot's centre of mass is only known to lie in a range), and the swing path
  is reachable and clear of the risers over its whole length, possibly with
  the body moving to a second checked pose while the foot hovers;
* A* over states (cost: moves; heuristic: levels still to climb).

Descending facing downhill is the time reverse of the ascent of the robot
mirrored front-to-back (see ``stair_gait_search.py``); :func:`descent_plan`
plans that ascent and reverses it.
"""

from __future__ import annotations

import heapq
import itertools
import math
import time
from dataclasses import dataclass, field

import numpy as np

from .ascent_planner import NEIGHBOUR_GAP, check_stance, check_swing, rotation, swing_path
from .staged_ascent import CHASSIS_BOTTOM

MIRROR = [2, 1, 0, 5, 4, 3]  # front <-> rear when x is mirrored
FRACS = (0.1, 0.3, 0.5, 0.7, 0.9)
PAIR_Y = (0.205, 0.245, 0.205)  # front, middle, rear |y| of the planned soles
POSE_GRID = list(
    itertools.product(
        np.arange(-0.12, 0.121, 0.03), np.arange(0.06, 0.30, 0.03), np.radians(np.arange(0, 45, 5))
    )
)
SWING_VARIANTS = list(itertools.product((0.03, 0.06), (0.0, 0.03), (0.026, 0.04)))
TWO_POSE_VARIANTS = list(itertools.product((0.03, 0.06), (0.0, 0.03, 0.06), (0.026, 0.04)))
SPLITS = (3, 5, 7, 9)


@dataclass
class RobotModel:
    """What the static checks need from the simulated robot."""

    geom: object  # ascent_planner.LegGeometry
    torque: np.ndarray  # (18,) planning torque limit, N·m
    com_variants: list  # body-frame centre-of-mass positions that must all hold
    weight: float  # N
    chassis: np.ndarray = field(default_factory=lambda: CHASSIS_BOTTOM.copy())
    # Height of the foot point (link end) above the tread when it stands;
    # ``geom.radius`` stays the horizontal footprint. None: the same.
    sole: float | None = None

    def mirrored(self) -> RobotModel:
        flip = np.array([-1.0, 1.0, 1.0])
        return RobotModel(
            self.geom,
            self.torque.reshape(6, 3)[MIRROR].reshape(-1),
            [c * flip for c in self.com_variants],
            self.weight,
            self.chassis * flip,
            self.sole,
        )


@dataclass(frozen=True)
class Stairs:
    rise: float = 0.16
    tread: float = 0.265
    risers: int = 8
    nose: float = 0.015  # riser face behind the nosing edge

    def edge(self, level: int) -> float:
        return (level - 1) * self.tread

    def height(self, level: int) -> float:
        return self.rise * min(max(level, 0), self.risers)

    @property
    def steps(self):
        return [(self.edge(k), self.rise * k) for k in range(1, self.risers + 1)]


class FlightPlanner:
    def __init__(self, stairs: Stairs, robot: RobotModel, *, log=print, com_inset=None,
                 torque_use=None, two_pose=True, gather_cost=0.0):  # fmt: skip
        self.two_pose = two_pose
        # Extra search cost of a state with all three pairs on one stair tread
        # (cramped: six soles on 26 cm); floor and landing are exempt.
        self.gather_cost = gather_cost
        self.margins = {}
        if com_inset is not None:
            self.margins["com_inset"] = com_inset
        if torque_use is not None:
            self.margins["torque_use"] = torque_use
        self.s = stairs
        self.r = robot
        self.R = robot.geom.radius  # horizontal footprint of a sole
        self.Rz = robot.geom.radius if robot.sole is None else robot.sole  # foot point height
        self.steps = stairs.steps
        self.log = log
        self.stand_cache = {}
        self.move_cache = {}
        self.checked = 0

    # ----------------------------------------------------------- geometry
    def x_of(self, level, frac):
        lo = self.s.edge(level) + self.R + 0.007
        hi = self.s.edge(level + 1) + self.s.nose - self.R - 0.015
        return lo + frac * (hi - lo)

    def foot(self, level, fi, side, pair):
        return np.array(
            [self.x_of(level, FRACS[fi]), side * PAIR_Y[pair], self.s.height(level) + self.Rz - 0.0015]
        )

    def feet_of(self, state, moved=None):
        out = np.zeros((6, 3))
        for pair, (lv, fi) in enumerate(state):
            out[pair] = self.foot(lv, fi, -1, pair)
            out[3 + pair] = self.foot(lv, fi, 1, pair)
        if moved is not None:
            pair, (lv, fi) = moved
            out[pair] = self.foot(lv, fi, -1, pair)
        return out

    def chassis_clear(self, body, pitch):
        world = self.r.chassis @ rotation(pitch).T + body
        for e, t in self.steps:
            if np.any((world[:, 0] >= e - 0.004) & (world[:, 2] < t + 0.010)):
                return False
        return True

    def stance_ok(self, feet, stance, body, pitch, **margins):
        """Every centre-of-mass variant must hold (reach, CoM, torque, links).

        ``margins`` (``com_inset``, ``torque_use``) tighten the checks.
        """
        r = self.r
        self.checked += 1
        margins = self.margins | margins
        for com in r.com_variants:
            if not check_stance(
                r.geom, r.torque, feet, stance, body, pitch, com, r.weight, self.steps, **margins
            ).feasible:
                return False
        return True

    def _edge_for(self, landing):
        level = round((landing[2] - self.Rz + 0.0015) / self.s.rise)
        return self.s.edge(level)

    # -------------------------------------------------------------- poses
    def holds(self, feet, stance, swing=None, prefer=None):
        """A pose (and swing) for a stance, or None. Returns a detail dict.

        ``prefer=(body, pitch)``: try the poses nearest to it first (the body
        then moves as little as possible), otherwise in grid order.
        """
        centre = feet[stance].mean(axis=0)
        lateral = (0.0,) if swing is None else (0.0, 0.03, 0.06)
        side = 0.0 if swing is None else (-1.0 if swing[0] < 3 else 1.0)
        poses = [
            (np.array([centre[0] + bx, -side * dy, centre[2] + h]), p)
            for (bx, h, p), dy in itertools.product(POSE_GRID, lateral)
        ]
        if prefer is not None:
            ref, ref_pitch = np.asarray(prefer[0], float), float(prefer[1])
            poses.sort(key=lambda q: float(np.linalg.norm(q[0] - ref)) + 0.2 * abs(q[1] - ref_pitch))
        for body, p in poses:
            if not self.chassis_clear(body, p):
                continue
            if not self.stance_ok(feet, stance, body, p):
                continue
            if swing is None:
                return {"body": body, "pitch": p}
            leg, landing = swing
            crossing = feet[leg, 2] < landing[2] - 0.05
            edge = self._edge_for(landing) if crossing else None
            nb = feet[[n for n in (leg - 1, leg + 1) if 0 <= n < 6 and n // 3 == leg // 3]]
            for retreat, bulge, clr in SWING_VARIANTS:
                if not crossing and (retreat != 0.03 or bulge or clr != 0.026):
                    continue
                crest = landing[2] + clr if crossing else max(landing[2], feet[leg, 2]) + 0.03
                path, _ = swing_path(
                    feet[leg], landing, crest, edge, self.R, retreat=retreat, bulge=bulge
                )
                if check_swing(self.r.geom, leg, path, body, p, nb, self.steps).feasible:
                    return {
                        "type": "single", "body": body, "pitch": p, "path": path,
                        "crest": crest, "edge": edge, "retreat": retreat, "bulge": bulge,
                    }  # fmt: skip
        return None

    def holds_two_pose(self, feet, stance, leg, landing):
        centre = feet[stance].mean(axis=0)
        side = -1.0 if leg < 3 else 1.0
        poses = []
        for (bx, h, p), dy in itertools.product(POSE_GRID, (0.0, 0.03, 0.06)):
            body = np.array([centre[0] + bx, -side * dy, centre[2] + h])
            if self.chassis_clear(body, p) and self.stance_ok(feet, stance, body, p):
                poses.append((body, p))
        if not poses:
            return None
        edge = self._edge_for(landing)
        nb = feet[[n for n in (leg - 1, leg + 1) if 0 <= n < 6 and n // 3 == leg // 3]]
        geom = self.r.geom
        for retreat, bulge, clr in TWO_POSE_VARIANTS:
            crest = landing[2] + clr
            path, _ = swing_path(feet[leg], landing, crest, edge, self.R, retreat=retreat, bulge=bulge)
            for split in SPLITS:
                first = [
                    q for q in poses
                    if check_swing(geom, leg, path[: split + 1], q[0], q[1], nb, self.steps).feasible
                ]  # fmt: skip
                if not first:
                    continue
                rest = [
                    q for q in poses
                    if check_swing(geom, leg, path[split:], q[0], q[1], nb, self.steps).feasible
                ]  # fmt: skip
                for a in first[:25]:
                    for b in rest[:25]:
                        mid, mp = 0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])
                        if self.chassis_clear(mid, mp) and self.stance_ok(feet, stance, mid, mp):
                            return {
                                "type": "two", "body": a[0], "pitch": a[1], "body2": b[0],
                                "pitch2": b[1], "split": split, "path": path, "crest": crest,
                                "edge": edge, "retreat": retreat, "bulge": bulge,
                            }  # fmt: skip
        return None

    @staticmethod
    def neighbour_ok(feet, leg, landing):
        same = [i for i in range(6) if i != leg and abs(feet[i, 2] - landing[2]) < 0.05]
        return not same or np.linalg.norm(feet[same, :2] - landing[:2], axis=1).min() >= NEIGHBOUR_GAP

    # ------------------------------------------------------ cached states
    def _key(self, state):
        base = min(lv for lv, _ in state)
        sig = tuple(round(self.s.height(base + k) - self.s.height(base), 4) for k in range(-1, 6))
        return tuple((lv - base, fi) for lv, fi in state), sig, base

    def _shift(self, base):
        return np.array([self.s.edge(base), 0.0, self.s.height(base)])

    def stand(self, state):
        key, sig, base = self._key(state)
        k = (key, sig)
        if k not in self.stand_cache:
            out = self.holds(self.feet_of(state), np.ones(6, bool))
            if out is not None:
                out = {"body": out["body"] - self._shift(base), "pitch": out["pitch"]}
            self.stand_cache[k] = out
        out = self.stand_cache[k]
        if out is None:
            return None
        return {"body": out["body"] + self._shift(base), "pitch": out["pitch"]}

    def move(self, state, pair, target):
        """Details for both legs of a pair move, or None. Cached in relative coordinates."""
        key, sig, base = self._key(state)
        k = (key, sig, pair, (target[0] - base, target[1]))
        if k not in self.move_cache:
            self.move_cache[k] = self._move(state, pair, target, base)
        rel = self.move_cache[k]
        if rel is None:
            return None
        shift = self._shift(base)
        out = []
        for leg_plan in rel:
            p = dict(leg_plan)
            for name in ("body", "body2", "lift_off", "landing"):
                if name in p:
                    p[name] = p[name] + shift
            p["path"] = p["path"] + shift
            p["feet"] = p["feet"] + shift
            if p.get("edge") is not None:
                p["edge"] = p["edge"] + shift[0]
            out.append(p)
        return out

    def _move(self, state, pair, target, base):
        feet = self.feet_of(state)
        shift = self._shift(base)
        legs = []
        for leg, before in ((pair, feet), (3 + pair, self.feet_of(state, moved=(pair, target)))):
            side = -1 if leg < 3 else 1
            landing = self.foot(target[0], target[1], side, pair)
            stance = np.ones(6, bool)
            stance[leg] = False
            if not self.neighbour_ok(before, leg, landing):
                return None
            detail = self.holds(before, stance, (leg, landing))
            if detail is None and self.two_pose and landing[2] > before[leg, 2] + 0.05:
                detail = self.holds_two_pose(before, stance, leg, landing)
            if detail is None:
                return None
            detail = dict(detail)
            detail.update(leg=leg, lift_off=before[leg].copy(), landing=landing, feet=before.copy())
            # store relative to the state's base level
            for name in ("body", "body2", "lift_off", "landing"):
                if name in detail:
                    detail[name] = detail[name] - shift
            detail["path"] = detail["path"] - shift
            detail["feet"] = detail["feet"] - shift
            if detail.get("edge") is not None:
                detail["edge"] = detail["edge"] - shift[0]
            legs.append(detail)
        return legs

    # ------------------------------------------------------------- search
    def x_state(self, state):
        return [self.x_of(lv, FRACS[fi]) for lv, fi in state]

    def successors(self, state, max_spread=0.75):
        for pair in range(3):
            lv, fi = state[pair]
            for nlv in (lv, lv + 1):
                for nfi in range(len(FRACS)):
                    if (nlv, nfi) == (lv, fi) or (nlv == lv and nfi < fi):
                        continue
                    new = list(state)
                    new[pair] = (nlv, nfi)
                    new = tuple(new)
                    xs = self.x_state(new)
                    if not (xs[0] > xs[1] > xs[2]) or xs[0] - xs[2] > max_spread:
                        continue
                    yield new, pair, (nlv, nfi)

    def state_cost(self, state):
        levels = {lv for lv, _ in state}
        if len(levels) == 1 and 1 <= next(iter(levels)) <= self.s.risers - 1:
            return self.gather_cost
        return 0.0

    @staticmethod
    def heuristic(state, goal):
        """Moves still needed: one per level a pair must climb (or one slide)."""
        if isinstance(goal, int):
            return sum(max(0, goal - lv) for lv, _ in state)
        if isinstance(goal, frozenset):  # any of these states; levels to climb, per pair
            low = [min(g[i][0] for g in goal) for i in range(3)]
            return sum(max(0, m - lv) for (lv, _), m in zip(state, low))
        h = 0
        for (lv, fi), (glv, gfi) in zip(state, goal):
            if glv < lv or (glv == lv and gfi < fi):
                return math.inf  # moves never go backwards
            h += glv - lv if glv > lv else int(gfi != fi)
        return h

    @staticmethod
    def reached(state, goal):
        if isinstance(goal, int):
            return all(lv >= goal for lv, _ in state)
        if isinstance(goal, frozenset):
            return tuple(state) in goal
        return tuple(state) == tuple(goal)

    def search(self, start, goal, *, budget_s=3600.0):
        """Lazy A*: an edge's static checks run only when it is popped.

        ``goal`` is a level every pair must reach, or an exact state.
        """
        t0 = time.time()
        start = tuple(tuple(p) for p in start)
        if isinstance(goal, (set, frozenset)):
            goal = frozenset(tuple(tuple(p) for p in g) for g in goal)
        elif not isinstance(goal, int):
            goal = tuple(tuple(p) for p in goal)
        if self.stand(start) is None:
            raise ValueError("start state does not stand")
        counter = itertools.count()
        frontier = [(self.heuristic(start, goal), 0, next(counter), start, None, None, None)]
        parent = {}
        pushed = set()
        while frontier:
            f, g, _, state, prev, pair, target = heapq.heappop(frontier)
            if prev is not None:
                if state in parent:
                    continue
                if self.stand(state) is None or self.move(prev, pair, target) is None:
                    continue
                parent[state] = (prev, pair, target)
            else:
                parent[state] = None
            if self.reached(state, goal):
                return self._unwind(parent, state), time.time() - t0
            if time.time() - t0 > budget_s:
                break
            for nxt, p, tgt in self.successors(state):
                if nxt in parent:
                    continue
                ng = g + 1 + self.state_cost(nxt)
                h = self.heuristic(nxt, goal)
                if h == math.inf:
                    continue
                # Edges are verified only when popped, so an unverified cheaper
                # edge must not hide an equally cheap alternative.
                edge = (state, p, tgt)
                if edge in pushed:
                    continue
                pushed.add(edge)
                heapq.heappush(
                    frontier,
                    (ng + h, ng, next(counter), nxt, state, p, tgt),
                )
            if len(parent) % 200 == 0:
                self.log(
                    f"  A*: {len(parent)} states, {len(self.move_cache)} moves checked, "
                    f"{time.time() - t0:.0f}s"
                )
        return None, time.time() - t0

    def _unwind(self, parent, state):
        chain = [state]
        moves = []
        while parent[state] is not None:
            prev, pair, target = parent[state]
            moves.append((prev, pair, target))
            state = prev
            chain.append(state)
        chain.reverse()
        moves.reverse()
        return {"states": chain, "moves": moves}

    # ---------------------------------------------------------- details
    def detailed(self, result):
        """Expand a search result into leg-by-leg plan steps (up frame)."""
        steps = []
        for prev, pair, target in result["moves"]:
            for leg_plan in self.move(prev, pair, target):
                steps.append(leg_plan)
        return steps


# ------------------------------------------------------------------- frames
def reverse_mirrored(steps, mirror_c):
    """Turn the mirrored robot's ascent into the real robot's descent.

    Time reversal swaps lift-off and landing and reverses each swing; the x
    mirror maps up-frame x to ``mirror_c - x``, flips pitch and swaps the legs
    front-to-back.
    """

    def mx(p):
        q = np.array(p, dtype=float).copy()
        q[..., 0] = mirror_c - q[..., 0]
        return q

    out = []
    for st in reversed(steps):
        leg = MIRROR[st["leg"]]
        feet_after = st["feet"].copy()
        feet_after[st["leg"]] = st["landing"]
        new = {
            "leg": leg,
            "type": st["type"],
            "lift_off": mx(st["landing"]),
            "landing": mx(st["lift_off"]),
            "path": mx(st["path"][::-1]),
            "feet": mx(feet_after[MIRROR]),
            "edge": None if st.get("edge") is None else mirror_c - st["edge"],
            "crest": st["crest"],
            "retreat": st["retreat"],
            "bulge": st["bulge"],
        }
        if st["type"] == "two":
            # Reversed: start at the second pose, hover, finish at the first.
            new.update(
                body=mx(st["body2"]), pitch=-st["pitch2"], body2=mx(st["body"]),
                pitch2=-st["pitch"], split=len(st["path"]) - 1 - st["split"],
            )  # fmt: skip
        else:
            new.update(body=mx(st["body"]), pitch=-st["pitch"])
        out.append(new)
    return out
