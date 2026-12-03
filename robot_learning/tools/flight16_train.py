"""Train the 16 cm stair sequence step by step against randomised robots, watchable live.

The plan (``flight16_plan.py``) fixes which leg goes where; what decides
whether the real robot gets through is the body pose held while each leg is
in the air (servo torque reserve, centre-of-mass margin, tipping). Training
chooses that pose per step with the simulation in the loop:

1. ``--workers`` simulated robots, each with its own build: centre of mass
   spread over ``--com-range`` (default 0-5 cm ahead of the body centre),
   battery voltage under load spread over ``--volts-range`` (7.0-8.2 V),
   random friction, chassis mass, per-servo strength, stair errors and start
   placement. All play the same open-loop sequence, chunk by chunk (one plan
   step per chunk), each from its own state.
2. For every plan step, candidate poses are ranked by the static checks
   (worst joint torque over the centre-of-mass range, centre-of-mass margin
   inside the support polygon, little body motion); the plan's own pose is
   the last candidate. A candidate is accepted when no robot tilts more than
   ``--accept-deg`` from the planned attitude, nothing touches the chassis,
   and every robot stands on all six legs again afterwards. Otherwise every
   robot rewinds and the next candidate is tried; if none passes, a local
   search moves the best one in body x/z/pitch/y, judged in the simulation
   (``--search-iters``). A step no pose passes is kept with its least bad
   pose and reported as weak; a robot that clearly failed it is dropped.
3. Then the complete sequence is validated from scratch on held-out robots.

Two variants, trained separately (each writes its own sequence):

  --variant up    floor -> top landing, facing up the stairs
  --variant back  top landing -> floor walking backwards (still facing up the
                  stairs): the ascent's steps undone in reverse order, each leg
                  travelling its swing path backwards, with its own poses

Live view (another terminal, while this runs):

    python robot_learning/tools/flight16_watch.py

Outputs in ``runs/flight16/``: ``sequence-<variant>.json`` (frames for the
exporter), ``train-<variant>/poses.json`` (chosen poses) and
``train-<variant>/report.json`` (per-step tries, validation); live files in
``runs/flight16/live/``.
"""

from __future__ import annotations

import argparse
import itertools
import json
import multiprocessing as mp
import multiprocessing.connection
import queue
import sys
import threading
import time
from pathlib import Path

import numpy as np

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS))

RUNS = TOOLS.parents[0] / "runs" / "flight16"
LIVE = RUNS / "live"
from apex_rl.flight16 import FLIGHT16_BACK as COURSE_BACK, FLIGHT16_UP as COURSE_UP  # noqa: E402
GRID = list(
    itertools.product(
        np.arange(-0.12, 0.1201, 0.02),
        np.arange(0.06, 0.3001, 0.02),
        np.radians(np.arange(0.0, 42.6, 2.5)),
        (0.0, 0.03, 0.06),
    )
)


# --------------------------------------------------------------- workers
def worker_main(conn, poses, wid, seed, com, volts, course, tick_every):
    from apex_rl.flight16 import FlightEnv
    from apex_rl.flight_sequence import SequenceRunner, run_sequence

    env = runner = None
    episode = 0
    progress0 = 0.0

    def tick(runner_or_none, label, data=None):
        d = env.data
        try:
            poses.put_nowait({
                "wid": wid, "pose": np.round(d.qpos, 4).tolist(), "episode_id": episode,
                "progress_m": round(float(d.qpos[0]) - progress0, 3), "label": label,
            })  # fmt: skip
        except queue.Full:
            pass

    def make(course, ep_seed, fixed_com, fixed_v=None):
        nonlocal env, runner, progress0
        env = FlightEnv(course, randomize=True, com_forward_m=fixed_com, supply_v=fixed_v)
        env.reset(seed=ep_seed)
        runner = SequenceRunner(env)
        progress0 = float(env.data.qpos[0])
        return env.sample

    sample = make(course, seed, com, volts)
    conn.send(sample)
    while True:
        cmd, *args = conn.recv()
        if cmd == "run":
            (frames,) = args
            conn.send(runner.run(frames, on_tick=tick, tick_every=tick_every))
        elif cmd == "commit":
            runner.commit()
            conn.send(True)
        elif cmd == "rewind":
            runner.rewind()
            conn.send(True)
        elif cmd == "episode":
            course, ep_seed, frames, goal, ep_com, ep_v = args
            episode += 1
            sample = make(course, ep_seed, ep_com, ep_v)

            def on_tick(step, index, label, metrics):
                tick(None, label)

            m = run_sequence(env, frames, goal_level=goal, on_tick=on_tick, tick_every=tick_every)
            m["seed"], m["sample"] = ep_seed, sample
            conn.send(m)
        elif cmd == "stop":
            conn.send(True)
            return


class Fleet:
    def __init__(self, seeds, coms, volts, course, tick_every=10):
        ctx = mp.get_context("spawn")
        self.poses = ctx.Queue(maxsize=2000)
        self.conns, self.procs = [], []
        for wid, (seed, com, v) in enumerate(zip(seeds, coms, volts)):
            parent, child = ctx.Pipe()
            proc = ctx.Process(target=worker_main, args=(child, self.poses, wid, seed, com, v, course,
                                                         tick_every),
                               daemon=True)  # fmt: skip
            proc.start()
            self.conns.append(parent)
            self.procs.append(proc)
        self.samples = [c.recv() for c in self.conns]

    def call(self, cmd, *args, only=None):
        targets = list(range(len(self.conns))) if only is None else only
        for i in targets:
            self.conns[i].send((cmd, *args))
        return [self.conns[i].recv() for i in targets]

    def episodes(self, jobs):
        """jobs: list of (course, seed, frames, goal); spread over the workers."""
        results, pending = [None] * len(jobs), {}
        todo = list(enumerate(jobs))
        free = list(range(len(self.conns)))
        while todo or pending:
            while todo and free:
                i, job = todo.pop(0)
                w = free.pop(0)
                self.conns[w].send(("episode", *job))
                pending[w] = i
            ready = mp.connection.wait([self.conns[w] for w in pending])
            for conn in ready:
                w = self.conns.index(conn)
                results[pending.pop(w)] = conn.recv()
                free.append(w)
                yield results, pending
        return

    def close(self):
        try:
            self.call("stop")
        except (EOFError, BrokenPipeError, OSError):
            pass
        for p in self.procs:
            p.join(timeout=5)


class LiveWriter(threading.Thread):
    """Drains the workers' pose queue into ``tracks.jsonl`` for ``course-watch --live``."""

    def __init__(self, fleet, stage, status):
        super().__init__(daemon=True)
        self.fleet, self.stage, self.status = fleet, stage, status
        self.latest = {}
        self.stop = threading.Event()

    def run(self):
        tick = 0
        path = self.stage / "tracks.jsonl"
        next_write = 0.0
        while not self.stop.is_set():
            try:
                row = self.fleet.poses.get(timeout=0.1)
            except queue.Empty:
                row = None
            if row is not None:
                st = self.status.get(row["wid"], {})
                self.latest[str(row["wid"])] = {
                    "pose": row["pose"], "episode_id": row["episode_id"], "episode_step": tick,
                    "progress_m": row["progress_m"], "touchdowns": st.get("accepted", 0),
                    "fallen": st.get("fallen", False), "success": st.get("success", False),
                    "gait": row["label"] + st.get("note", ""),
                }  # fmt: skip
            now = time.monotonic()
            if self.latest and now >= next_write:
                tick += 1
                with path.open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps({"tick": tick, "workers": self.latest},
                                            separators=(",", ":")) + "\n")  # fmt: skip
                next_write = now + 0.15


def log_iteration(stage, row, state):
    state["iteration"] += 1
    now = time.monotonic()
    row = {"iteration": state["iteration"], "transitions": state["sim_steps"],
           "transitions_s": state["sim_steps"] / max(now - state["t0"], 1e-3)} | row  # fmt: skip
    with (stage / "iterations.jsonl").open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(row) + "\n")


# ------------------------------------------------------------ candidates
def pose_cost(b, p, ref):
    rb, rp = ref
    return float(abs(b[0] - rb[0]) + abs(b[1] - rb[1]) + 1.5 * abs(b[2] - rb[2]) + 0.25 * abs(p - rp))


def static_scores(frame, robot, feet_p, stance, centre, side, margins):
    """(score_parts, body, pitch) for every grid pose that passes the plan's checks."""
    from apex_rl.ascent_planner import check_stance

    planner = frame.planner
    out = []
    for bx, h, p, dy in GRID:
        body = np.array([centre[0] + bx, -side * dy, centre[2] + h])
        if not planner.chassis_clear(body, p):
            continue
        worst, com_margin, ok = 0.0, 1.0, True
        for com in robot.com_variants:
            c = check_stance(robot.geom, robot.torque, feet_p, stance, body, p, com, robot.weight,
                             planner.steps, **margins)  # fmt: skip
            if not c.feasible:
                ok = False
                break
            worst, com_margin = max(worst, c.torque_ratio), min(com_margin, c.com_margin)
        if ok:
            out.append((worst, com_margin, body, p))
    return out


def rank(entries, ref, motion_weight):
    def score(e):
        worst, com_margin, body, p = e
        return worst + 2.0 * max(0.0, 0.07 - com_margin) + motion_weight * pose_cost(body, p, ref)

    return sorted(entries, key=score), score


def diverse(items, key_pose, limit):
    picked = []
    for item in items:
        b, p = key_pose(item)
        if all(np.abs(b - pb).sum() > 0.015 or abs(p - pp) > np.radians(4) for pb, pp in
               (key_pose(x) for x in picked)):  # fmt: skip
            picked.append(item)
        if len(picked) >= limit:
            break
    return picked


def candidates(builder, st, frame, robot, n, motion_weight):
    """Up to ``n`` step variants (course frame), best static score first."""
    from apex_rl.ascent_planner import check_swing

    body, pitch, feet = builder.state
    leg = st["leg"]
    pf = frame.feet(feet)
    pleg = frame.leg(leg)
    stance = np.ones(6, bool)
    stance[pleg] = False
    centre = pf[stance].mean(axis=0)
    side = -1.0 if pleg < 3 else 1.0
    nb = pf[[k for k in (pleg - 1, pleg + 1) if 0 <= k < 6 and k // 3 == pleg // 3]]
    path = frame.pts(builder.raised_path(st["path"]))
    margins = {"com_inset": 0.02, "torque_use": 1.15}
    entries = static_scores(frame, robot, pf, stance, centre, side, margins)
    ref = (frame.pts(body), frame.pitch(pitch))
    ordered, score = rank(entries, ref, motion_weight)
    planner, geom = frame.planner, frame.geom
    out = []
    if st["type"] == "single":
        good = (e for e in ordered
                if check_swing(geom, pleg, path, e[2], e[3], nb, planner.steps).feasible)  # fmt: skip
        for e in diverse(good, lambda e: (e[2], e[3]), n):
            new = dict(st)
            new["body"], new["pitch"] = frame.back(e[2]), frame.pitch(e[3])
            new["static"] = {"torque": round(e[0], 3), "com_margin": round(e[1], 4)}
            out.append((score(e), new))
    else:
        split = int(st["split"])
        first = diverse((e for e in ordered if check_swing(geom, pleg, path[: split + 1], e[2], e[3], nb,
                                                          planner.steps).feasible),
                        lambda e: (e[2], e[3]), 4)  # fmt: skip
        rest = diverse((e for e in ordered if check_swing(geom, pleg, path[split:], e[2], e[3], nb,
                                                         planner.steps).feasible),
                       lambda e: (e[2], e[3]), 4)  # fmt: skip
        pairs = []
        for a, b in itertools.product(first, rest):
            mid, mp_ = 0.5 * (a[2] + b[2]), 0.5 * (a[3] + b[3])
            if planner.chassis_clear(mid, mp_) and planner.stance_ok(pf, stance, mid, mp_, **margins):
                pairs.append((max(score(a), score(b)) + motion_weight * pose_cost(b[2], b[3], (a[2], a[3])),
                              a, b))  # fmt: skip
        pairs.sort(key=lambda x: x[0])
        for value, a, b in pairs[:n]:
            new = dict(st)
            new["body"], new["pitch"] = frame.back(a[2]), frame.pitch(a[3])
            new["body2"], new["pitch2"] = frame.back(b[2]), frame.pitch(b[3])
            new["static"] = {"torque": round(max(a[0], b[0]), 3),
                             "com_margin": round(min(a[1], b[1]), 4)}  # fmt: skip
            out.append((value, new))
    out.append((float("inf"), dict(st) | {"static": {"planned": True}}))  # the plan's own pose
    return out


def static_ok(builder, cand, frame):
    """Relaxed static checks for a locally searched pose (the simulation judges it)."""
    from apex_rl.ascent_planner import check_swing

    _, _, feet = builder.state
    leg = cand["leg"]
    pf, pleg = frame.feet(feet), frame.leg(leg)
    stance = np.ones(6, bool)
    stance[pleg] = False
    nb = pf[[k for k in (pleg - 1, pleg + 1) if 0 <= k < 6 and k // 3 == pleg // 3]]
    path = frame.pts(builder.raised_path(cand["path"]))
    planner, relaxed = frame.planner, {"com_inset": 0.01, "torque_use": 1.3}
    poses = [(frame.pts(cand["body"]), frame.pitch(cand["pitch"]))]
    parts = [path]
    if cand["type"] == "two":
        split = int(cand["split"])
        poses.append((frame.pts(cand["body2"]), frame.pitch(cand["pitch2"])))
        parts = [path[: split + 1], path[split:]]
        poses.append((0.5 * (poses[0][0] + poses[1][0]), 0.5 * (poses[0][1] + poses[1][1])))
    for i, (b, p) in enumerate(poses):
        if not planner.chassis_clear(b, p) or not planner.stance_ok(pf, stance, b, p, **relaxed):
            return False
        if i < len(parts) and not check_swing(frame.geom, pleg, parts[i], b, p, nb, planner.steps).feasible:
            return False
    return True


def perturb(cand, name, amount):
    new = dict(cand)
    delta = {"dx": (amount, 0, 0), "dy": (0, amount, 0), "dz": (0, 0, amount)}.get(name)
    for b, p in (("body", "pitch"), ("body2", "pitch2")):
        if b not in new:
            continue
        if delta is not None:
            new[b] = np.asarray(new[b], float) + np.asarray(delta, float)
        else:
            new[p] = float(new[p]) + amount
    new["static"] = {"search": f"{name}{amount:+.3f}", "from": cand.get("static")}
    return new


def local_search(cand, worst, evaluate, valid, iters, rewind):
    """Coordinate search on body x/z/pitch/y, judged by the worst tilt over the workers."""
    steps = {"dz": 0.02, "dx": 0.015, "dp": np.radians(3.0), "dy": 0.02}
    cur, cur_w, scale, used = cand, worst, 1.0, 0
    while used < iters:
        improved = False
        for name, sign in itertools.product(steps, (1.0, -1.0)):
            new = perturb(cur, name, sign * steps[name] * scale)
            if not valid(new):
                continue
            used += 1
            ok, w, res = evaluate(new, used)
            if ok:
                return True, new, w, res
            rewind()
            if w < cur_w - 0.3:
                cur, cur_w, improved = new, w, True
                break
            if used >= iters:
                break
        if not improved:
            if scale < 0.6:
                break
            scale = 0.5
    return False, cur, cur_w, None


# ----------------------------------------------------------------- train
LIMITS = {"shin_n": 3.0, "interleg_n": 12.0}  # set from the command line


def judge(results, accept_deg, may_lift=None):
    """(accepted, score): score is the worst tilt (deg) plus penalties for a
    leg link other than the sole bearing on the stairs (the shin resting on a
    nosing) and for legs pressing on each other, in deg per N over the limit.

    Every sole must touch at the end of a step, except ``may_lift``: the leg
    the next step lifts may end the step resting just off the surface (six
    stiff legs share the weight unevenly; it is unloaded anyway next)."""
    shin = max(r.get("max_shin_load_n", 0.0) for r in results)
    between = max(r.get("max_interleg_n", 0.0) for r in results)
    worst = max(r["max_tilt_error_deg"] for r in results)
    score = (worst + 0.5 * max(0.0, shin - LIMITS["shin_n"])
             + 0.5 * max(0.0, between - LIMITS["interleg_n"]))  # fmt: skip
    ok = shin <= LIMITS["shin_n"] and between <= LIMITS["interleg_n"] and all(
        not r["fallen"] and r["max_tilt_error_deg"] < accept_deg and r["chassis_contact_s"] <= 0.2
        and (r["end_contacts"] >= 6 or (may_lift is not None and r.get("end_missing") == [may_lift]))
        and r["end_tilt_error_deg"] < 3.0
        for r in results
    )  # fmt: skip
    return bool(ok), float(score)


# Simulation robot model the sequence was trained on; the Pi player refuses
# sequences of older models (the 18 mm ball feet / straight-link model).
ROBOT_MODEL = "meta1-switchfoot-bowedlinks-2026-12-03"  # cap feet, 61 mm past the tip hole

CLAMP_MARGIN_DEG = 3.5  # the exporter requires 3 deg inside the firmware clamp


def clamp_margin(frames):
    from flight16_export import MAX_DEG, MIN_DEG, command_angles

    if not frames:
        return 90.0
    angles = np.array([command_angles(q) for _, q, _, _ in frames])
    return float(min((angles - MIN_DEG).min(), (MAX_DEG - angles).min()))


def snapshot(builder):
    return builder.state, len(builder.frames), builder.t, builder.unchecked_shifts


def restore(builder, snap):
    builder.state, n, builder.t, builder.unchecked_shifts = snap
    del builder.frames[n:]


def train(a):
    from flight16_sequence import Frame, make_checker_and_refoot
    from flight16_plan import robot_model

    from apex_rl.flight16 import UP_EDGE_X, FlightEnv
    from apex_rl.flight_sequence import LEGS6, SequenceBuilder, SequenceParams, stand_body, stand_feet

    up = a.variant == "up"
    LIMITS.update(shin_n=a.shin_max_n, interleg_n=a.interleg_max_n)
    course = COURSE_UP if up else COURSE_BACK
    plan_path = Path(a.plan) if Path(a.plan).exists() else RUNS / a.plan
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    env = FlightEnv(course, randomize=False)
    env.reset(seed=0)
    params = SequenceParams(speed_deg_s=a.speed or SequenceParams().speed_deg_s, settle_s=a.settle,
                            press_m=a.press)  # fmt: skip
    lo, hi = a.com_range
    com_static = [lo, 0.5 * (lo + hi), hi]  # the static checks hold for all three
    checker, refoot = make_checker_and_refoot(env, "up", com_static)
    frame = Frame(env, "up", com_static)
    robot = robot_model(env, com_static, 1.0)
    builder = SequenceBuilder(env, plan, params, checker=checker)

    coms = list(np.linspace(*a.com_range, a.workers))
    # Battery voltage under load spread over the workers too, interleaved so
    # both ends of the centre-of-mass range meet low and high voltages.
    vs = np.linspace(*a.volts_range, a.workers)
    order = [i // 2 if i % 2 == 0 else a.workers - 1 - i // 2 for i in range(a.workers)]
    volts = [float(vs[order.index(w)]) for w in range(a.workers)] if a.workers > 1 else [vs[0]]
    seeds = [a.seed + i for i in range(a.workers)]
    LIVE.mkdir(parents=True, exist_ok=True)
    for name in ("tracks.jsonl", "iterations.jsonl"):
        (LIVE / name).unlink(missing_ok=True)
    (LIVE / "manifest.json").write_text(json.dumps({
        "course": course, "envs": a.workers, "kind": f"flight16-train-{a.variant}",
        "started": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=2), encoding="utf-8")  # fmt: skip
    print(f"{a.variant}: {a.workers} workers, com {[round(c, 3) for c in coms]}, "
          f"V {[round(v, 2) for v in volts]}; starting…", flush=True)  # fmt: skip
    fleet = Fleet(seeds, coms, volts, course)
    status = {w: {"accepted": 0} for w in range(a.workers)}
    writer = LiveWriter(fleet, LIVE, status)
    writer.start()
    state = {"iteration": 0, "sim_steps": 0, "t0": time.monotonic()}
    for w, s in enumerate(fleet.samples):
        print(f"  worker {w + 1}: " + ", ".join(f"{k} {v}" for k, v in s.items() if "err" not in k),
              flush=True)  # fmt: skip
    report = {"workers": fleet.samples, "steps": []}

    active = list(range(a.workers))  # workers still on their feet

    def play(chunk):
        results = fleet.call("run", chunk, only=active)
        state["sim_steps"] += len(chunk) * 5 * len(active)
        return results

    def sync(cmd):
        fleet.call(cmd, only=active)

    try:
        body0 = stand_body(env, 0.0, env.course.start_height)
        builder.start(body0, 0.0, stand_feet(env, body0))
        if up:
            refoot(builder, builder.steps[0]["feet"], "start")
        else:
            # Top landing: the ascent's closing re-foot, backwards.
            last = builder.steps[-1]
            feet = np.asarray(last["feet"], float).copy()
            feet[last["leg"]] = np.asarray(last["path"], float)[-1]
            pose = (last["body2"], last["pitch2"]) if last["type"] == "two" else (last["body"], last["pitch"])
            scratch = SequenceBuilder(env, plan, params, checker=checker)
            scratch.start(pose[0], pose[1], feet)
            refoot(scratch, None, "end")
            builder.append_reversed(relabel(scratch.frames, "üst hazırlık"),
                                    (np.asarray(pose[0], float), float(pose[1]), feet))  # fmt: skip
        res = play(builder.frames)
        ok, worst = judge(res, a.accept_deg)
        print(f"start re-foot: {'ok' if ok else 'WEAK'} worst tilt {worst:.1f}° "
              + ("" if ok else str([(round(r["end_tilt_error_deg"], 1), r["end_contacts"],
                                     r["chassis_contact_s"]) for r in res])), flush=True)  # fmt: skip
        sync("commit")
        chosen = [None] * len(builder.steps)
        order = list(range(len(builder.steps))) if up else list(reversed(range(len(builder.steps))))
        step_fn = builder.plan_step if up else builder.plan_step_reverse
        for n_done, k in enumerate(order):
            st = builder.steps[k]
            if a.max_steps and n_done >= a.max_steps:
                print("--max-steps reached (test run, nothing saved)", flush=True)
                return
            t1 = time.time()
            following = order[n_done + 1] if n_done + 1 < len(order) else None
            next_leg = None if following is None else LEGS6[builder.steps[following]["leg"]]
            cands = candidates(builder, st, frame, robot, a.candidates, a.motion_weight)
            # Raised copies of the best candidates: a body low over the treads
            # lets a shin rest on a nosing, which the static checks (idealised
            # links) do not see but the simulation's CAD links do.
            raised = []
            for value, cand in cands[:3]:
                for dz in (0.02, 0.04):
                    up_cand = perturb(cand, "dz", dz)
                    if static_ok(builder, up_cand, frame):
                        raised.append((value, up_cand))
            cands = cands[:1] + raised[:2] + cands[1:3] + raised[2:] + cands[3:]
            snap = snapshot(builder)
            tried, best = [], None
            def attempt(cand, note, ci, force=False):
                restore(builder, snap)
                for w in active:
                    status[w]["note"] = note
                step_fn(k, cand)
                margin = clamp_margin(builder.frames[snap[1]:])
                if margin < CLAMP_MARGIN_DEG and not force:
                    # A joint would come too close to the firmware's 5-175 deg clamp
                    # (a fully stretched knee); not worth simulating.
                    tried.append({"candidate": ci, "static": cand.get("static"), "ok": False,
                                  "worst_tilt_deg": 99.0, "clamp_margin_deg": round(margin, 1)})  # fmt: skip
                    if a.verbose:
                        print(f"    {note.strip()}: clamp margin {margin:.1f}°", flush=True)
                    return False, 99.0, None
                res = play(builder.frames[snap[1]:])
                ok, worst = judge(res, a.accept_deg, next_leg)
                tried.append({"candidate": ci, "static": cand.get("static"), "worst_tilt_deg": round(worst, 2),
                              "ok": ok, "saturated_s": round(max(r["saturated_s"] for r in res), 2),
                              "min_contacts": min(r["min_contacts"] for r in res),
                              "per_worker": [round(r["max_tilt_error_deg"], 1) for r in res],
                              "end_contacts": [r["end_contacts"] for r in res],
                              "missing": [r.get("end_missing", []) for r in res],
                              "chassis_s": [round(r["chassis_contact_s"], 2) for r in res],
                              "shin_n": round(max(r["max_shin_load_n"] for r in res), 1),
                              "interleg_n": round(max(r["max_interleg_n"] for r in res), 1)})  # fmt: skip
                if a.verbose:
                    print(f"    {note.strip()}: {tried[-1]}", flush=True)
                return ok, worst, res

            for ci, (value, cand) in enumerate(cands):
                ok, worst, res = attempt(cand, f"  aday {ci + 1}/{len(cands)}", ci)
                if best is None or worst < best[0]:
                    best = (worst, ci, cand)
                if ok:
                    break
                sync("rewind")
            if not ok and a.search_iters:
                ok_s, cand_s, worst_s, res_s = local_search(
                    best[2], best[0], lambda c, i: attempt(c, f"  arama {i}/{a.search_iters}", -1),
                    lambda c: static_ok(builder, c, frame), a.search_iters, lambda: sync("rewind"),
                )  # fmt: skip
                if ok_s:
                    ok, cand, worst, res = True, cand_s, worst_s, res_s
                elif worst_s < best[0]:
                    best = (worst_s, -1, cand_s)
            if not ok:
                # Keep the least bad candidate: rebuild and replay it.
                sync("rewind")
                worst, ci, cand = best
                ok, worst, res = attempt(cand, "  en iyisi", ci, force=True)
                if clamp_margin(builder.frames[snap[1]:]) < CLAMP_MARGIN_DEG:
                    ok = False
                    print(f"    UYARI: adım {k + 1} firmware sınırına {CLAMP_MARGIN_DEG}° yakın", flush=True)
            sync("commit")
            dropped = []
            for w, r in zip(list(active), res):
                status[w]["accepted"] = k + 1
                status[w]["fallen"] = r["fallen"]
                if not ok and (r["fallen"] or r["max_tilt_error_deg"] >= 2 * a.accept_deg):
                    # This robot did not get through; judge the rest without it.
                    active.remove(w)
                    status[w]["note"] = "  DÜŞTÜ/TAKILDI"
                    dropped.append(w + 1)
            label = builder.frames[-1][3]
            entry = {"step": k + 1, "label": label, "leg": st["leg"], "type": st["type"], "accepted": ok,
                     "candidate": tried[-1]["candidate"] if ok else best[1],
                     "worst_tilt_deg": round(worst, 2), "tried": tried,
                     "max_servo_load": round(max(r["max_servo_load"] for r in res), 3),
                     "wall_s": round(time.time() - t1, 1), "dropped_workers": dropped}  # fmt: skip
            report["steps"].append(entry)
            chosen[k] = {key: (np.asarray(v).tolist() if isinstance(v, np.ndarray) else v)
                         for key, v in cand.items() if key in ("body", "pitch", "body2", "pitch2",
                                                               "static")}  # fmt: skip
            which = "arama" if entry["candidate"] < 0 else f"aday {entry['candidate'] + 1}/{len(cands)}"
            print(f"{n_done + 1:02d}/{len(builder.steps)} {label:<18} {'ok  ' if ok else 'ZAYIF'} "
                  f"{which}  skor {worst:4.1f}°  "
                  f"denenen {len(tried)}  {entry['wall_s']:.0f}s"
                  + (f"  ROBOT {dropped} ELENDİ" if dropped else ""), flush=True)  # fmt: skip
            if not active:
                raise RuntimeError("every training robot failed")
            log_iteration(LIVE, {"phase": "train", "step": k + 1, "accepted": ok,
                                 "worst_tilt_deg": round(worst, 2), "candidates_tried": len(tried),
                                 "success": float(ok), "fallen": float(any(r["fallen"] for r in res))},
                          state)  # fmt: skip
        snap = snapshot(builder)
        if up:
            refoot(builder, None, "end")
        else:
            # Floor: the ascent's opening re-foot, backwards.
            bottom = stand_body(env, env.course.edge_x - UP_EDGE_X, 0.0)
            scratch = SequenceBuilder(env, plan, params, checker=checker)
            scratch.start(bottom, 0.0, stand_feet(env, bottom))
            refoot(scratch, builder.steps[0]["feet"], "start")
            builder.body_to(scratch.state[0], scratch.state[1], "alt hazırlık gövde")
            builder.append_reversed(relabel(scratch.frames, "alt hazırlık"),
                                    (bottom, 0.0, stand_feet(env, bottom)))  # fmt: skip
            builder.frames[-1] = make_frame(*builder.frames[-1][:3], "son STAND", frame_x(builder.frames[-1]))
        res = play(builder.frames[snap[1]:])
        ok, worst = judge(res, a.accept_deg)
        print(f"end re-foot: {'ok' if ok else 'WEAK'} worst tilt {worst:.1f}°", flush=True)
        sync("commit")
        frames = builder.frames
        weak = [s["step"] for s in report["steps"] if not s["accepted"]]
        report["weak_steps"] = weak
        report["finished_workers"] = [w + 1 for w in active]
        report["unchecked_shifts"] = builder.unchecked_shifts
        report["params"] = params.to_dict()
        report["com_range_m"] = list(a.com_range)
        report["variant"] = a.variant
        out = RUNS / f"train-{a.variant}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "poses.json").write_text(json.dumps({"plan": plan_path.name, "poses": chosen}, indent=1),
                                        encoding="utf-8")  # fmt: skip
        sequences = save_sequences(frames, params, report, a.variant, course)
        print(f"training done: {len(frames)} frames, {frames[-1][0] / 60:.1f} min, weak steps {weak}",
              flush=True)  # fmt: skip
        if a.validate:
            report["validation"] = validate(fleet, sequences, a, status, state)
        (out / "report.json").write_text(json.dumps(report, indent=1, default=float), encoding="utf-8")
    finally:
        writer.stop.set()
        fleet.close()


def relabel(frames, prefix):
    return [(t, q, p, f"{prefix} {lb.split(' ', 1)[-1]}" if lb != "start" else prefix)
            for t, q, p, lb in frames]  # fmt: skip


def save_sequences(frames, params, report, variant, course):
    from apex_rl.flight_sequence import save_frames

    meta = {"params": params.to_dict(), "unchecked_shifts": report["unchecked_shifts"],
            "trained": True, "weak_steps": report["weak_steps"],
            "robot_model": ROBOT_MODEL,
            "com_range_m": report["com_range_m"]}  # fmt: skip
    save_frames(RUNS / f"sequence-{variant}.json", frames, meta | {"variant": variant, "course": course})
    return {variant: (course, frames)}


def validate(fleet, sequences, a, status, state):
    from apex_rl.flight16 import FLIGHT16

    jobs, names = [], []
    rng = np.random.default_rng(a.seed + 77)
    for variant in sequences:
        course, frames = sequences[variant]
        goal = FLIGHT16.risers if variant == "up" else 0
        for i in range(a.validate):
            com = a.com_range[0] + (a.com_range[1] - a.com_range[0]) * (i + 0.5) / a.validate
            v = float(rng.uniform(*a.volts_range))
            jobs.append((course, a.seed + 10_000 + i, frames, goal, com, v))
            names.append(variant)
    print(f"validating {len(jobs)} full episodes (held-out robots)…", flush=True)
    for w in status:
        status[w].update(note="  doğrulama", accepted=0, success=False, fallen=False)
    done = set()
    results = None
    for results, pending in fleet.episodes(jobs):
        for i, r in enumerate(results):
            if r is None or i in done:
                continue
            done.add(i)
            s = r["sample"]
            print(f"  {names[i]:<4} seed {r['seed']}: {'BAŞARILI' if r['success'] else 'başarısız'} "
                  f"{r['abort'] or ''} tilt {r['max_tilt_error_deg']:.1f}° · com {s['com_forward_m']:.3f} "
                  f"V {s['supply_v']:.2f} μ {s['friction']:.2f}", flush=True)  # fmt: skip
            log_iteration(LIVE, {"phase": f"validate-{names[i]}", "success": float(r["success"]),
                                 "fallen": float(r["fallen"])}, state)  # fmt: skip
    summary = {}
    for variant in sequences:
        rs = [r for r, n in zip(results, names) if n == variant]
        summary[variant] = {
            "episodes": len(rs), "successes": sum(r["success"] for r in rs),
            "falls": sum(r["fallen"] for r in rs), "aborts": [r["abort"] for r in rs if r["abort"]],
            "max_tilt_error_deg": [round(r["max_tilt_error_deg"], 2) for r in rs],
            "samples": [r["sample"] for r in rs],
        }  # fmt: skip
        print(f"{variant}: {summary[variant]['successes']}/{len(rs)} başarılı, "
              f"{summary[variant]['falls']} düşme", flush=True)  # fmt: skip
    return summary


def validate_only(a):
    """Validate the saved sequence-<variant>.json on fresh held-out robots."""
    from apex_rl.flight_sequence import load_frames

    meta, frames = load_frames(RUNS / f"sequence-{a.variant}.json")
    course = meta["course"]
    LIVE.mkdir(parents=True, exist_ok=True)
    for name in ("tracks.jsonl", "iterations.jsonl"):
        (LIVE / name).unlink(missing_ok=True)
    (LIVE / "manifest.json").write_text(json.dumps({
        "course": course, "envs": a.workers, "kind": f"flight16-validate-{a.variant}",
        "started": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=2), encoding="utf-8")  # fmt: skip
    seeds = [a.seed + i for i in range(a.workers)]
    fleet = Fleet(seeds, [None] * a.workers, [None] * a.workers, course)
    status = {w: {"accepted": 0} for w in range(a.workers)}
    writer = LiveWriter(fleet, LIVE, status)
    writer.start()
    state = {"iteration": 0, "sim_steps": 0, "t0": time.monotonic()}
    try:
        a.seed += 20_000  # never the training robots nor the training-time validation ones
        summary = validate(fleet, {a.variant: (course, frames)}, a, status, state)
        out = RUNS / f"train-{a.variant}" / f"validation-{a.validate}.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(summary, indent=1, default=float), encoding="utf-8")
    finally:
        writer.stop.set()
        fleet.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--variant", choices=("up", "back"), default="up",
                   help="up: floor -> landing; back: landing -> floor walking backwards")
    p.add_argument("--plan", default=str(TOOLS.parent / "plans" / "flight16-plan-up.json"),
                   help="flight16_plan.py output (centre of mass 0-5 cm, torque use 1.0, inset 3 cm, "
                        "tibia clearance 4.5 cm)")
    p.add_argument("--workers", type=int, default=6)
    p.add_argument("--com-range", type=float, nargs=2, default=(0.0, 0.05),
                   help="centre-of-mass forward shift range the sequence must cover, m")
    p.add_argument("--volts-range", type=float, nargs=2, default=(7.0, 8.2),
                   help="servo battery voltage under load the sequence must cover")
    p.add_argument("--seed", type=int, default=5000)
    p.add_argument("--candidates", type=int, default=6)
    p.add_argument("--accept-deg", type=float, default=5.0)
    p.add_argument("--search-iters", type=int, default=16,
                   help="simulated tries of the local pose search when no candidate passes")
    p.add_argument("--motion-weight", type=float, default=0.5)
    p.add_argument("--speed", type=float, default=None,
                   help="peak joint speed, deg/s (default 87.5 %% of the firmware limiter)")
    p.add_argument("--settle", type=float, default=0.25)
    p.add_argument("--shin-max-n", type=float, default=3.0,
                   help="most force a leg link other than the sole may put on the stairs, N")
    p.add_argument("--interleg-max-n", type=float, default=12.0,
                   help="most force two legs may press on each other, N")
    p.add_argument("--press", type=float, default=0.0,
                   help="place each landing sole this far below the planned surface, m")
    p.add_argument("--validate", type=int, default=6, help="held-out episodes per direction (0: skip)")
    p.add_argument("--verbose", action="store_true")
    p.add_argument("--max-steps", type=int, default=0, help="test: stop after this many plan steps")
    p.add_argument("--validate-only", action="store_true",
                   help="only validate the saved sequence-<variant>.json (--validate episodes)")
    p.add_argument("--runs", type=Path, default=None,
                   help="output folder (default robot_learning/runs/flight16)")
    a = p.parse_args()
    if a.runs is not None:
        global RUNS, LIVE
        RUNS = a.runs.resolve()
        LIVE = RUNS / "live"
    validate_only(a) if a.validate_only else train(a)


if __name__ == "__main__":
    main()
