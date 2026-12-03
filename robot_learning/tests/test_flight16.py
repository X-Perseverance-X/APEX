"""16 cm straight flight: stair errors, resumable runner, firmware angle mapping."""

import sys
from pathlib import Path

import numpy as np

from apex_rl.flight16 import BACK_EDGE_X, FLIGHT16, STAND_FRONT_X, UP_EDGE_X, FlightEnv, planned_sole_x
from apex_rl.flight_sequence import SequenceRunner

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import flight16_export as export  # noqa: E402


def test_start_marks():
    # Up: front soles 7.0 cm behind the first nosing (the bowed front tibiae
    # clear it in STAND). Back: rear soles 4.7 cm on the landing side of the
    # top nosing (where the ascent ends).
    assert abs((UP_EDGE_X - STAND_FRONT_X) - 0.070) < 5e-4
    top_nosing = BACK_EDGE_X + (FLIGHT16.risers - 1) * FLIGHT16.tread_m
    assert abs((-STAND_FRONT_X - top_nosing) - 0.0472) < 5e-4
    assert abs(planned_sole_x(FLIGHT16.risers, 0.1) - (FLIGHT16.risers - 1) * FLIGHT16.tread_m - 0.0472) < 5e-4


def test_backward_descent_errors_start_at_the_top():
    env = FlightEnv("flight16-back-8", randomize=True)
    nominal = env._nominal_geom_pos.copy()
    env.reset(seed=3)
    top = env.model.geom(f"course_nosing_{FLIGHT16.risers}").id
    bottom = env.model.geom("course_nosing_1").id
    assert env.model.geom_pos[top, 0] == nominal[top, 0]  # the nosing the robot starts at
    assert env.model.geom_pos[bottom, 0] != nominal[bottom, 0]


def test_runner_rewind_is_exact():
    env = FlightEnv("flight16-up-8", randomize=False)
    env.reset(seed=0)
    runner = SequenceRunner(env)
    q0 = env.data.ctrl[env._legs].copy()
    frames = [(0.1 * i, q0 + 0.01 * np.sin(i / 3.0), 0.0, "test") for i in range(20)]
    first = runner.run(frames)
    pose = env.data.qpos.copy()
    runner.rewind()
    second = runner.run(frames)
    assert np.allclose(env.data.qpos, pose)
    assert first["max_tilt_error_deg"] == second["max_tilt_error_deg"]


def test_command_angles_match_firmware_ik():
    rng = np.random.default_rng(1)
    checked = 0
    for _ in range(200):
        q = np.zeros(18)
        q[0::3] = rng.uniform(-0.6, 0.6, 6)
        q[1::3] = rng.uniform(-0.6, 0.4, 6)
        q[2::3] = rng.uniform(-2.2, -0.9, 6)
        angles = export.command_angles(q)
        feet = export.foot_body_mm(q)
        for leg in range(6):
            if not export.ik_domain(leg, feet[leg]) or feet[leg][2] > -20:
                continue
            assert np.allclose(export.firmware_ik(leg, feet[leg]), angles[3 * leg : 3 * leg + 3], atol=0.05)
            checked += 1
    assert checked > 300


def test_foot_tip_and_bowed_links():
    """The CAD foot tip stands on the floor (no ball under it) and, in STAND at
    the start mark, no leg link other than the soles touches anything."""
    import mujoco

    from apex_rl.flight16 import FOOT_CADTIP

    env = FlightEnv("flight16-up-8", randomize=False, foot=FOOT_CADTIP)
    env.reset(seed=0)
    m, d = env.model, env.data
    for _ in range(1000):
        mujoco.mj_step(m, d)
    for leg in ("rf", "rm", "rr", "lf", "lm", "lr"):
        g = m.geom(f"{leg}_tibia_cad").id
        mesh = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mesh] : m.mesh_vertadr[mesh] + m.mesh_vertnum[mesh]]
        low = (v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])[:, 2].min()
        assert 0.0 <= low < 0.003  # the CAD tip, under ~1 mm of silicone
    names = {m.geom(c.geom1).name + "|" + m.geom(c.geom2).name for c in d.contact[: d.ncon]}
    assert names and all("foot_geom" in n for n in names), names


def test_switch_feet():
    """2026-12-03 robot as built: the silicone caps stand on the floor, the CAD
    tip is ~6 cm above it, the housings add 37 g per leg, and the switches
    close under the standing load and open when a foot is unloaded."""
    import mujoco

    from apex_rl.flight16 import CAP_BOTTOM_FROM_HOLE_M, FOOT_CADTIP, FOOT_SWITCHCAP

    env = FlightEnv("flight16-up-8", randomize=False)
    assert env.foot == FOOT_SWITCHCAP
    env.reset(seed=0)
    m, d = env.model, env.data
    for _ in range(1000):
        mujoco.mj_step(m, d)
    old = FlightEnv("flight16-up-8", randomize=False, foot=FOOT_CADTIP)
    assert abs(float(m.body_mass.sum()) - float(old.model.body_mass.sum()) - 6 * 0.035) < 1e-6
    for leg in ("rf", "rm", "rr", "lf", "lm", "lr"):
        cap = d.geom_xpos[m.geom(f"{leg}_foot_geom").id][2]
        assert abs(cap - 0.016) < 0.002  # Ø32 x 32 cap resting on the floor
        g = m.geom(f"{leg}_tibia_cad").id
        mesh = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mesh] : m.mesh_vertadr[mesh] + m.mesh_vertnum[mesh]]
        low = (v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])[:, 2].min()
        assert abs(low - (CAP_BOTTOM_FROM_HOLE_M - 0.005)) < 0.006  # tip end ~5 mm past the hole
    names = {m.geom(c.geom1).name + "|" + m.geom(c.geom2).name for c in d.contact[: d.ncon]}
    assert names and all("foot_geom" in n for n in names), names
    force = env.foot_axial_force()
    assert abs(force.sum() - float(m.body_mass.sum()) * 9.81) < 3.0
    assert env.foot_switches().all()
    # lift the whole robot: every switch opens
    d.qpos[2] += 0.05
    mujoco.mj_forward(m, d)
    assert not env.foot_switches().any()
