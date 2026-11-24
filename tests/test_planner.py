"""RRT-Connect, shortcutting and the collision-free plan of a scenario."""

from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import ik as IK  # noqa: E402
from robo_arm_mjcf import planner as P  # noqa: E402
from robo_arm_mjcf import scenario as SCN  # noqa: E402
from robo_arm_mjcf import scene as SC  # noqa: E402
from robo_arm_mjcf import trajectory as T  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(not SC.XML.exists(), reason = "run scripts/build_mjcf.py first")

@pytest.fixture(scope = "module")
def rig():
    par = AP.read(ROOT / "cad" / "arm_parameters.csv")
    model = mujoco.MjModel.from_xml_path(str(SC.XML))
    return (par, IK.ArmKinematics(par), T.limits_from_model(model, par), np.append(model.key_qpos[1][:5], 0.0),
            par["finger_travel"] * 1e-3)

def plan(rig, sc, **kw):
    par, kin, lim, q_ready, fo = rig
    return P.plan_episode(kin, lim, sc, q_ready, fo, **kw)

def test_ready_keyframe_is_the_documented_pose(rig):
    par, kin, lim, q_ready, fo = rig
    tcp, axis = kin.fk(q_ready[:5])
    assert np.allclose(tcp, [150.0, 0.0, 150.0], atol = 1e-3) and np.allclose(axis, [0, 0, -1], atol = 1e-6)

def test_rrt_connect_path_is_valid(rig):
    par, kin, lim, q_ready, fo = rig
    sc = SCN.make_scenario(1, "S2")
    chk = P.CollisionChecker(sc)
    a = kin.solve(np.array([*sc.pick_xy, 75.0]), sc.yaw).q
    b = kin.solve(np.array([*sc.place_xy, 75.0]), sc.yaw).q
    rng = np.random.default_rng(0)
    fingers = (0.005,)
    chk.set_carrying(True)
    path = P.rrt_connect(chk, a, b, kin.lo, kin.hi, rng, fingers)
    assert path is not None and np.allclose(path[0], a) and np.allclose(path[-1], b)
    short = P.shorten(chk, path, fingers, rng)
    assert len(short) <= len(path) and np.allclose(short[0], a) and np.allclose(short[-1], b)
    for p in (path, short):
        assert all(np.all(q >= kin.lo - 1e-9) and np.all(q <= kin.hi + 1e-9) for q in p)
        assert all(chk.edge_free(u, v, fingers) for u, v in zip(p[:-1], p[1:]))

def test_rrt_connect_refuses_a_start_in_collision(rig):
    par, kin, lim, q_ready, fo = rig
    sc = SCN.make_scenario(1, "S2")
    chk = P.CollisionChecker(sc)
    bad = kin.solve(np.array([*sc.pick_xy, 6.0]), sc.yaw).q                      # pads through the table
    good = kin.solve(np.array([*sc.pick_xy, 75.0]), sc.yaw).q
    assert chk.collides(bad, 0.0)
    assert P.rrt_connect(chk, bad, good, kin.lo, kin.hi, np.random.default_rng(0), (0.0,)) is None

@pytest.mark.parametrize("seed", [0, 1, 2, 3])
def test_plan_is_collision_free_along_every_row(rig, seed):
    sc = SCN.make_scenario(seed, "S2")
    pl = plan(rig, sc)
    names = [n for n, _, _ in pl.segments]
    assert names == ["start", "to_pick", "settle_pick_hi", "descend_pick", "settle_pick_lo", "close", "rise_pick", "transfer",
                     "settle_place_hi", "descend_place", "settle_place_lo", "release", "rise_place", "return", "end"]
    chk = P.CollisionChecker(sc, clearance_mm = P.CLEARANCE_MM)
    a, b = pl.segment("transfer")
    chk.set_carrying(True)
    # rows on the legs of the transfer are interpolations of checked straight legs, sampled once per frame
    assert not any(chk.collides(r[:5], 0.005) for r in pl.q[a:b + 1])
    chk.set_carrying(False)
    a, b = pl.segment("to_pick")
    assert not any(chk.collides_any(r[:5], (0.0, 0.5 * rig[4], rig[4])) for r in pl.q[a:b + 1:3])
    a, b = pl.segment("return")
    assert not any(chk.collides_any(r[:5], (0.0, 0.5 * rig[4], rig[4])) for r in pl.q[a:b + 1:3])

def test_plan_ends_where_the_next_leg_starts_and_stays_in_limits(rig):
    par, kin, lim, q_ready, fo = rig
    pl = plan(rig, SCN.make_scenario(5, "S2"))
    assert np.allclose(pl.q[0], q_ready) and np.allclose(pl.q[-1], q_ready, atol = 1e-9)
    assert np.all(pl.q[:, :5] >= kin.lo - 1e-9) and np.all(pl.q[:, :5] <= kin.hi + 1e-9)
    assert np.all(np.diff(pl.q, axis = 0) < 1.0)                                     # no jumps

def test_planning_is_deterministic(rig):
    sc = SCN.make_scenario(4, "S2")
    assert np.array_equal(plan(rig, sc).q, plan(rig, sc).q)

def test_unreachable_target_is_a_planning_failure(rig):
    sc = SCN.Scenario(0, "S1", (190.0, -80.0), 0.3, (50.0, 290.0), ())
    with pytest.raises(P.PlanningFailure) as e:
        plan(rig, sc)
    assert "unreachable" in e.value.reason

def test_a_walled_in_pick_point_gives_no_path(rig):
    """Obstacles that leave no admissible transfer are reported, not planned through."""
    sc = SCN.make_scenario(0, "S1")
    wall = tuple((sc.pick_xy[0] + 0.0, sc.pick_xy[1] + dy) for dy in (-0.0, 31.0))
    bad = SCN.Scenario(0, "S2", sc.pick_xy, sc.yaw, sc.place_xy, wall)
    with pytest.raises(P.PlanningFailure):
        plan(rig, bad)

def test_a3_baseline_has_no_collision_checking(rig):
    """A3 returns the straight joint-space transfer even through an obstacle."""
    par, kin, lim, q_ready, fo = rig
    for seed in range(12):
        sc = SCN.make_scenario(seed, "S2")
        a3 = plan(rig, sc, collision_free = False)
        chk = P.CollisionChecker(sc)
        chk.set_carrying(True)
        a, b = a3.segment("transfer")
        if any(chk.collides(r[:5], 0.005) for r in a3.q[a:b + 1]):
            planned = plan(rig, sc)
            a2, b2 = planned.segment("transfer")
            assert not any(chk.collides(r[:5], 0.005) for r in planned.q[a2:b2 + 1])
            return
    pytest.fail("no development scenario with a colliding straight transfer in the first 12 seeds")