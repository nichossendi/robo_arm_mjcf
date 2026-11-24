"""Execution of plans with contacts and the success criteria of docs/PROTOCOL.md section 5."""

import dataclasses
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import episode as E  # noqa: E402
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

def episode(rig, sc, **kw):
    par, kin, lim, q_ready, fo = rig
    plan = P.plan_episode(kin, lim, sc, q_ready, fo, **kw)
    return plan, E.run_episode(sc, plan, SC.build_scene(sc, True), par)

@pytest.mark.parametrize("family,seed", [("S1", 0), ("S1", 3), ("S2", 0), ("S2", 2)])
def test_planned_episodes_succeed(rig, family, seed):
    _, o = episode(rig, SCN.make_scenario(seed, family))
    assert o.success and o.failed == []
    assert o.grasped                                     # the pads lifted the cube. There is no assisted grasp
    assert o.place_error_mm < 8.0 and o.tilt_deg < 1.0 and abs(o.cube_height_mm - 15.0) < 1.0
    assert o.speed_mm_s < 1.0 and o.collisions == {} and o.obstacle_move_mm < 1.0
    assert 5.0 < o.cycle_time_s < 12.0

def test_the_cube_is_held_by_friction_not_by_the_script(rig):
    """With the gripper kept open the cube stays on the table: nothing carries it and the episode fails."""
    par, kin, lim, q_ready, fo = rig
    sc = SCN.make_scenario(0, "S1")
    plan = P.plan_episode(kin, lim, sc, q_ready, fo)
    plan.q[plan.segment("close")[0]:, 5] = fo            # the gripper never closes
    o = E.run_episode(sc, plan, SC.build_scene(sc, True), par)
    assert not o.grasped and not o.success and "1" in o.failed

def test_criterion_1_uses_the_target_of_the_scenario(rig):
    par, kin, lim, q_ready, fo = rig
    sc = SCN.make_scenario(0, "S1")
    plan = P.plan_episode(kin, lim, sc, q_ready, fo)
    moved = dataclasses.replace(sc, place_xy = (sc.place_xy[0], sc.place_xy[1] - 40.0))
    o = E.run_episode(moved, plan, SC.build_scene(moved, True), par)
    assert "1" in o.failed and o.place_error_mm > 35.0 and not o.success

def test_a3_straight_transfer_hits_obstacles_that_the_planner_avoids(rig):
    """On development seeds 0 to 11 of S2, A3 collides in several scenarios and the planner in none."""
    a3_fail, planned_fail = 0, 0
    categories = set()
    for seed in range(12):
        sc = SCN.make_scenario(seed, "S2")
        _, o3 = episode(rig, sc, collision_free = False)
        if not o3.success:
            a3_fail += 1
            if "5" in o3.failed:
                categories |= set(o3.collisions)
        _, o = episode(rig, sc)
        planned_fail += int(not o.success)
    assert a3_fail >= 3 and planned_fail == 0
    assert categories & {"arm-obstacle", "pad-obstacle"}

def test_monitor_counts_arm_obstacle_contact_but_not_pad_table_contact(rig):
    sc = SCN.make_scenario(0, "S2")
    m = SC.build_scene(sc, True)
    mon = E.Monitor(m)
    d = mujoco.MjData(m)
    # put the gripper body into the first obstacle: a forbidden arm-obstacle contact
    kin = rig[1]
    ox, oy = sc.obstacles[0]
    d.qpos[:5] = kin.solve(np.array([ox, oy, 60.0]), 0.0).q
    mujoco.mj_forward(m, d)
    mujoco.mj_step(m, d)
    mon(d)
    assert mon.collided and set(mon.collisions) & {"arm-obstacle", "pad-obstacle"}
    # fingers at the grasp pose touch the table but that is allowed
    m2 = SC.build_scene(sc, True)
    mon2 = E.Monitor(m2)
    d2 = mujoco.MjData(m2)
    d2.qpos[:5] = kin.solve(np.array([*sc.pick_xy, 5.0]), sc.yaw).q
    mujoco.mj_forward(m2, d2)
    mujoco.mj_step(m2, d2)
    mon2(d2)
    assert not mon2.collided