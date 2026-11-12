"""Profiles, plans and their execution through the servo model."""

import math
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import ik as IK  # noqa: E402
from robo_arm_mjcf import kinematics as K  # noqa: E402
from robo_arm_mjcf import servo_model as SM  # noqa: E402
from robo_arm_mjcf import trajectory as T  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
XML = ROOT / "sim" / "robo_arm.xml"
PARAMS = ROOT / "cad" / "arm_parameters.csv"
pytestmark = pytest.mark.skipif(not XML.exists(), reason = "run scripts/build_mjcf.py first")

@pytest.fixture(scope = "module")
def rig():
    par = AP.read(PARAMS)
    model = mujoco.MjModel.from_xml_path(str(XML))
    kin = IK.ArmKinematics(par)
    lim = T.limits_from_model(model, par)
    q_home = np.append(model.key_qpos[0][:5], 0.0)
    return par, model, kin, lim, q_home, par["finger_travel"] * 1e-3

def plan_for(rig, seed = 0):
    par, model, kin, lim, q_home, fo = rig
    rng = np.random.default_rng(seed)
    pick = np.array(K.PICK_CENTRE) + rng.uniform(-40, 40, 2)
    place = np.array(K.PLACE_CENTRE) + rng.uniform(-40, 40, 2)
    yaw = rng.uniform(0.1, 1.4)
    return T.plan_pick_place(kin, lim, q_home, fo, pick, yaw, place, yaw), pick, place, yaw

# ----------------------------------------------------------------------------------------------- profiles
@pytest.mark.parametrize("distance", [0.02, 0.5, 3.0])
def test_trapezoid_ends_exactly_and_respects_its_limits(distance):
    v, a = 1.0, 4.0
    s = T.trapezoid(distance, v, a)
    assert s[0] == 0.0 and s[-1] == distance
    assert (np.diff(s) >= -1e-12).all()
    vel = np.diff(s) / T.FRAME
    acc = np.diff(vel) / T.FRAME
    assert vel.max() <= v * (1 + 1e-9)
    assert np.abs(acc).max() <= a * (1 + 1e-6)
    assert vel[0] <= a * T.FRAME * 1.01 and vel[-1] <= a * T.FRAME * 1.01            # starts and stops at rest

def test_sync_move_arrives_together_inside_the_limits(rig):
    par, model, kin, lim, q_home, fo = rig
    q0 = q_home.copy()
    q1 = q0 + np.array([0.6, -0.3, 0.2, 0.0, 0.5, 0.01])
    path = T.sync_move(q0, q1, lim)
    assert np.allclose(path[0], q0) and np.allclose(path[-1], q1)
    frac = (path - q0) / (q1 - q0 + (q1 == q0))
    moving = [0, 1, 2, 4, 5]
    assert np.allclose(frac[:, moving], frac[:, [0]], atol = 1e-12)               # one shared progress
    assert (np.abs(np.diff(path, axis = 0)) / T.FRAME <= lim.vmax * (1 + 1e-9)).all()
    assert np.allclose(path[:, 3], q0[3])                                      # the idle channel stays put
    assert T.sync_move(q0, q0, lim).shape == (1, 6)

def test_line_move_is_straight_and_inside_the_joint_limits(rig):
    par, model, kin, lim, q_home, fo = rig
    p0, p1 = np.array([150.0, -90.0, 75.0]), np.array([150.0, -90.0, 15.0])
    path = T.line_move(kin, p0, p1, 0.4, fo, lim)
    pts = np.array([kin.fk(q)[0] for q in path])
    assert np.allclose(pts[:, :2], p0[:2], atol = 1e-8)                          # no sideways drift
    assert np.allclose(pts[0], p0, atol = 1e-8) and np.allclose(pts[-1], p1, atol = 1e-8)
    assert (np.diff(pts[:, 2]) <= 1e-9).all()
    assert (np.abs(np.diff(path[:, :5], axis = 0)) / T.FRAME <= lim.vmax[:5] * (1 + 1e-6)).all()
    assert (path[:, :5] >= kin.lo - 1e-9).all() and (path[:, :5] <= kin.hi + 1e-9).all()
    assert (path[:, 5] == fo).all()

def test_line_move_is_stretched_when_a_joint_would_be_too_fast(rig):
    par, model, kin, lim, q_home, fo = rig
    p0, p1 = np.array([200.0, -50.0, 75.0]), np.array([200.0, -50.0, 15.0])
    fast = T.line_move(kin, p0, p1, 0.4, fo, lim, v_cart = 2000.0, a_cart = 1e5)
    assert (np.abs(np.diff(fast[:, :5], axis = 0)) / T.FRAME <= lim.vmax[:5] * (1 + 1e-6)).all()
    assert len(fast) > 3

def test_limits_come_from_the_servo_speeds_and_the_inertia(rig):
    par, model, kin, lim, q_home, fo = rig
    assert lim.vmax[0] == pytest.approx(T.SPEED_FRACTION * math.radians(par["speed_j1"]))
    assert lim.vmax[3] == pytest.approx(T.SPEED_FRACTION * math.radians(par["speed_j4"]))
    assert (lim.amax > 0).all()
    assert lim.amax[0] < lim.amax[3]               # the yaw joint carries the whole arm's inertia

# ----------------------------------------------------------------------------------------------- plan
def test_plan_structure(rig):
    par, model, kin, lim, q_home, fo = rig
    plan, pick, place, yaw = plan_for(rig)
    assert np.allclose(plan.q[0], q_home) and np.allclose(plan.q[-1], q_home)
    names = [n for n, a, b in plan.segments]
    assert names[0] == "start" and names[-1] == "end" and "close" in names and "release" in names
    ends = [b for n, a, b in plan.segments]
    starts = [a for n, a, b in plan.segments]
    assert starts[0] == 0 and ends[-1] == len(plan.q) - 1 and starts[1:] == [e + 1 for e in ends[:-1]]
    assert (plan.q[:, :5] >= kin.lo - 1e-9).all() and (plan.q[:, :5] <= kin.hi + 1e-9).all()
    assert (np.abs(np.diff(plan.q, axis = 0)) / T.FRAME <= lim.vmax * (1 + 1e-6)).all()
    a, b = plan.segment("settle_pick_lo")
    p, axis = kin.fk(plan.q[b])
    assert np.allclose(p, [pick[0], pick[1], T.GRASP_Z], atol = 1e-6) and np.allclose(axis, [0, 0, -1], atol = 1e-12)
    assert plan.q[b, 5] == pytest.approx(fo)                      # open at the pick
    a, b = plan.segment("settle_place_hi")
    assert plan.q[b, 5] == 0.0                                    # closed in the transfer
    assert len(plan.q) * T.FRAME < 30.0                           # inside the episode limit

def test_unreachable_targets_are_refused(rig):
    par, model, kin, lim, q_home, fo = rig
    with pytest.raises(ValueError, match = "pick approach point: out of reach"):
        T.plan_pick_place(kin, lim, q_home, fo, (400.0, 0.0), 0.3, (150.0, 90.0), 0.3)
    with pytest.raises(ValueError, match = "place approach point"):
        T.plan_pick_place(kin, lim, q_home, fo, (150.0, -90.0), 0.3, (50.0, 290.0), 0.3)

# ----------------------------------------------------------------------------------------------- execution
def test_execution_is_deterministic_and_finite(rig):
    par, model, kin, lim, q_home, fo = rig
    plan = plan_for(rig)[0]
    a = T.execute(model, par, plan)
    b = T.execute(model, par, plan)
    assert np.isfinite(a.q).all() and np.array_equal(a.q, b.q) and np.array_equal(a.tcp, b.tcp)
    assert np.allclose(model.actuator_forcerange[:, 1], SM.ServoBank(model, par).tau)       # limits restored afterwards

def test_servo_never_saturates_on_the_plan(rig):
    """The speed and acceleration limits leave the servos inside their torque limits (the point of SPEED_FRACTION)."""
    par, model, kin, lim, q_home, fo = rig
    log = T.execute(model, par, plan_for(rig, 2)[0], gravity_ff = True)
    assert not log.saturated[:, :5].any()

def grasp_error(plan, log, name = "settle_pick_lo"):
    a, b = plan.segment(name)
    return log.tcp[b] - log.tcp_plan[b]

def test_the_plan_is_followed_to_the_grasp_pose_and_home(rig):
    par, model, kin, lim, q_home, fo = rig
    plan = plan_for(rig, 1)[0]
    log = T.execute(model, par, plan, gravity_ff = True)
    e = grasp_error(plan, log)
    assert np.linalg.norm(e[:2]) < 5.0 and abs(e[2]) < 3.0
    assert np.linalg.norm(log.tcp[-1] - log.tcp_plan[-1]) < 5.0
    # the gripper reached both ends of its travel
    assert log.q[:, 5].max() > 0.9 * fo and log.q[-1, 5] < 0.1 * fo

def test_gravity_feed_forward_removes_most_of_the_sag(rig):
    par, model, kin, lim, q_home, fo = rig
    z_plain, z_ff = [], []
    for seed in range(6):
        plan = plan_for(rig, seed)[0]
        z_plain.append(grasp_error(plan, T.execute(model, par, plan))[2])
        z_ff.append(grasp_error(plan, T.execute(model, par, plan, gravity_ff = True))[2])
    assert np.median(z_plain) < -4.0                        # sags by several millimetres at A-15 = 7.5 degrees
    assert abs(np.median(z_ff)) < abs(np.median(z_plain)) / 3

def test_grasp_error_with_feed_forward_stays_inside_the_servo_error_budget(rig):
    """
    Each joint can be wrong by half a quantisation step, the deadband and half the play (1 degree in all).
    The tool point can then be wrong by the sum of |dp/dq| x 1 degree, plus a millimetre for second-order sag.
    """
    par, model, kin, lim, q_home, fo = rig
    delta = math.radians(par["servo_quant"] / 2 + par["servo_deadband"] + par["servo_backlash"] / 2)
    for seed in range(8):
        plan = plan_for(rig, seed)[0]
        log = T.execute(model, par, plan, gravity_ff = True)
        a, b = plan.segment("settle_pick_lo")
        q = plan.q[b]
        jac = np.zeros((3, 5))
        for j in range(5):
            dq = np.zeros(5)
            dq[j] = 1e-6
            jac[:, j] = (kin.fk(q[:5] + dq)[0] - kin.fk(q[:5] - dq)[0]) / 2e-6
        bound = (np.abs(jac) * delta).sum(axis = 1) + 1.0
        assert (np.abs(log.tcp[b] - log.tcp_plan[b]) <= bound).all(), (seed, log.tcp[b] - log.tcp_plan[b], bound)

def test_ideal_actuators_follow_closer_in_the_air_but_sag_the_same(rig):
    par, model, kin, lim, q_home, fo = rig
    plan = plan_for(rig, 3)[0]
    full = T.execute(model, par, plan)
    ideal = T.execute(model, par, plan, off = SM.IDEAL)
    assert np.linalg.norm(T.tracking_error(ideal), axis = 1).max() < np.linalg.norm(T.tracking_error(full), axis = 1).max()
    assert ideal.tcp[:, 2].min() == pytest.approx(full.tcp[:, 2].min(), abs = 6.0)