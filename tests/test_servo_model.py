"""The servo behaviour wrapped around the MuJoCo model (A-02 to A-06, A-12)."""
import math
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import servo_model as SM  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
XML = ROOT / "sim" / "robo_arm.xml"
PARAMS = ROOT / "cad" / "arm_parameters.csv"
pytestmark = pytest.mark.skipif(not XML.exists(), reason = "run scripts/build_mjcf.py first")

@pytest.fixture()
def rig():
    m = mujoco.MjModel.from_xml_path(str(XML))
    d = mujoco.MjData(m)
    par = AP.read(PARAMS)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    return m, d, par, SM.ServoBank(m, par)

def home(m):
    return m.key_ctrl[0].copy()

def test_torque_speed_line(rig):
    m, d, par, bank = rig
    lo, up = bank.torque_limits(np.zeros(6))
    assert np.allclose(up, bank.tau) and np.allclose(lo, -bank.tau)
    half = bank.v_nl / 2
    lo, up = bank.torque_limits(half)
    assert np.allclose(up, bank.tau / 2) and np.allclose(lo, -bank.tau)       # driving halves, braking is full
    lo, up = bank.torque_limits(-half)
    assert np.allclose(lo, -bank.tau / 2) and np.allclose(up, bank.tau)
    lo, up = bank.torque_limits(bank.v_nl * 2)
    assert np.allclose(up, 0.0)

def test_parameters_come_from_the_catalogue_and_assumptions(rig):
    m, d, par, bank = rig
    assert par["speed_j1"] == pytest.approx(60 / 0.18, rel = 1e-5)            # MG996R listing, 6 V
    assert par["speed_j4"] == pytest.approx(60 / 0.10, rel = 1e-5)            # MG90S 4.8 V value used at 6 V
    assert bank.frame_steps == 10                         # S-04: 20 ms frame at a 2 ms step
    assert bank.delay_steps == 5                          # A-06 20 ms mean latency minus half a frame (10 ms)
    assert math.degrees(bank.deadband[0]) == pytest.approx(0.5)
    assert bank.deadband[5] == pytest.approx(math.radians(0.5) * par["pinion_pitch_r"] * 1e-3)

def test_quantisation_rounds_to_the_step(rig):
    m, d, par, bank = rig
    q = bank._quantise(np.radians([10.2, 10.3, -10.2, 0.2, 0, 0]))
    assert np.allclose(np.degrees(q[:4]), [10.0, 10.5, -10.0, 0.0])

def test_play_operator_is_a_backlash(rig):
    m, d, par, bank = rig
    b = bank.play
    y = np.zeros(6)
    y = bank._play(y, 0.4 * b)                      # inside the play: no move
    assert np.allclose(y, 0)
    y = bank._play(y, 2 * b)                        # beyond: follows, lagging by half the play
    assert np.allclose(y, 1.5 * b)
    y = bank._play(y, 1.8 * b)                      # reversal inside the play: holds
    assert np.allclose(y, 1.5 * b)
    y = bank._play(y, 0.0)
    assert np.allclose(y, 0.5 * b)

def test_deadband_leaves_the_drive_at_zero_inside_it(rig):
    m, d, par, bank = rig
    q = np.zeros(6)
    y = bank.deadband * 0.9
    assert np.allclose(bank._deadband(y, q), q)
    y = bank.deadband * 3
    assert np.allclose(bank._deadband(y, q), 2 * bank.deadband)

def test_latency_no_motion_before_the_delay_then_motion(rig):
    m, d, par, bank = rig
    base = home(m)
    tgt = base.copy()
    tgt[0] = math.radians(20)                         # J1 has no gravity load
    bank.reset(d, target = base)
    n_delay = bank.delay_steps
    for _ in range(n_delay):
        bank.step(d, tgt)
    assert abs(d.qpos[0]) < 2e-4                       # nothing commanded has arrived yet (the sagging arm moves J1 a hair)
    for _ in range(30):
        bank.step(d, tgt)
    assert d.qpos[0] > math.radians(0.3)

def test_step_response_settles_inside_deadband_plus_play(rig):
    m, d, par, bank = rig
    base = home(m)
    tgt = base.copy()
    tgt[0] = math.radians(30)
    bank.reset(d, target = base)
    bank.step(d, tgt, n = int(1.5 / m.opt.timestep))
    assert np.isfinite(d.qpos).all()
    err = abs(d.qpos[0] - tgt[0])
    assert err <= bank.deadband[0] + bank.play[0] / 2 + math.radians(0.05)

def test_slew_rate_never_exceeds_the_no_load_speed(rig):
    m, d, par, bank = rig
    base = home(m)
    tgt = base.copy()
    tgt[0] = math.radians(45)
    bank.reset(d, target = base)
    vmax = 0.0
    for _ in range(int(1.0 / m.opt.timestep)):
        bank.step(d, tgt)
        vmax = max(vmax, abs(d.qvel[0]))
    assert vmax <= bank.v_nl[0] * 1.02
    assert vmax > 0.5 * bank.v_nl[0]                  # and it does get fast

def test_hold_at_far_edge_with_payload_stays_in_the_servo_limits(rig):
    """Static torque with a 50 g payload is inside the usable torque, so the pose holds within sag + deadband + play."""
    from robo_arm_mjcf import kinematics as K
    m, d, par, bank = rig
    th = K.ik_planar(np.array([243.0]), np.array([15.0]), -math.pi / 2, par["L1"], par["L2"], par["L3"], par["z0"])
    tgt = np.zeros(6)
    tgt[1:4] = [th[0][0], th[1][0], th[2][0]]
    d.qpos[1:4] = tgt[1:4]
    mujoco.mj_forward(m, d)
    bank.reset(d, target = tgt)
    site = m.site("tcp").id
    jac = np.zeros((3, m.nv))
    for _ in range(int(2.0 / m.opt.timestep)):
        mujoco.mj_jacSite(m, d, jac, None, site)
        d.qfrc_applied[:] = jac.T @ np.array([0, 0, -0.05 * 9.81])         # 50 g at the tool point
        bank.step(d, tgt)
    assert np.isfinite(d.qpos).all()
    sag = np.abs(d.qpos[1:4] - tgt[1:4])
    assert sag.max() < math.radians(7.5)               # the placeholder saturation error, the hold must not run away
    assert np.abs(d.qvel).max() < 1e-2
    # and the demanded torque is below the limit (no saturation at rest)
    assert (np.abs(d.actuator_force[:4]) < bank.tau[:4]).all()

def test_with_the_ideal_set_off_the_bank_is_the_actuator_of_the_xml(rig):
    m, d, par, _ = rig
    ideal = SM.ServoBank(m, par, off = SM.IDEAL)
    tgt = home(m)
    tgt[0] = 0.2
    ideal.apply(d, tgt)
    assert d.ctrl[0] == pytest.approx(0.2)
    assert np.allclose(ideal.torque_limits(np.ones(6) * 9)[1], ideal.tau)          # speed does not reduce the torque
    assert (SM.ServoBank(m, par, off = SM.ALL).torque_limits(np.zeros(6))[1] == 1e9).all()
     
def test_grip_force_on_a_25_mm_object_is_the_servo_limit(rig):
    """
    A 25 mm wide fixed block between the pads (5 mm wider than the closed gap): the commanded closing is
    saturated, so the total pad force is `grip_force_max` and each pad carries half.
    """
    m0, _, par, _ = rig
    spec = mujoco.MjSpec.from_file(str(XML))
    d0 = mujoco.MjData(m0)
    mujoco.mj_resetDataKeyframe(m0, d0, 0)
    mujoco.mj_forward(m0, d0)
    tcp = d0.site_xpos[m0.site("tcp").id].copy()
    box = spec.worldbody.add_body(name = "block", pos = tcp.tolist())
    box.add_geom(type = mujoco.mjtGeom.mjGEOM_BOX, size = [0.012, 0.0125, 0.012], contype = 1, conaffinity = 1,
                 friction = [0.6, 0.005, 0.0001])
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    bank = SM.ServoBank(m, par, off = SM.IDEAL)
    tgt = m.key_ctrl[0].copy()
    tgt[5] = 0.0                                      # closing command
    # open the fingers to the block width first so that the contact is made by closing
    d.qpos[5] = d.qpos[6] = 0.0025
    for _ in range(int(1.5 / m.opt.timestep)):
        bank.step(d, tgt)
    normal = []
    f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        names = {m.geom(c.geom1).name, m.geom(c.geom2).name}
        if names & {"finger_a_pad", "finger_b_pad"} and any(m.geom(g).bodyid[0] == m.body("block").id for g in (c.geom1, c.geom2)):
            mujoco.mj_contactForce(m, d, i, f6)
            normal.append(f6[0])
    assert normal, "no pad contact with the block"
    assert sum(normal) == pytest.approx(par["grip_force_max"], rel = 0.15)

def test_command_is_held_for_a_whole_frame(rig):
    """S-04: a change of target between frame boundaries is not seen until the next boundary."""
    m, d, par, _ = rig
    bank = SM.ServoBank(m, par, off = set(SM.ALL) - {"frame"})
    t0 = home(m)
    bank.reset(d, target = t0)
    bank.apply(d, t0)                                  # tick 0 is a boundary: latches t0
    t1 = t0.copy()
    t1[0] = 0.3
    for k in range(1, bank.frame_steps):
        bank.apply(d, t1)
        assert d.ctrl[0] == pytest.approx(t0[0]), k
    bank.apply(d, t1)                                  # the next boundary
    assert d.ctrl[0] == pytest.approx(0.3)

def _run_j4(m, par, bank, t0, n = 300):
    """J4 (light, 600 deg/s servo) follows a 40 degree, 3 Hz sine: fast enough to meet every effect."""
    m.actuator_forcerange[:, 0] = -bank.tau
    m.actuator_forcerange[:, 1] = bank.tau
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    bank.reset(d, target = t0)
    q = []
    for k in range(n):
        tgt = t0.copy()
        tgt[3] += math.radians(40.13) * math.sin(2 * math.pi * 3.0 * k * m.opt.timestep)
        bank.step(d, tgt)
        q.append(d.qpos[3])
    bank.restore_limits()
    return np.array(q)

@pytest.mark.parametrize("name", SM.ALL)
def test_each_effect_switches_off_alone(rig, name):
    """
    S-03: with one effect off the motion differs from the full model and with only that effect on it differs
    from the ideal actuator, so the switch does something and nothing else changes with it.
    """
    m, d, par, full = rig
    t0 = home(m)
    q_full = _run_j4(m, par, full, t0)
    q_off = _run_j4(m, par, SM.ServoBank(m, par, off = [name]), t0)
    keep = {name, "torque_limit"} if name == "speed_limit" else {name}       # the speed fall acts on the torque limit
    q_only = _run_j4(m, par, SM.ServoBank(m, par, off = set(SM.ALL) - keep), t0)
    q_ideal = _run_j4(m, par, SM.ServoBank(m, par, off = set(SM.ALL) - ({"torque_limit"} if name == "speed_limit" else set())), t0)
    assert np.abs(q_full - q_off).max() > 1e-5, "switching it off changed nothing"
    assert np.abs(q_only - q_ideal).max() > 1e-5, "switching it on alone changed nothing"

def test_unknown_effect_name_is_rejected(rig):
    m, d, par, _ = rig
    with pytest.raises(ValueError):
        SM.ServoBank(m, par, off = ["jitter"])