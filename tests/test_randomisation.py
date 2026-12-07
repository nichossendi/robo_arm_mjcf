"""Domain randomisation of the assumption register (PROTOCOL sections 4 and 8)."""

import math
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import randomisation as RD  # noqa: E402
from robo_arm_mjcf import scene as SC  # noqa: E402
from robo_arm_mjcf import scenario as SCN  # noqa: E402
from robo_arm_mjcf import servo_model as SM  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(not SC.XML.exists(), reason = "run scripts/build_mjcf.py first")
PAR = AP.read(ROOT / "cad" / "arm_parameters.csv") if (ROOT / "cad" / "arm_parameters.csv").exists() else None

def scene():
    return SC.build_scene(SCN.make_scenario(0, "S1"), True)

def test_every_register_row_with_a_plant_effect_is_present_once():
    """A-09 and A-10 (camera) are drawn in system.py. Every other row of the assumption register is in RANGES."""
    text = (ROOT / "docs" / "PROTOCOL.md").read_text()
    ids = [l.split("|")[1].strip() for l in text.splitlines() if l.startswith("| A-")]
    assert sorted(set(ids) - {"A-09", "A-10"}) == sorted(RD.RANGES)

def test_nominal_values_equal_the_compiled_plant():
    m = scene()
    nominal = RD.Draw(1.0, {a: RD.RANGES[a][1] for a in RD.ORDER})
    m2 = scene()
    p = RD.apply(m2, PAR, nominal)
    for name in ("actuator_gainprm", "actuator_biasprm", "actuator_forcerange", "dof_armature", "dof_damping", "body_mass",
                 "body_inertia", "geom_friction"):
        assert np.allclose(getattr(m, name), getattr(m2, name), rtol = 1e-6, atol = 1e-12), name
    for k in ("torque_j1", "torque_j2", "speed_j4", "servo_quant", "servo_latency", "grip_force_max"):
        assert p[k] == pytest.approx(PAR[k])

def test_k_zero_is_nominal_and_leaves_the_model_alone():
    d = RD.draw(3, 1, 0.0)
    assert d.values == {a: RD.RANGES[a][1] for a in RD.ORDER}
    m = scene()
    before = m.actuator_forcerange.copy()
    p = RD.apply(m, PAR, d)
    assert p == PAR and np.array_equal(before, m.actuator_forcerange)

def test_draw_is_reproducible_and_depends_on_seed_and_family():
    a, b = RD.draw(5, 1, 1.0), RD.draw(5, 1, 1.0)
    assert a.values == b.values
    assert RD.draw(6, 1, 1.0).values != a.values and RD.draw(5, 2, 1.0).values != a.values

@pytest.mark.parametrize("k", [0.5, 1.0, 1.5, 2.0])
def test_draws_stay_in_the_scaled_range_and_cover_it(k):
    vals = {a: [] for a in RD.ORDER}
    for s in range(400):
        for a, v in RD.draw(s, 1, k).values.items():
            vals[a].append(v)
    for a, v in vals.items():
        lo, hi = RD.scaled_range(a, k)
        assert min(v) >= lo - 1e-12 and max(v) <= hi + 1e-12, a
        if hi > lo:
            assert min(v) < lo + 0.05 * (hi - lo) and max(v) > hi - 0.05 * (hi - lo), a

def test_k_one_ranges_are_exactly_those_of_the_table_and_unclipped():
    for aid, (_, nom, lo, hi) in RD.RANGES.items():
        assert RD.scaled_range(aid, 1.0) == pytest.approx((lo, hi))

def test_scaling_is_about_the_nominal_value_and_floors_apply():
    lo, hi = RD.scaled_range("A-01", 2.0)
    assert (lo, hi) == pytest.approx((0.2, 1.0))
    assert RD.scaled_range("A-15", 2.0)[0] == RD.LIMITS["A-15"][0]            # 7.5 - 2 * 5 would be negative
    assert RD.scaled_range("A-06", 2.0)[0] == 10.0                            # never shorter than the half frame
    assert RD.scaled_range("A-11", 2.0)[1] == 1.0
    assert RD.scaled_range("A-02", 2.0)[1] == 1.0

def test_the_stream_does_not_depend_on_k_so_a_parameter_keeps_its_rank():
    """The same uniform number is used at every k, so a higher k moves the same episode further from nominal."""
    a, b = RD.draw(11, 2, 0.5), RD.draw(11, 2, 1.5)
    for aid in RD.ORDER:
        nom = RD.RANGES[aid][1]
        assert (a[aid] - nom) * (b[aid] - nom) >= 0 or abs(a[aid] - nom) < 1e-12 or abs(b[aid] - nom) < 1e-12

def test_apply_changes_the_plant_as_documented():
    m = scene()
    kp0 = RD.nominal_stiffness(m)
    d = RD.Draw(1.0, {**{a: RD.RANGES[a][1] for a in RD.ORDER}, "A-01": 0.4, "A-02": 0.7, "A-07": 0.3, "A-08": 26.0, "A-11": 0.6,
                      "A-13": 0.002, "A-14": 0.3, "A-15": 15.0})
    p = RD.apply(m, PAR, d)
    assert m.actuator_forcerange[0, 1] == pytest.approx(PAR["torque_j1"] * 0.4 / 0.6)
    assert m.actuator_forcerange[1, 1] == pytest.approx(PAR["torque_j2"] * (0.4 / 0.6) * (0.6 / 0.8))
    assert m.actuator_forcerange[5, 1] == pytest.approx(PAR["grip_force_max"] * 0.4 / 0.6)
    assert m.actuator_gainprm[0, 0] == pytest.approx(m.actuator_forcerange[0, 1] / math.radians(15.0))
    assert m.actuator_biasprm[0, 1] == pytest.approx(-m.actuator_gainprm[0, 0])
    assert m.actuator_biasprm[0, 2] == pytest.approx(-0.05 * m.actuator_gainprm[0, 0])
    assert m.dof_armature[m.jnt_dofadr[m.joint("J3_elbow").id]] == pytest.approx(0.002)
    assert p["speed_j1"] == pytest.approx(PAR["speed_j1"] * 0.7)
    assert p["servo_sat_error"] == 15.0 and p["servo_armature"] == 0.002
    for name in ("cube", "finger_a_pad", "finger_b_pad"):
        assert m.geom_friction[m.geom(name).id, 0] == 0.3
    body = m.body("cube").id
    assert m.body_mass[body] == pytest.approx(0.026) and m.body_inertia[body][0] == pytest.approx(3e-6 * 26 / 20)
    assert (RD.nominal_stiffness(scene()) == kp0).all()                      # the controller's stiffness is that of the nominal plant

def test_the_table_and_obstacles_are_not_randomised():
    m = scene()
    f = m.geom_friction[m.geom("table").id, 0]
    RD.apply(m, PAR, RD.draw(2, 1, 2.0))
    assert m.geom_friction[m.geom("table").id, 0] == f

def test_servo_speed_exponent_flattens_the_torque_speed_law():
    m = mujoco.MjModel.from_xml_path(str(SC.XML))
    lin = SM.ServoBank(m, PAR)
    flat = SM.ServoBank(m, {**PAR, "servo_speed_exp": 1.5})
    v = lin.v_nl * 0.5
    assert np.all(lin.torque_limits(v)[1] == pytest.approx(lin.tau * 0.5))
    assert np.all(flat.torque_limits(v)[1] > lin.torque_limits(v)[1])
    assert np.allclose(flat.torque_limits(flat.v_nl)[1], 0.0) and np.allclose(flat.torque_limits(np.zeros(6))[1], flat.tau)
    assert np.allclose(SM.ServoBank(m, {**PAR, "servo_speed_exp": 1.0}).torque_limits(v)[1], lin.torque_limits(v)[1])
    lin.restore_limits()

def test_negative_scale_is_rejected():
    with pytest.raises(ValueError):
        RD.draw(0, 1, -0.1)