import pytest

from robo_arm_mjcf import sharing
from robo_arm_mjcf.sharing import sharing_efficiency
from robo_arm_mjcf.statics import ArmDesign, capacity_nm, utilisation, PARALLEL_EFFICIENCY

def test_zero_offset_shares_perfectly():
    assert sharing_efficiency(0.0, 10.0) == 1.0

def test_formula_values():
    assert sharing_efficiency(2.0, 10.0) == pytest.approx(0.9)
    assert sharing_efficiency(4.0, 5.0) == pytest.approx(0.6)
    assert sharing_efficiency(0.5, 15.0) == pytest.approx(1 - 0.5 / 30.0)

def test_efficiency_falls_with_offset_and_rises_with_saturation_error():
    assert sharing_efficiency(3.0, 10.0) < sharing_efficiency(1.0, 10.0)
    assert sharing_efficiency(2.0, 15.0) > sharing_efficiency(2.0, 5.0)

def test_never_negative():
    assert sharing_efficiency(50.0, 1.0) == 0.0

def test_bad_inputs_raise():
    with pytest.raises(ValueError):
        sharing_efficiency(1.0, 0.0)
    with pytest.raises(ValueError):
        sharing_efficiency(-1.0, 10.0)

def test_model_agrees_with_a_direct_two_servo_simulation():
    """Brute force: two saturating servos with a command offset, load at which the first one reaches tau_max."""
    tau_max, e_sat, delta = 1.0, 8.0, 2.5
    best = None
    for k in range(0, 4001):
        d = k * 0.005                       # joint deflection from the mean command, degrees
        t1 = min(1.0, max(-1.0, (d + delta / 2) / e_sat)) * tau_max
        t2 = min(1.0, max(-1.0, (d - delta / 2) / e_sat)) * tau_max
        if max(t1, t2) >= tau_max - 1e-12:  # first servo has reached its limit
            best = t1 + t2
            break
    assert best == pytest.approx(2 * tau_max * sharing_efficiency(delta, e_sat), rel = 1e-2)

def test_idle_fight_fraction():
    assert sharing.idle_fight_fraction(0.0, 5.0) == 0.0
    assert sharing.idle_fight_fraction(2.0, 2.5) == pytest.approx(0.4)    # worst corner of the chosen ranges
    assert sharing.idle_fight_fraction(6.0, 2.5) == 1.0                   # both saturated against each other
    assert sharing.idle_fight_fraction(2.0, 5.0) == pytest.approx(1 - sharing_efficiency(2.0, 5.0))

def test_offset_range_excludes_backlash_and_includes_deadband_and_trim():
    assert sharing.OFFSET_RANGE_DEG == (sharing.TRIM_RESIDUAL_DEG, 1.5 + sharing.TRIM_RESIDUAL_DEG)   # A-04 range 0 to 1.5

def test_chosen_a11_range_spans_the_model_corners():
    r = sharing.efficiency_range()
    assert r["min"] == pytest.approx(0.6)
    assert r["max"] > 0.95            # model maximum is above the capped upper end of the range
    assert sharing.A11_RANGE[0] == pytest.approx(r["min"])
    assert sharing.A11_RANGE[1] <= r["max"]
    assert sharing.A11_RANGE[0] <= sharing.A11_NOMINAL <= sharing.A11_RANGE[1]
    assert sharing.A11_NOMINAL < r["central"]      # nominal is deliberately below the model's central value

def test_utilisation_scales_inversely_with_the_sharing_efficiency():
    d = ArmDesign(140, 140, 115, 75, "dual_shoulder")
    tau = (0.4, 0.2, 0.0)
    u_nom = utilisation(d, tau)[0]
    assert utilisation(d, tau, sharing = PARALLEL_EFFICIENCY)[0] == pytest.approx(u_nom)
    assert utilisation(d, tau, sharing = 0.6)[0] == pytest.approx(u_nom * PARALLEL_EFFICIENCY / 0.6)
    assert capacity_nm(d, "elbow") == capacity_nm(d, "elbow", sharing = 0.6)   # elbow unaffected

def test_single_servo_shoulder_ignores_sharing():
    b = ArmDesign(140, 140, 115, 75, "baseline")
    assert capacity_nm(b, "shoulder", sharing = 0.1) == capacity_nm(b, "shoulder")