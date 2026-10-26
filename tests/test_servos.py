import math

import pytest

from robo_arm_mjcf.servos import CATALOGUE, KGCM_TO_NM

def test_kgcm_conversion_constant():
    assert KGCM_TO_NM == pytest.approx(9.80665 * 0.01)

def test_mg996r_stall_torque_at_6v_matches_listing():
    # 11 kg.cm * 0.0980665 = 1.0787 N.m
    assert CATALOGUE["MG996R"].stall_torque_nm(6.0) == pytest.approx(1.07873, abs = 1e-4)

def test_stall_torque_at_4v8_and_interpolation():
    s = CATALOGUE["MG996R"]
    assert s.stall_torque_nm(4.8) == pytest.approx(9.0 * KGCM_TO_NM)
    mid = s.stall_torque_nm(5.4)
    assert mid == pytest.approx(0.5 * (s.stall_torque_nm(4.8) + s.stall_torque_nm(6.0)))

def test_voltage_outside_listed_range_raises():
    with pytest.raises(ValueError):
        CATALOGUE["SG90"].stall_torque_nm(7.4)
    with pytest.raises(ValueError):
        CATALOGUE["SG90"].stall_torque_nm(4.0)

def test_usable_torque_applies_derate():
    s = CATALOGUE["MG996R"]
    assert s.usable_torque_nm(6.0, 0.6) == pytest.approx(0.6 * s.stall_torque_nm(6.0))
    with pytest.raises(ValueError):
        s.usable_torque_nm(6.0, 0.0)
    with pytest.raises(ValueError):
        s.usable_torque_nm(6.0, 1.2)

def test_speed_conversion_and_missing_6v_speed_falls_back():
    assert CATALOGUE["MG996R"].speed_deg_s(6.0) == pytest.approx(60.0 / 0.18)
    # MG90S has no 6 V speed listed: the 4.8 V value is used at every voltage.
    assert CATALOGUE["MG90S"].speed_deg_s(6.0) == pytest.approx(60.0 / 0.10)
    assert CATALOGUE["MG90S"].speed_deg_s(4.8) == pytest.approx(60.0 / 0.10)

def test_all_servos_have_positive_values():
    for s in CATALOGUE.values():
        assert s.mass_g > 0 and s.stall_kgcm_4v8 > 0 and s.stall_kgcm_6v >= s.stall_kgcm_4v8
        assert math.isfinite(s.speed_deg_s(5.0))