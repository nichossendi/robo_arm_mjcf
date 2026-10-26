import math

import pytest

from robo_arm_mjcf.gripper import available_normal_force_n, required_normal_force_n, required_opening_mm

def test_opening_aligned_cube_is_cube_width_plus_clearance():
    assert required_opening_mm(30, 0, 0) == pytest.approx(30.0)
    assert required_opening_mm(30, 0, 4) == pytest.approx(38.0)

def test_opening_at_45_degrees_is_the_diagonal():
    assert required_opening_mm(30, 45, 0) == pytest.approx(30 * math.sqrt(2))

def test_opening_at_protocol_perception_threshold():
    # 20 deg yaw error (the perception_failure threshold in docs/PROTOCOL.md) and 4 mm per side.
    expected = 30 * (math.cos(math.radians(20)) + math.sin(math.radians(20))) + 8
    assert required_opening_mm(30, 20, 4) == pytest.approx(expected)
    assert expected > 40  # a 40 mm opening is not enough at that tolerance

def test_required_force_closed_form():
    # m = 0.02, a = 2, mu = 0.3, safety 2 -> 0.02 * 11.81 * 2 / 0.6
    assert required_normal_force_n(0.02, 2.0, 0.3, 2.0) == pytest.approx(0.02 * 11.81 * 2 / 0.6)

def test_required_force_rises_as_friction_falls():
    assert required_normal_force_n(mu = 0.3) > required_normal_force_n(mu = 0.6)

def test_available_force_closed_form():
    # MG90S, 6 V: 2.2 kg.cm * 0.0980665 = 0.21575 N.m; usable 0.6x = 0.12945; F = 0.6*0.12945/(2*0.012)
    assert available_normal_force_n("MG90S", 6.0, 0.6, 12.0, 0.6) == pytest.approx(0.6 * 0.6 * 0.215746 / 0.024, rel = 1e-4)