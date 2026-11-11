import pytest

from robo_arm_mjcf import actuator_options as AO
from robo_arm_mjcf.servos import CATALOGUE

def test_mg996r_candidate_agrees_with_the_catalogue():
    c = AO.CANDIDATES[0]
    assert c.name == "MG996R"
    assert c.usable_nm() == pytest.approx(CATALOGUE["MG996R"].usable_torque_nm(6.0, 0.6))

def test_utilisation_formula_and_ordering():
    u = AO.utilisation(AO.CANDIDATES[0], 0.408, 0.184)
    assert u["shoulder_pair"] == pytest.approx(1.5 * 0.408 / (2 * 0.8 * 0.6472), rel = 1e-3)
    assert u["shoulder_single"] == pytest.approx(2 * 0.8 * u["shoulder_pair"])
    big = AO.utilisation(AO.CANDIDATES[1], 0.408, 0.184)
    assert big["elbow"] < u["elbow"] and big["shoulder_single"] < 1.0 < 1.0 + u["shoulder_single"]

def test_a_single_mg996r_at_the_shoulder_is_the_marginal_case():
    assert 0.9 < AO.utilisation(AO.CANDIDATES[0], 0.408, 0.184)["shoulder_single"] < 1.0
    assert AO.utilisation(AO.CANDIDATES[0], 0.408, 0.184, 0.4)["shoulder_single"] > 1.0     # the weak case fails