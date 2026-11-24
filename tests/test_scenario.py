"""The scenario generator of the evaluation protocol."""

import math

import pytest

from robo_arm_mjcf import kinematics as K
from robo_arm_mjcf import scenario as SCN

SEEDS = range(40)

def test_deterministic_and_seed_dependent():
    a, b = SCN.make_scenario(7, "S2"), SCN.make_scenario(7, "S2")
    assert a == b
    assert SCN.make_scenario(8, "S2") != a
    assert SCN.make_scenario(7, "S1") != SCN.make_scenario(7, "S2")      # the family is part of the stream

def test_s0_is_nominal_and_ignores_the_seed():
    a, b = SCN.make_scenario(1, "S0"), SCN.make_scenario(999, "S0")
    assert (a.pick_xy, a.yaw, a.place_xy, a.obstacles) == (K.PICK_CENTRE, 0.0, K.PLACE_CENTRE, ())
    assert (a.pick_xy, a.place_xy) == (b.pick_xy, b.place_xy)

def test_unknown_family():
    with pytest.raises(ValueError):
        SCN.make_scenario(0, "S3")

@pytest.mark.parametrize("family", ["S1", "S2"])
def test_object_and_target_inside_their_areas(family):
    half = K.AREA_SIZE / 2
    for seed in SEEDS:
        sc = SCN.make_scenario(seed, family)
        for p, c in ((sc.pick_xy, K.PICK_CENTRE), (sc.place_xy, K.PLACE_CENTRE)):
            assert abs(p[0] - c[0]) <= half and abs(p[1] - c[1]) <= half
        assert 0.0 <= sc.yaw < math.pi / 2

def test_s1_has_no_obstacles():
    assert all(SCN.make_scenario(s, "S1").obstacles == () for s in SEEDS)

def test_s2_obstacle_constraints():
    need = SCN.OBSTACLE_R + SCN.CUBE_FOOTPRINT_R + SCN.OBSTACLE_GAP
    for seed in SEEDS:
        sc = SCN.make_scenario(seed, "S2")
        assert len(sc.obstacles) == 2
        for o in sc.obstacles:
            assert SCN.CORRIDOR_X[0] <= o[0] <= SCN.CORRIDOR_X[1] and SCN.CORRIDOR_Y[0] <= o[1] <= SCN.CORRIDOR_Y[1]
            assert math.dist(o, sc.pick_xy) >= need and math.dist(o, sc.place_xy) >= need
        assert math.dist(*sc.obstacles) >= 2 * SCN.OBSTACLE_R

def test_s2_covers_the_s1_draw_of_its_own_stream_only_as_a_family():
    # S2 reuses the generator order (pick, yaw, place) but a different stream: the object poses differ from S1's for the same seed
    assert SCN.make_scenario(3, "S1").pick_xy != SCN.make_scenario(3, "S2").pick_xy