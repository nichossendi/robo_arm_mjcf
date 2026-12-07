"""One episode of the whole system, from the image to the judged outcome."""

import math
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import camera as C  # noqa: E402
from robo_arm_mjcf import failure as FL  # noqa: E402
from robo_arm_mjcf import ik as IK  # noqa: E402
from robo_arm_mjcf import perception as PC  # noqa: E402
from robo_arm_mjcf import scenario as SCN  # noqa: E402
from robo_arm_mjcf import scene as SC  # noqa: E402
from robo_arm_mjcf import system as SY  # noqa: E402
from robo_arm_mjcf import trajectory as T  # noqa: E402
from robo_arm_mjcf.mjcf_build import STOW_DEG  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(not SC.XML.exists(), reason = "run scripts/build_mjcf.py first")

@pytest.fixture(scope = "module")
def rig():
    par = AP.read(ROOT / "cad" / "arm_parameters.csv")
    model = mujoco.MjModel.from_xml_path(str(SC.XML))
    return par, IK.ArmKinematics(par), T.limits_from_model(model, par), np.append(model.key_qpos[2][:5], 0.0), par["finger_travel"] * 1e-3

def run(rig, seed, family, **kw):
    par, kin, lim, q0, fo = rig
    return SY.run_system_episode(seed, family, par, kin, lim, q0, fo, **kw)

def test_stow_keyframe_matches_the_documented_pose_and_is_inside_the_windows(rig):
    par, kin, lim, q0, fo = rig
    assert np.allclose(np.degrees(q0[:5]), STOW_DEG)
    assert np.all(q0[:5] >= kin.lo) and np.all(q0[:5] <= kin.hi)

@pytest.mark.parametrize("seed", range(10))
def test_stow_pose_is_free_in_every_scenario_tried(rig, seed):
    from robo_arm_mjcf import planner as P
    sc = SCN.make_scenario(seed, "S2")
    assert not P.CollisionChecker(sc).collides(rig[3][:5], 0.0)

def test_truth_ablation_has_exact_poses(rig):
    r = run(rig, 0, "S2", perception = "truth")
    assert r.success and r.pos_error_mm == 0.0 and r.yaw_error_deg == pytest.approx(0.0, abs = 1e-9) and r.obstacle_miscount == 0
    assert r.perception_s < 0.05 and not r.perception_failed

@pytest.mark.parametrize("family,seed", [("S1", 0), ("S2", 0), ("S2", 3)])
def test_rendered_perception_episode_succeeds(rendering, rig, family, seed):
    r = run(rig, seed, family)
    assert r.stage == "executed" and r.success and not r.perception_failed
    assert r.pos_error_mm < 1.0 and abs(r.yaw_error_deg) < 2.0 and abs(r.jaw_error_mm) < 1.0
    assert r.noise_sigma == PC.NOISE_SIGMA_NOMINAL and r.camera_error is None

def test_perception_only_run_stops_before_planning(rendering, rig):
    r = run(rig, 1, "S2", execute = False)
    assert r.stage == "perception" and r.outcome is None and r.pos_error_mm < 1.0

def test_randomised_parameters_are_deterministic_and_in_range(rig):
    a = run(rig, 5, "S1", perception = "truth", k = 1.0)
    b = run(rig, 5, "S1", perception = "truth", k = 1.0)
    assert a.camera_error == b.camera_error and a.noise_sigma == b.noise_sigma
    assert np.linalg.norm(a.camera_error.translation_mm) <= 3.0 and 0.0 <= a.noise_sigma <= 6.0
    sig = [SY.draw_noise_sigma(np.random.default_rng(s), 1.0) for s in range(400)]
    assert min(sig) < 0.5 and max(sig) > 5.5 and min(sig) >= 0.0
    assert all(SY.draw_noise_sigma(np.random.default_rng(s), 0.0) == 2.0 for s in range(5))

def test_a_large_calibration_error_is_a_perception_failure_and_costs_the_grasp(rendering, rig):
    err = C.CameraError((0, 0, 0), (math.radians(3.5), 0, 0))                # about 27 mm at the table
    r = run(rig, 1, "S1", camera_error = err)
    assert r.pos_error_mm > SY.PERCEPTION_FAIL_MM and r.perception_failed
    assert not r.success                                                     # the jaws close beside the cube

def test_estimated_scenario_keeps_the_target_and_replaces_the_rest():
    sc = SCN.make_scenario(2, "S2")
    est = PC.Perception(True, "", (111.0, -99.0), 0.7, ((120.0, 1.0),))
    e = SY.estimated_scenario(sc, est)
    assert e.pick_xy == (111.0, -99.0) and e.yaw == 0.7 and e.obstacles == ((120.0, 1.0),)
    assert e.place_xy == sc.place_xy and e.seed == sc.seed and e.family == sc.family

def test_perception_failed_flags():
    bad = SY.SystemResult(0, "S1", "perception", estimate = PC.Perception(False, "no cube detected"))
    assert bad.perception_failed and not bad.success
    ok = SY.SystemResult(0, "S1", "executed", estimate = PC.Perception(True, "", (1.0, 1.0), 0.1), pos_error_mm = 5.0, yaw_error_deg = 3.0)
    assert not ok.perception_failed
    assert SY.SystemResult(0, "S1", "executed", estimate = PC.Perception(True), pos_error_mm = 21.0, yaw_error_deg = 0.0).perception_failed
    assert SY.SystemResult(0, "S1", "executed", estimate = PC.Perception(True), pos_error_mm = 1.0, yaw_error_deg = -21.0).perception_failed

# ---------------------------------------------------------------------------------------------------- Ccategories

def test_a_successful_episode_has_no_category(rig):
    r = run(rig, 0, "S1", perception = "truth")
    assert r.success and r.category == "" and r.events.perception_failure is None and r.cycle_time_s > 5.0

def test_perception_failure_event_and_category_when_nothing_is_detected(rig, monkeypatch):
    monkeypatch.setattr(PC, "perceive", lambda *a, **k: PC.Perception(False, "no cube blob"))
    par, kin, lim, q0, fo = rig
    r = SY.run_system_episode(0, "S1", par, kin, lim, q0, fo)
    assert r.stage == "perception" and r.category == "perception_failure"
    assert r.events.perception_failure == FL.PERCEPTION_TIME and r.outcome is None

def test_wrong_estimate_that_still_succeeds_is_not_classified(rig, monkeypatch):
    """A perception failure is an event, the category is only given to a failed episode (earliest-event rule)."""
    r = run(rig, 0, "S1", perception = "truth", pose_error = (0.0, 0.0, 0.0))
    assert r.success and r.category == ""

def test_wrong_estimate_that_fails_is_a_perception_failure(rig):
    r = run(rig, 0, "S1", perception = "truth", pose_error = (0.0, 40.0, 0.0))       # 40 mm across the jaw axis: above the 20 mm limit
    assert r.perception_failed and r.events.perception_failure == FL.PERCEPTION_TIME
    assert not r.success and r.category == "perception_failure"

def test_planning_failure_category(rig, monkeypatch):
    from robo_arm_mjcf import planner as P

    def fail(*a, **k):
        raise P.PlanningFailure("no path")

    monkeypatch.setattr(P, "plan_episode", fail)
    r = run(rig, 0, "S1", perception = "truth")
    assert r.stage == "planning" and r.category == "planning_failure" and r.events.planning_failure == FL.PLANNING_TIME

def test_perception_failure_precedes_a_later_planning_failure(rig, monkeypatch):
    from robo_arm_mjcf import planner as P
    monkeypatch.setattr(P, "plan_episode", lambda *a, **k: (_ for _ in ()).throw(P.PlanningFailure("no path")))
    r = run(rig, 0, "S1", perception = "truth", pose_error = (0.0, 40.0, 0.0))
    assert r.category == "perception_failure" and r.events.planning_failure == FL.PLANNING_TIME

def test_physical_failure_is_classified_through_the_system_layer(rig):
    r = run(rig, 1, "S2", perception = "truth", collision_free = False)
    assert not r.success and r.category == "collision" and r.events.collision is not None

def test_inject_pose_error_moves_along_and_across_the_true_jaw_axis(rig):
    par, kin, lim, q0, fo = rig
    sc = SCN.make_scenario(0, "S1")
    est = PC.Perception(True, "", tuple(sc.pick_xy), float(sc.yaw) % (math.pi / 2), ())
    arm_yaw = math.atan2(sc.pick_xy[1], sc.pick_xy[0])
    jaw = arm_yaw + math.pi / 2 - float(kin.roll_for(np.array(arm_yaw), np.array(sc.yaw)))
    e = SY.inject_pose_error(sc, est, kin, 5.0, 0.0, 0.0)
    d = np.array(e.cube_xy) - np.array(est.cube_xy)
    assert np.linalg.norm(d) == pytest.approx(5.0) and d @ [math.cos(jaw), math.sin(jaw)] == pytest.approx(5.0)
    e = SY.inject_pose_error(sc, est, kin, 0.0, 3.0, 0.0)
    d = np.array(e.cube_xy) - np.array(est.cube_xy)
    assert np.linalg.norm(d) == pytest.approx(3.0) and abs(d @ [math.cos(jaw), math.sin(jaw)]) < 1e-9
    e = SY.inject_pose_error(sc, est, kin, 0.0, 0.0, 10.0)
    assert PC.yaw_error_deg(e.cube_yaw, est.cube_yaw) == pytest.approx(10.0)

def test_jaw_error_reported_equals_the_injected_value(rig):
    r = run(rig, 2, "S1", perception = "truth", pose_error = (4.0, 2.0, 0.0), execute = False)
    assert r.jaw_error_mm == pytest.approx(4.0, abs = 1e-6) and r.pos_error_mm == pytest.approx(math.hypot(4.0, 2.0))

@pytest.mark.parametrize("name,family", [("C0", "S1"), ("A1", "S1"), ("A2", "S2"), ("A3", "S2")])
def test_protocol_configurations_run(rendering, rig, name, family):
    par, kin, lim, q0, fo = rig
    r = SY.run_config(name, 0, family, par, kin, lim, q0, fo)
    assert r.stage == "executed" and r.outcome is not None
    if r.outcome.success:
        assert r.category == ""
    else:
        assert r.category in FL.CATEGORIES and r.category != "unclassified"
    assert (name == "A2") == (r.pos_error_mm == 0.0)

def test_unknown_configuration_is_rejected(rig):
    par, kin, lim, q0, fo = rig
    with pytest.raises(ValueError):
        SY.run_config("R9", 0, "S1", par, kin, lim, q0, fo)

# ---------------------------------------------------------------------------------------------------- R1 to R4
def test_randomised_configurations_are_defined_with_the_protocol_scales():
    assert [SY.CONFIG_KWARGS[n]["k"] for n in ("R1", "R2", "R3", "R4")] == [0.5, 1.0, 1.5, 2.0]

def test_a_randomised_episode_records_its_draw_and_is_reproducible(rendering, rig):
    par, kin, lim, q0, fo = rig
    a = SY.run_config("R2", 4, "S1", par, kin, lim, q0, fo)
    b = SY.run_config("R2", 4, "S1", par, kin, lim, q0, fo)
    assert a.randomisation is not None and a.randomisation.k == 1.0 and a.randomisation.values == b.randomisation.values
    assert a.outcome.state_hash == b.outcome.state_hash
    assert SY.run_config("C0", 4, "S1", par, kin, lim, q0, fo).randomisation is None

def test_randomisation_does_not_change_the_nominal_model_for_the_next_episode(rig):
    par, kin, lim, q0, fo = rig
    SY.run_system_episode(3, "S1", par, kin, lim, q0, fo, perception = "truth", k = 2.0)
    a = SY.run_system_episode(3, "S1", par, kin, lim, q0, fo, perception = "truth")
    b = SY.run_system_episode(3, "S1", par, kin, lim, q0, fo, perception = "truth")
    assert a.outcome.state_hash == b.outcome.state_hash