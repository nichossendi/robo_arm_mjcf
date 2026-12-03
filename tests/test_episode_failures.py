"""Each failure category produced by a real episode and the secondary metrics of the episode runner."""

import dataclasses
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import episode as E  # noqa: E402
from robo_arm_mjcf import failure as FL  # noqa: E402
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

def run(rig, sc, plan = None, **kw):
    par, kin, lim, q_ready, fo = rig
    plan = plan or P.plan_episode(kin, lim, sc, q_ready, fo)
    return plan, E.run_episode(sc, plan, SC.build_scene(sc, True), par, **kw)

@pytest.fixture(scope = "module")
def good(rig):
    sc = SCN.make_scenario(0, "S1")
    return sc, run(rig, sc)

def test_success_has_no_category_and_no_events(good):
    _, (_, o) = good
    assert o.success and o.category == "" and o.events == FL.Events()

def test_secondary_metrics_of_a_success(good):
    _, (_, o) = good
    assert 0.0 <= o.saturation <= 1.0
    assert 0.0 <= o.carry_offset_mm < FL.DROP_DISTANCE_MM
    assert 0.0 < o.pad_table_clearance_mm < 20.0              # a distance, measured before the fingers close
    assert o.cycle_time_s > 5.0 and np.isfinite(o.place_error_mm)

def test_grasp_failure_when_the_gripper_never_closes(rig, good):
    sc, (plan, _) = good
    open_plan = dataclasses.replace(plan, q = plan.q.copy())
    open_plan.q[plan.segment("close")[0]:, 5] = rig[4]
    _, o = run(rig, sc, open_plan)
    assert not o.success and o.category == "grasp_failure"
    assert o.events.grasp_failure == pytest.approx(plan.segment("rise_pick")[1] * T.FRAME)
    assert o.events.drop_in_transit is None                    # a cube that was never lifted cannot be dropped
    assert o.events.placement_error is not None                # the later event exists but is not the first

def test_drop_in_transit_when_the_gripper_opens_during_the_transfer(rig, good):
    sc, (plan, _) = good
    a, b = plan.segment("transfer")
    dropping = dataclasses.replace(plan, q = plan.q.copy())
    dropping.q[a + (b - a) // 3:plan.segment("settle_place_lo")[1], 5] = rig[4]
    _, o = run(rig, sc, dropping)
    assert not o.success and o.category == "drop_in_transit"
    assert o.events.grasp_failure is None and o.carry_offset_mm > FL.DROP_DISTANCE_MM
    t0, t1 = plan.segment("rise_pick")[1] * T.FRAME, plan.segment("release")[0] * T.FRAME
    assert t0 <= o.events.drop_in_transit < t1

def test_placement_error_when_the_target_is_elsewhere(rig, good):
    sc, (plan, _) = good
    moved = dataclasses.replace(sc, place_xy = (sc.place_xy[0], sc.place_xy[1] - 40.0))
    _, o = run(rig, moved, plan)
    assert o.category == "placement_error" and "1" in o.failed
    assert o.events == FL.Events(placement_error = plan.segment("release")[1] * T.FRAME + E.SETTLE_AFTER_RELEASE_S)

def test_collision_category_from_a3(rig):
    par, kin, lim, q_ready, fo = rig
    sc = SCN.make_scenario(1, "S2")
    plan = P.plan_episode(kin, lim, sc, q_ready, fo, collision_free = False)
    _, o = run(rig, sc, plan)
    assert not o.success and o.category == "collision" and o.events.collision is not None
    assert o.events.collision < plan.segment("release")[0] * T.FRAME

def test_timeout_when_the_limit_passes_before_the_release_finishes(rig, good, monkeypatch):
    sc, (plan, _) = good
    monkeypatch.setattr(E, "EPISODE_LIMIT_S", 4.0)
    _, o = run(rig, sc, plan)
    assert not o.success and o.category == "timeout" and o.failed == ["time"]
    assert o.events.timeout == 4.0 and np.isnan(o.place_error_mm)

def test_timeout_when_only_the_evaluation_is_late(rig, good, monkeypatch):
    sc, (plan, _) = good
    t_rel = plan.segment("release")[1] * T.FRAME
    monkeypatch.setattr(E, "EPISODE_LIMIT_S", t_rel + 0.5)     # the gripper has opened but the evaluation 1 s later is too late
    _, o = run(rig, sc, plan)
    assert o.failed == ["time"] and o.category == "timeout"

def test_sim_instability_stops_the_episode_and_takes_precedence(rig, good, monkeypatch):
    sc, (plan, _) = good
    orig = E.Monitor.__call__

    def bad(self, data):
        orig(self, data)
        if data.time > 3.0:
            data.qpos[0] = float("nan")
            orig(self, data)

    monkeypatch.setattr(E.Monitor, "__call__", bad)
    _, o = run(rig, sc, plan)
    assert not o.success and o.category == "sim_instability" and o.failed == ["instability"]
    assert 3.0 < o.events.sim_instability < 3.1

def test_monitor_raises_on_nan_and_on_a_new_warning(rig):
    sc = SCN.make_scenario(0, "S1")
    m = SC.build_scene(sc, True)
    mon = E.Monitor(m)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    mon(d)
    d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number += 1
    with pytest.raises(E.SimInstability, match = "warning"):
        mon(d)
    d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number = 0
    mon2 = E.Monitor(m)
    d.qvel[0] = float("inf")
    with pytest.raises(E.SimInstability, match = "non-finite"):
        mon2(d)

def test_every_failed_episode_is_classified(rig):
    """Across failures of several kinds no episode ends as unclassified."""
    par, kin, lim, q_ready, fo = rig
    cats = []
    for seed in range(4):
        sc = SCN.make_scenario(seed, "S2")
        plan = P.plan_episode(kin, lim, sc, q_ready, fo, collision_free = False)
        _, o = run(rig, sc, plan)
        if not o.success:
            cats.append(o.category)
    assert cats and "unclassified" not in cats and all(c in FL.CATEGORIES for c in cats)