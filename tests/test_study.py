import math

import numpy as np
import pytest

from robo_arm_mjcf.kinematics import task_points, to_polar
from robo_arm_mjcf.statics import ArmDesign, MassAssumptions, SAFETY_FACTOR, capacity_nm
from robo_arm_mjcf.study import (
    REACH_MARGIN, best_per_topology, candidate_designs, evaluate_design, max_tcp_height_mm, run_sweep,
    sensitivity, wrist_tilt_table,
)

XY = task_points(300, seed = 0, x_centre = 180.0)   # the superseded v0.2 areas, the hand calculations below use them
XY_NEAR = task_points(300, seed = 0, x_centre = 150.0)
REACHABLE = dict(L1 = 140.0, L2 = 140.0, L3 = 100.0, z0 = 100.0)  # reaches every point of XY at both heights
SMALL = candidate_designs(l12 = (120, 140), l3 = (100,), z0 = (80, 100))

def D(topology = "baseline", **kw):
    return ArmDesign(**{**REACHABLE, **kw}, topology = topology)

def test_task_points_x_centre_moves_the_areas():
    r_far, _ = to_polar(task_points(10, seed = 0, x_centre = 180.0))
    r_near, _ = to_polar(task_points(10, seed = 0, x_centre = 150.0))
    assert r_far.max() == pytest.approx(math.hypot(220, 130))
    assert r_near.max() == pytest.approx(math.hypot(190, 130))
    assert r_near.max() < r_far.max()

def test_evaluate_design_is_deterministic():
    assert repr(evaluate_design(D(), XY).row()) == repr(evaluate_design(D(), XY).row())

def test_unreachable_design_is_flagged_with_nan_torques_not_crashing():
    r = evaluate_design(ArmDesign(60, 60, 100, 90, "baseline"), XY)
    assert r.reach_fraction < 1.0 and not r.geometric_ok
    assert math.isnan(r.tau_shoulder) and not r.torque_ok

def test_reachable_design_gets_finite_numbers():
    r = evaluate_design(D(), XY)
    assert r.reach_fraction == 1.0
    assert all(math.isfinite(x) for x in (r.tau_shoulder, r.util_shoulder, r.reach_ratio_max, r.yaw_util))

def test_reach_margin_rule_is_enforced():
    # Full-extension design in the near-area scenario passes, the same arm against the far areas
    # reaches every point but has too little margin and geometry must say so.
    near = evaluate_design(D(), XY_NEAR)
    far = evaluate_design(D(), XY)
    assert near.reach_ratio_max <= REACH_MARGIN
    assert far.reach_ratio_max > REACH_MARGIN and not far.geometric_ok

def test_reach_ratio_matches_hand_calculation():
    # Far corner (220, +-130), r = 255.5 mm, carry height 75 mm: wrist at (255.5, 175), shoulder at (0, 100).
    r = evaluate_design(D(), XY)
    expected = math.hypot(math.hypot(220, 130), 175 - 100) / 280.0
    assert r.reach_ratio_max == pytest.approx(expected, rel = 1e-9)

def test_utilisation_matches_definition_for_worst_pose():
    d = D()
    r = evaluate_design(d, XY)
    assert r.util_shoulder == pytest.approx(SAFETY_FACTOR * r.tau_shoulder / capacity_nm(d, "shoulder"))
    assert r.util_max == max(r.util_shoulder, r.util_elbow, r.util_wrist)

def test_lower_derate_raises_utilisation_by_the_inverse_ratio():
    hi = evaluate_design(D(), XY, derate = 0.8)
    lo = evaluate_design(D(), XY, derate = 0.4)
    assert lo.util_shoulder == pytest.approx(2.0 * hi.util_shoulder, rel = 1e-9)

def test_lower_supply_voltage_raises_utilisation():
    assert evaluate_design(D(), XY, volts = 4.8).util_shoulder > evaluate_design(D(), XY, volts = 6.0).util_shoulder

def test_heavier_structure_raises_shoulder_torque():
    assert evaluate_design(D(), XY, a = MassAssumptions(struct_scale = 1.3)).tau_shoulder > evaluate_design(D(), XY).tau_shoulder

def test_remote_elbow_lowers_the_shoulder_load_of_the_same_geometry():
    assert evaluate_design(D("remote_elbow"), XY).tau_shoulder < evaluate_design(D("baseline"), XY).tau_shoulder

def test_dual_shoulder_has_the_same_torque_but_more_capacity():
    base = evaluate_design(D("baseline"), XY)
    dual = evaluate_design(D("dual_shoulder"), XY)
    assert dual.tau_shoulder == pytest.approx(base.tau_shoulder, rel = 1e-9)  # servos on the turret: no extra arm load
    assert dual.util_shoulder < base.util_shoulder

def test_sweep_runs_and_best_is_sorted_and_nonempty():
    res = run_sweep(XY_NEAR, SMALL)
    assert len(res) == len(SMALL)
    best = best_per_topology(res, n = 3)
    for rows in best.values():
        assert len(rows) > 0  # the near-area scenario has feasible designs in this grid
        utils = [round(r.util_max, 3) for r in rows]
        assert utils == sorted(utils)
        assert all(r.geometric_ok for r in rows)

def test_sweep_is_deterministic():
    # Rows hold NaN for unreachable designs and NaN != NaN, so compare their text form.
    a = [r.row() for r in run_sweep(XY_NEAR, SMALL)]
    b = [r.row() for r in run_sweep(XY_NEAR, SMALL)]
    assert repr(a) == repr(b)
    assert any(math.isnan(r["tau_shoulder_Nm"]) for r in a) and any(r["geometric_ok"] for r in a)

def test_sensitivity_grid_size_and_monotonicity():
    rows = sensitivity(D("remote_elbow"), XY, derates = (0.4, 0.6), volts = (4.8, 6.0), struct_scales = (1.0,))
    assert len(rows) == 4
    by = {(r["derate"], r["volts"]): r["util_max"] for r in rows}
    assert by[(0.4, 4.8)] > by[(0.6, 4.8)] > by[(0.6, 6.0)]

def test_wrist_tilt_zero_when_pointing_down_and_largest_when_horizontal():
    rows = {r["tool_angle_deg"]: r for r in wrist_tilt_table(D())}
    assert rows[-90]["tau_wrist_Nm"] == pytest.approx(0.0, abs = 1e-5)
    assert rows[0]["util_wrist"] == max(r["util_wrist"] for r in rows.values())
    assert rows[-60]["util_wrist"] == pytest.approx(rows[0]["util_wrist"] * math.cos(math.radians(60)), rel = 1e-2)

def test_candidate_designs_count():
    assert len(candidate_designs(l12 = (100, 110), l3 = (95,), z0 = (60, 70))) == 3 * 2 * 2 * 1 * 2

def test_max_tcp_height():
    d = D()
    # At r = 0 with the wrist straight up the TCP is z0 + (L1 + L2) - L3.
    assert max_tcp_height_mm(d, 0.0) == pytest.approx(100 + 280 - 100)
    assert max_tcp_height_mm(d, 281.0) != max_tcp_height_mm(d, 281.0)  # NaN beyond reach
    # Pythagoras check at r = 168 mm: sqrt(280^2 - 168^2) = 224.
    assert max_tcp_height_mm(d, 168.0) == pytest.approx(100 + 224 - 100)
    assert max_tcp_height_mm(d, 168.0, margin = 0.95) < max_tcp_height_mm(d, 168.0)

def test_select_respects_caps_and_ordering():
    from robo_arm_mjcf.study import select, near_optimal_ranges, margin_cost_table, breakeven_derate
    res = run_sweep(XY_NEAR, SMALL)
    # On SMALL at x_centre = 150 the geometrically feasible remote_elbow designs have reach ratio 0.865-0.931
    # and elbow fold 124.8-128.4 deg, so caps of 0.92 / 125 deg leave none. Use caps that keep some designs
    # and still exclude one (140/140 at z0 = 100 folds 128.4 deg), so the test shows the caps are applied.
    feasible = [r for r in res if r.design.topology == "remote_elbow" and r.geometric_ok]
    rows = select(res, "remote_elbow", max_reach_ratio = 0.94, max_fold_deg = 128.0)
    assert rows and all(r.reach_ratio_max <= 0.94 and r.fold_max_deg <= 128.0 for r in rows)
    assert len(rows) < len(feasible)
    assert select(res, "remote_elbow", max_reach_ratio = 0.92, max_fold_deg = 125.0) == []
    assert [round(r.util_max, 3) for r in rows] == sorted(round(r.util_max, 3) for r in rows)
    rng = near_optimal_ranges(rows, tol = 0.05)
    assert rng["L1"][0] <= rng["L1"][1] and rng["n_near_optimal"] >= 1
    assert near_optimal_ranges([]) == {}
    table = margin_cost_table(res, "remote_elbow", caps = (0.95, 0.80))
    assert table[0]["n_designs"] >= table[1]["n_designs"]
    assert breakeven_derate(rows[0]) == pytest.approx(0.6 * rows[0].util_max)

# ---- base-yaw span (depends on where the areas are, not on the arm) --------------------------------------------

def test_yaw_span_values_for_the_candidate_x_centres():
    from robo_arm_mjcf.study import SPAN_LIMIT_DEG, YAW_SPAN_MARGIN_DEG, yaw_ok, yaw_span_deg
    assert SPAN_LIMIT_DEG == 120.0 and YAW_SPAN_MARGIN_DEG == 10.0
    # extremes are the outer corners (x_centre + 40, +-130): span = 2 * atan2(130, x_centre - 40)
    for xc in (150.0, 165.0, 180.0):
        xy = task_points(50, seed = 1, x_centre = xc)
        assert yaw_span_deg(xy) == pytest.approx(2 * math.degrees(math.atan2(130.0, xc - 40.0)), abs = 1e-9)
        assert yaw_ok(xy)
    assert yaw_span_deg(task_points(50, seed = 1, x_centre = 150.0)) == pytest.approx(99.52, abs = 0.01)

def test_areas_too_close_to_the_base_exceed_the_yaw_span():
    from robo_arm_mjcf.study import yaw_ok, yaw_span_deg
    xy = task_points(50, seed = 1, x_centre = 100.0)
    assert yaw_span_deg(xy) > 110.0 and not yaw_ok(xy)

def test_sharing_efficiency_scales_only_the_shoulder_utilisation():
    from robo_arm_mjcf.statics import ArmDesign
    d = ArmDesign(140, 140, 115, 75, "dual_shoulder")
    base = evaluate_design(d, XY_NEAR)
    low = evaluate_design(d, XY_NEAR, sharing = 0.6)
    assert low.util_shoulder == pytest.approx(base.util_shoulder * 0.8 / 0.6)
    assert low.util_elbow == pytest.approx(base.util_elbow)
    assert low.util_wrist == pytest.approx(base.util_wrist)

def test_raising_z0_and_l3_together_leaves_the_results_unchanged():
    from robo_arm_mjcf.statics import ArmDesign
    a = evaluate_design(ArmDesign(140, 140, 100, 60, "dual_shoulder"), XY_NEAR)
    b = evaluate_design(ArmDesign(140, 140, 115, 75, "dual_shoulder"), XY_NEAR)
    assert b.reach_fraction == a.reach_fraction == 1.0
    assert b.util_shoulder == pytest.approx(a.util_shoulder, rel = 1e-9)
    assert b.fold_max_deg == pytest.approx(a.fold_max_deg, abs = 1e-9)
    assert b.reach_ratio_max == pytest.approx(a.reach_ratio_max, abs = 1e-9)

def test_chosen_cad_design_gives_the_day2_results():
    """L3 = 120 and z0 = 80 (CAD) against L3 = 100 and z0 = 60 (study): same wrist position relative to the shoulder."""
    from robo_arm_mjcf import cad_params as P
    a = evaluate_design(P.DAY2_EQUIVALENT, XY_NEAR)
    b = evaluate_design(P.CHOSEN, XY_NEAR)
    for field in ("reach_fraction", "span2_deg", "span3_deg", "span4_deg", "fold_max_deg", "reach_ratio_max",
                  "tau_shoulder", "tau_elbow", "util_shoulder", "util_elbow", "moving_mass_g", "yaw_util"):
        assert getattr(b, field) == pytest.approx(getattr(a, field), rel = 1e-9, abs = 1e-9), field
    assert b.elbow_zmin_mm == pytest.approx(a.elbow_zmin_mm + 20.0)     # only the absolute elbow height changes, in the safe direction