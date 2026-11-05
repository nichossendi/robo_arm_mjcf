import csv
from dataclasses import replace

import pytest

from robo_arm_mjcf import cad_params as P

def test_j1_stack_levels():
    st = P.j1_stack()
    assert st["servo_bottom"] == pytest.approx(0.5)       # recessed in the base plate opening
    assert st["servo_lid"] == pytest.approx(38.4)
    assert st["deck_bottom"] == pytest.approx(30.0)
    assert st["deck_t"] == pytest.approx(9.4)            # lid is 8.4 above the flange top, plus a 1 mm gap
    assert st["deck_top"] == pytest.approx(39.4)
    assert st["lid_to_seat"] == pytest.approx(1.0)
    assert (st["brg1_bottom"], st["brg1_top"]) == pytest.approx((39.4, 46.4))
    assert (st["brg2_bottom"], st["brg2_top"]) == pytest.approx((51.4, 58.4))
    assert st["bearing_spacing"] == pytest.approx(12.0)
    assert st["horn_top"] == pytest.approx(46.4)          # spigot floor underside sits on the horn
    assert st["turret_bottom"] == pytest.approx(59.0)
    assert st["turret_top"] == pytest.approx(63.0)
    assert st["skirt_to_lid"] == pytest.approx(1.0)

def test_shoulder_height_budget_for_the_chosen_z0():
    b = P.shoulder_height_budget()
    assert b["z0_min"] == pytest.approx(75.15)
    assert b["margin"] == pytest.approx(P.Z0 - 75.15)
    assert P.Z0 >= b["z0_min"]

def test_earlier_z0_values_would_not_fit_the_stack():
    assert P.shoulder_height_budget(z0 = 60.0)["margin"] < 0      
    assert P.shoulder_height_budget(z0 = 75.0)["margin"] < 0

def test_the_bearing_pair_fits_at_z0_80_only_because_the_yaw_servo_is_recessed(monkeypatch):
    """The J1 stack alone allows z0 = 80. z0 = 90 is set by the tool."""
    assert P.shoulder_height_budget(z0 = 80.0)["margin"] > 0
    monkeypatch.setattr(P, "YAW_SERVO_BOTTOM", P.BASE_T + 1.0)   # servo standing on the plate, as first drawn
    assert P.shoulder_height_budget(z0 = 80.0)["margin"] < 0
    assert 80.0 - P.HUB_D / 2 - P.j1_stack()["turret_top"] < P.HUB_TO_TURRET_MIN

def test_a_sat_on_thrust_bearing_would_pass_most_of_the_tipping_moment_to_the_servo():
    tip = P.turret_tipping()
    assert tip["tipping_moment_nm"] == pytest.approx(0.438, abs = 0.001)
    assert tip["thrust_only_to_servo_nm"] > 0.5 * tip["tipping_moment_nm"]
    assert tip["pair_radial_load_n"] == pytest.approx(tip["tipping_moment_nm"] / 0.012)

def test_chosen_design_keeps_the_day2_wrist_to_shoulder_offset():
    assert P.Z0 - P.L3 == P.D2_EQUIVALENT.z0 - P.D2_EQUIVALENT.L3 == -40.0
    assert (P.L1, P.L2) == (P.D2_EQUIVALENT.L1, P.D2_EQUIVALENT.L2)

def test_servo_derived_values():
    s = P.SERVO
    assert s.case_h == pytest.approx(37.9)
    assert s.far_end == pytest.approx(30.7)
    assert s.body_centre_x == pytest.approx(-10.35)
    assert s.flange_top_below_lid == pytest.approx(8.4)
    assert s.protrusion == pytest.approx(13.4)
    xs = sorted({round(x, 2) for x, _ in s.hole_positions()})
    assert xs == [-35.1, 14.4]

def test_shoulder_and_elbow_y_positions():
    sy, ey = P.shoulder_y(), P.elbow_y()
    assert sy["cheek_inner"] == pytest.approx(17.4)
    assert sy["cheek_outer"] == pytest.approx(21.4)
    assert sy["servo_lid"] == pytest.approx(13.0)
    assert sy["spline_top"] == pytest.approx(8.0)
    assert sy["overall_width"] == pytest.approx(101.8)
    assert ey["hub_inner"] == pytest.approx(-11.4)
    assert ey["hub_centre"] == pytest.approx(-16.4)

def test_the_hub_faces_the_horn_faces_on_both_joints():
    sy = P.shoulder_y()
    # horn plate stands horn_stack proud of the spline end, towards the hub: its face is the hub face
    assert sy["spline_top"] - P.SERVO.horn_stack == pytest.approx(sy["hub_half"])

def test_all_stack_checks_pass():
    bad = [(n, d) for n, ok, d in P.stack_checks() if not ok]
    assert not bad, bad

def test_flange_height_changes_the_deck_thickness_not_the_stack():
    s = replace(P.SERVO, flange_bottom = 30.0)
    assert P.j1_stack(s)["deck_t"] == pytest.approx(6.4)
    assert P.j1_stack(s)["turret_top"] == pytest.approx(P.j1_stack()["turret_top"])

def test_a_taller_servo_raises_the_whole_stack():
    s = replace(P.SERVO, overall_h = P.SERVO.overall_h + 3.0)
    assert P.j1_stack(s)["turret_top"] == pytest.approx(P.j1_stack()["turret_top"] + 3.0)
    assert P.min_shoulder_height(s) == pytest.approx(P.min_shoulder_height() + 3.0)

def test_a_taller_case_above_the_flange_thickens_the_deck():
    s = replace(P.SERVO, boss_h = 4.0)          # a smaller boss makes the case taller for the same overall height
    assert P.j1_stack(s)["deck_t"] == pytest.approx(s.flange_top_below_lid + P.BEARING_SEAT_GAP)
    assert P.j1_stack(s)["lid_to_seat"] == pytest.approx(P.BEARING_SEAT_GAP)

def test_a_horn_larger_than_the_spigot_bore_is_caught(monkeypatch):
    monkeypatch.setattr(P, "SERVO", replace(P.SERVO, horn_d = 25.0))
    failed = [n for n, ok, _ in P.stack_checks() if not ok]
    assert failed == ["horn fits inside the spigot"]

def test_plate_opening_reaches_past_the_flange_screws():
    x0, x1, hw = P.plate_opening()
    xs = [x for x, _ in P.SERVO.hole_positions()]
    assert x0 == pytest.approx(min(xs) - P.SCREW_HEAD_ACCESS) and x1 == pytest.approx(max(xs) + P.SCREW_HEAD_ACCESS)
    assert hw == pytest.approx(10.15)

def test_measurements_override_provisional_values(tmp_path):
    f = tmp_path / "m.csv"
    rows = P.measurement_template()
    for r in rows:
        if r["parameter"] == "boss_h":
            r["measured_mm"] = "6.2"
    with open(f, "w", newline = "") as fh:
        w = csv.DictWriter(fh, fieldnames = list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    s = P.ServoMech.from_measurements(f)
    assert s.boss_h == 6.2 and s.flange_t == P.SERVO.flange_t

def test_unknown_measurement_name_is_rejected(tmp_path):
    f = tmp_path / "m.csv"
    f.write_text("parameter, provisional_mm, measured_mm, how_to_measure\nnot_a_field, 1, 2, x\n")
    with pytest.raises(ValueError):
        P.ServoMech.from_measurements(f)

def test_measurement_template_lists_every_provisional_field():
    names = [r["parameter"] for r in P.measurement_template()]
    assert tuple(names) == P.ServoMech.PROVISIONAL

def test_fusion_parameter_names_are_unique_and_flag_provisional_ones():
    rows = P.fusion_parameters()
    names = [r[0] for r in rows]
    assert len(names) == len(set(names))
    assert all("PROVISIONAL" in c for n, e, c in rows if n.startswith("servo_") and n not in ("servo_l", "servo_w", "servo_h"))