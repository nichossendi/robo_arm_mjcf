"""CAD part 2: wrist, roll and gripper parameters (tool_params) and reference models (cad_tool)."""

import csv
import itertools
import math

import pytest

from robo_arm_mjcf import cad_params as P
from robo_arm_mjcf import tool_params as TL

def test_micro_servo_outline_and_derived_values():
    m = TL.MICRO
    assert (m.body_l, m.body_w, m.overall_h, m.flange_len) == (23.0, 12.2, 32.0, 32.0)   # text sources
    assert m.case_h == pytest.approx(26.0)
    assert m.far_end == pytest.approx(17.0)
    assert m.protrusion == pytest.approx(13.5)
    assert len(m.hole_positions()) == 2                       # one hole per flange end
    assert sorted(round(x, 2) for x, _ in m.hole_positions()) == [-19.25, 8.25]

def test_mg996r_still_has_four_holes():
    assert len(P.SERVO.hole_positions()) == 4

def test_gripper_opening_meets_f04_and_closes_below_the_object():
    g0, g1 = TL.opening_range()
    assert g0 == pytest.approx(20.0) and g0 < TL.OBJECT_SIDE
    assert g1 >= 50.0
    assert g1 == pytest.approx(20.0 + 2 * 8.5 * math.radians(110.0))

def test_grip_force_from_the_rack_and_pinion():
    tau = 0.6 * 2.2 * 0.0980665                               # MG90S usable torque at 6 V
    assert TL.grip_force_n() == pytest.approx(0.6 * tau / (2 * 0.0085))
    loads = TL.finger_load_cases()
    assert loads["grip_nominal"] < loads["fatigue"] < loads["static_stall"]

def test_tool_stack_puts_the_tcp_at_l3_with_clearances():
    st = TL.tool_stack()
    assert st["tcp"] == pytest.approx(P.L3)
    assert st["pad_0"] < st["tcp"] < st["pad_1"]
    assert st["table"] - st["pad_1"] >= TL.FINGERTIP_CLEARANCE_MIN
    assert st["object_top"] - st["guide_bot"] >= TL.BODY_TO_OBJECT_MIN
    assert st["roll_case_top"] > 0 and st["roll_plate_top"] < st["roll_out"] < st["g_case_top"] < st["pinion_0"]

def test_all_tool_checks_pass():
    bad = [(n, d) for n, ok, d in TL.tool_checks() if not ok]
    assert not bad, bad

def test_a_thinner_finger_fails_the_fatigue_check(monkeypatch):
    monkeypatch.setattr(TL, "FINGER_T", 3.0)
    assert any(not ok and n.startswith("P-06") for n, ok, _ in TL.tool_checks())

def test_wrist_bracket_hub_sits_outside_the_horn():
    wy = TL.wrist_y()
    assert wy["spline_top"] == pytest.approx(TL.WRIST_BLOCK_HALF - TL.MICRO.protrusion)
    assert wy["hub_inner"] == pytest.approx(wy["spline_top"] - TL.MICRO.horn_stack)
    assert wy["hub_outer"] < -TL.WRIST_BLOCK_HALF

def test_micro_measurement_template_and_file(tmp_path):
    rows = P.measurement_template(TL.MICRO)
    assert [r["parameter"] for r in rows] == list(P.ServoMech.PROVISIONAL)
    f = tmp_path / "m.csv"
    rows[0]["measured_mm"] = "5.5"
    with open(f, "w", newline = "") as fh:
        w = csv.DictWriter(fh, fieldnames = list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    s = P.ServoMech.from_measurements(f, base = TL.MICRO)
    assert s.boss_h == 5.5 and s.body_l == TL.MICRO.body_l

def test_fusion_parameters_for_the_tool_are_unique():
    names = [n for n, _, _ in TL.fusion_parameters()] + [n for n, _, _ in P.fusion_parameters()]
    assert len(names) == len(set(names))

# --------------------------------------------------------------------------------------------------------------
# Reference models (CadQuery)
# --------------------------------------------------------------------------------------------------------------

cq = pytest.importorskip("cadquery")

from robo_arm_mjcf import cad_parts as C  # noqa: E402
from robo_arm_mjcf import cad_tool as CT  # noqa: E402

@pytest.fixture(scope = "module")
def tool_parts():
    return {n: f() for n, f in CT.PARTS.items()}

def inside(wp, x, y, z):
    return bool(wp.val().isInside(cq.Vector(x, y, z)))

def test_tool_parts_are_valid_single_solids_and_fit_the_part_box(tool_parts):
    for n, wp in tool_parts.items():
        assert wp.val().isValid() and len(wp.val().Solids()) == 1, n
        fp = C.print_footprint(wp, CT.PRINT_UP_AXIS[n])
        assert fp["footprint_mm"] <= P.PART_BOX and fp["height_mm"] <= P.PART_BOX, n

def test_forearm_holds_the_wrist_servo():
    f = C.forearm_part()
    m = TL.MICRO
    assert not inside(f, P.L2 - 5.0, 0.0, 0.0)               # servo pocket
    assert inside(f, P.L2 - 5.0, 0.0, 10.0)                   # wall beside it
    hx = [x for x, _ in m.hole_positions()]
    assert not inside(f, P.L2 + hx[0], 0.0, 0.0) and not inside(f, P.L2 + hx[1], 0.0, 0.0)

def test_gripper_body_channels_slots_and_open_centre(tool_parts):
    b, st, gb = tool_parts["gripper_body"], TL.tool_stack(), TL.guide_block()
    uc = (st["channel_0"] + st["channel_1"]) / 2
    wc = (gb["channel_w0"] + gb["channel_w1"]) / 2
    assert not inside(b, uc, 0.0, wc) and not inside(b, uc, 0.0, -wc)            # rack channels
    assert inside(b, uc, 0.0, gb["w_half"] - 1.0)                                # outer wall
    assert not inside(b, st["guide_bot"] - 1.0, 10.0, (gb["slot_w0"] + gb["slot_w1"]) / 2)   # floor slot
    assert inside(b, st["guide_bot"] - 1.0, 10.0, gb["slot_w1"] + 1.0)           # floor lip
    assert not inside(b, uc, 15.0, 0.0)                                          # open centre

def test_tool_has_no_internal_overlap_at_the_ends_of_roll_and_opening():
    for roll, gap in ((0.0, None), (45.0, TL.GRIP_CLOSED)):
        ts = CT.tool_set(roll, gap)
        worst = max(C.common_volume(ts[a], ts[b]) if C._bbox_overlap(ts[a], ts[b]) else 0.0
                    for a, b in itertools.combinations(ts, 2))
        assert worst <= 1.0, (roll, gap)

def test_fingers_are_mirror_images_and_meet_at_the_closed_gap():
    ts = CT.tool_set(0.0, TL.GRIP_CLOSED)
    a, b = C.bbox(ts["finger_a"]), C.bbox(ts["finger_b"])
    assert a[2] == pytest.approx(-b[3]) and a[3] == pytest.approx(-b[2])
    pad_a_in = TL.finger_geometry()["blade_y0"]
    assert inside(ts["finger_a"], TL.tool_stack()["tcp"], pad_a_in + 0.5, 0.0)
    assert inside(ts["finger_b"], TL.tool_stack()["tcp"], -pad_a_in - 0.5, 0.0)
    with pytest.raises(ValueError):
        CT.tool_set(0.0, 60.0)

def test_interference_check_catches_a_pinion_too_large():
    st = TL.tool_stack()
    big = CT.cyl_u(0.0, 0.0, TL.pinion_pitch_r() + 1.0, st["pinion_0"], st["pinion_1"])
    fa = CT.finger_part()
    assert C.common_volume(big, fa) > 10.0
    assert C.common_volume(CT.pinion_part(), fa) <= 1.0

def test_roll_servo_mounted_as_on_day_3_would_hit_the_forearm(monkeypatch):
    """Regression: with the roll plate 10 mm closer to J4 the roll servo meets the forearm at the extreme wrist angle."""
    poses = C.check_poses()
    t2, t3 = poses["lift_far"]
    rows = C.interference(0.0, t2, t3, tool = True)
    assert max(v for a, b, v in rows if "roll_servo" in (a, b)) <= 1.0
    monkeypatch.setattr(TL, "ROLL_PLATE_U", TL.ROLL_PLATE_U - 10.0)
    rows = C.interference(0.0, t2, t3, tool = True)
    assert max(v for a, b, v in rows if {a, b} == {"forearm", "roll_servo"}) > 100.0

def test_fingertips_stay_above_the_table_at_a_grasp_pose():
    yaw, t2, t3 = C.task_poses()["pick_far_outer_z15"]
    name, low = C.lowest_point(yaw, t2, t3, tool = True)
    assert name.startswith("finger")
    assert low == pytest.approx(TL.GRASP_HEIGHT - TL.PAD_H / 2, abs = 0.05)
    assert low >= TL.FINGERTIP_CLEARANCE_MIN

def test_wrist_pitch_torque_is_small():
    tau = CT.wrist_torque_nm(45.0)
    assert 0.0 <= tau < 0.01                                  # N.m, against 0.129 N.m usable for the MG90S
    pts = CT.tool_mass_points()
    assert pts["payload"][0] == 50.0 and pts["gripper_servo"][0] == 13.4

def test_gripper_servo_and_pinion_can_be_assembled():
    body = CT.gripper_body_part()
    assert max(C.common_volume(e, body) for e in CT.gripper_servo_insertion_path()) <= 0.01
    assert max(C.common_volume(p, body) for p in CT.pinion_insertion_path()) <= 0.01

def test_without_the_pinion_spacer_the_servo_cannot_slide_in(monkeypatch):
    """Positive control: with the pinion on the horn directly, the guide block top wall stands in the spline's path."""
    monkeypatch.setattr(TL, "PINION_SPACER", 0.0)
    assert any(not ok and n.startswith("assembly: gripper servo") for n, ok, _ in TL.tool_checks())
    body = CT.gripper_body_part()
    assert max(C.common_volume(e, body) for e in CT.gripper_servo_insertion_path()) > 1.0

def test_a_measured_micro_outline_reaches_the_tool_stack(monkeypatch):
    """build_cad --micro-csv replaces TL.MICRO. The stack and the forearm pocket must follow it."""
    from dataclasses import replace
    before = TL.tool_stack()["guide_bot"]
    monkeypatch.setattr(TL, "MICRO", replace(TL.MICRO, horn_stack = 3.0))
    assert TL.tool_stack()["guide_bot"] == pytest.approx(before + 2.0)     # roll horn and gripper horn
    assert TL.wrist_y()["hub_inner"] == pytest.approx(-11.5)