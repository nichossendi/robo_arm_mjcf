import math

import pytest

cq = pytest.importorskip("cadquery")

from robo_arm_mjcf import cad_params as P  # noqa: E402
from robo_arm_mjcf import cad_parts as C  # noqa: E402

@pytest.fixture(scope = "module")
def parts():
    return {n: f() for n, f in C.PARTS.items()}

def inside(wp, x, y, z):
    return bool(wp.val().isInside(cq.Vector(x, y, z)))

def test_every_part_is_one_valid_solid(parts):
    for n, wp in parts.items():
        assert wp.val().isValid() and len(wp.val().Solids()) == 1, n

def test_bounding_boxes_follow_the_parameters(parts):
    b = C.bbox(parts["base"])
    assert b[:4] == pytest.approx((-50, 50, -50, 50)) and b[4] == pytest.approx(0.0)
    assert b[5] == pytest.approx(P.j1_stack()["housing_top"])
    t = C.bbox(parts["turret"])
    assert t[4] == pytest.approx(P.j1_stack()["skirt_bottom"])   # the spigot runs down through both bearings
    assert t[5] == pytest.approx(P.Z0 + 22.0)
    u = C.bbox(parts["upper_arm"])
    assert u[0] == pytest.approx(-P.HUB_D / 2) and u[1] == pytest.approx(P.L1 + 22.0)
    assert u[5] == pytest.approx(P.upper_block_half_height())        # elbow block with the 6 mm pocket wall
    f = C.bbox(parts["forearm"])
    assert f[2] == pytest.approx(P.elbow_y()["hub_outer"]) and f[3] == pytest.approx(P.HUB_T / 2)

def test_volumes_are_close_to_the_recorded_values(parts):
    # regression guard, the values are those of the first complete build on 26/10/2026
    expected = {"base": 112017, "turret": 50696, "upper_arm": 31024, "forearm": 30193}
    for n, v in expected.items():
        assert C.volume_mm3(parts[n]) == pytest.approx(v, rel = 0.01), n

def test_base_meets_M01_and_M04(parts):
    base = parts["base"]
    for sx in (-1, 1):
        for sy in (-1, 1):
            assert not inside(base, sx * 40, sy * 40, 3)          # four holes on the 80 mm pattern
            assert inside(base, sx * 45, sy * 45, 3)              # plate material just outside the hole
    assert not inside(base, -44.5, 0, 3)                          # cable slot
    assert inside(base, -44.5, 30, 3)
    for hx, _ in P.SERVO.hole_positions():
        assert not inside(base, hx, 0, 3)                         # plate opening reaches the flange screws
    assert inside(base, 0, 20, 3)

def test_base_housing_holds_two_bearings_with_a_ridge(parts):
    base, st, b = parts["base"], P.j1_stack(), P.BEARING
    r_ridge = (b.outer_abutment_d / 2 + b.D / 2) / 2
    assert not inside(base, 0, r_ridge, (st["brg1_bottom"] + st["brg1_top"]) / 2)    # lower outer ring bore
    assert inside(base, 0, r_ridge, (st["brg1_top"] + st["brg2_bottom"]) / 2)       # ridge between the rings
    assert not inside(base, 0, r_ridge, (st["brg2_bottom"] + st["brg2_top"]) / 2)   # upper outer ring bore
    assert inside(base, 0, b.D / 2 + P.HOUSING_WALL / 2, (st["brg1_bottom"] + st["brg2_top"]) / 2)
    assert not inside(base, 0, 16.5, st["deck_top"] - 0.25)       # relief under the lower inner ring

def test_base_deck_has_the_servo_opening_and_flange_holes(parts):
    base, st = parts["base"], P.j1_stack()
    zmid = (st["deck_bottom"] + st["deck_top"]) / 2
    assert not inside(base, -10, 0, zmid)         # servo opening
    assert inside(base, -10, 20, zmid)            # deck material beside it
    hx, hy = P.SERVO.hole_positions()[0]
    assert not inside(base, hx, hy, st["deck_bottom"] + 0.5)      # blind pilot hole from below
    assert inside(base, hx, hy, st["deck_top"] - 0.5)             # closed on top
    assert inside(base, 0, 25, zmid)

def test_turret_cheek_opening_and_material(parts):
    t = parts["turret"]
    y = (P.shoulder_y()["cheek_inner"] + P.shoulder_y()["cheek_outer"]) / 2
    assert not inside(t, -10, y, P.Z0)
    assert not inside(t, -10, -y, P.Z0)
    assert inside(t, -40, y, P.Z0)
    zmid = (P.j1_stack()["turret_bottom"] + P.j1_stack()["turret_top"]) / 2
    assert inside(t, 20, 0, zmid)                 # turret plate material
    assert not inside(t, 0, 0, zmid)              # access hole for the horn centre screw

def test_turret_spigot_floor_and_skirt(parts):
    t, st = parts["turret"], P.j1_stack()
    zs = (st["skirt_bottom"] + st["floor_bottom"]) / 2
    assert not inside(t, 0, 10, zs)               # skirt bore clears the horn
    assert inside(t, 0, 13.5, zs)                 # spigot wall
    zf = (st["floor_bottom"] + st["floor_top"]) / 2
    assert inside(t, 5.0, 0, zf)                  # floor material
    hx = P.SERVO.horn_screw_r * math.cos(math.radians(45))
    assert not inside(t, hx, hx, st["floor_bottom"] + 1.0)        # horn screw pilot from below

def test_upper_arm_junction_fillets_are_present(parts):
    u = parts["upper_arm"]
    for w in P.junction_webs("upper_arm"):
        (ax, az), (bx, bz), _ = w["tri"]
        px, pz = bx + 0.3 * (w["centre"][0] - bx) * 0.25, bz + 0.3 * (w["centre"][1] - bz) * 0.25   # just inside the corner
        assert inside(u, px, 0, pz), w["where"]
    assert not inside(u, 50, 0, P.LINK_BEAM_H / 2 + 1.0)            # the beam itself is unchanged away from the junctions

def test_upper_arm_servo_opening_and_hub(parts):
    u = parts["upper_arm"]
    assert not inside(u, P.L1 - 10, 0, 0)         # elbow servo opening
    assert inside(u, 50, 0, 0)                    # beam
    assert not inside(u, 0, 0, 0)                 # hub centre screw hole
    assert inside(u, 0, 0, 12)                    # hub material

def test_forearm_jog_returns_to_the_arm_plane(parts):
    f = parts["forearm"]
    yc, xa, xb = P.forearm_jog()
    assert inside(f, 18, yc, 0) and inside(f, 100, 0, 0)
    assert not inside(f, 100, yc, 0)

def test_joint_angle_convention_matches_the_planar_kinematics():
    import numpy as np
    from robo_arm_mjcf.kinematics import ik_planar
    from robo_arm_mjcf.study import PHI_TOPDOWN
    d = P.CHOSEN
    for r, z in ((120.8, 15.0), (230.2, 75.0), (205.0, 125.0)):
        th2, th3, _, ok = ik_planar(np.array([r]), np.array([z]), PHI_TOPDOWN, d.L1, d.L2, d.L3, d.z0)
        assert ok[0]
        a, b = math.degrees(th2[0]), math.degrees(th3[0])
        marker = cq.Workplane("XY").box(0.2, 0.2, 0.2).translate((P.L2, 0, 0))
        placed = C.place_link(marker, (P.L1 * math.cos(math.radians(a)), 0, P.Z0 + P.L1 * math.sin(math.radians(a))), a + b)
        c = placed.val().Center()
        assert (c.x, c.z) == pytest.approx((r, z + d.L3), abs = 1e-3)

def test_interference_is_zero_in_the_working_range():
    poses = C.check_poses()
    for name in ("near_high", "far_low"):
        for yaw in (-55.0, 0.0, 55.0):
            rows = C.interference(yaw, *poses[name])
            assert max(v for _, _, v in rows) <= 1.0, (name, yaw)

def test_interference_check_detects_a_real_overlap():
    """Positive control: a shoulder servo moved 3 mm into the turret must be reported."""
    sy = P.shoulder_y()
    turret = C.turret_part()
    good = C.servo_envelope(C.servo_plane((0, sy["servo_lid"], P.Z0), (0, -1, 0)))
    bad = C.servo_envelope(C.servo_plane((0, sy["servo_lid"] - 3.0, P.Z0), (0, -1, 0)))
    assert C.common_volume(turret, good) <= 1.0
    assert C.common_volume(turret, bad) > 100.0

def test_a_bearing_seated_on_a_thin_deck_would_hit_the_yaw_servo():
    """Regression: a bearing seated 4 mm above the flange top meets the servo case, which reaches 30.7 mm behind the shaft."""
    st = P.j1_stack()
    servo = C.servo_envelope(C.servo_plane((0, 0, st["servo_lid"]), (0, 0, 1)))
    first_layout = C.bearing_envelope(z0 = st["deck_bottom"] + 4.0)
    assert C.common_volume(servo, first_layout) > 100.0
    assert C.common_volume(servo, C.bearing_envelope(z0 = st["deck_top"])) <= 1.0

def test_fixed_parts_do_not_interfere_with_each_other():
    rows = C.interference(0.0, *C.check_poses()["far_low"])
    fixed = {"base", "yaw_servo", "bearing_lower", "bearing_upper"}
    pairs = [(a, b, v) for a, b, v in rows if a in fixed and b in fixed]
    assert len(pairs) == 6 and max(v for _, _, v in pairs) <= 1.0

def test_turret_spigot_runs_in_both_bearings_without_overlap():
    st = P.j1_stack()
    t = C.turret_part()
    for z in (st["brg1_bottom"], st["brg2_bottom"]):
        assert C.common_volume(t, C.bearing_envelope(z0 = z)) <= 1.0
    # and a spigot 1 mm larger than the bore would be caught
    fat = C.cyl_z(0, 0, P.BEARING.d / 2 + 1.0, st["brg1_bottom"], st["brg1_top"])
    assert C.common_volume(fat, C.bearing_envelope(z0 = st["brg1_bottom"])) > 100.0

def test_overlap_of_two_known_boxes():
    a = C.box(0, 10, 0, 10, 0, 10)
    b = C.box(5, 15, 0, 10, 0, 10)
    assert C.common_volume(a, b) == pytest.approx(500.0)

def test_part_footprints_fit_the_part_box_only_when_rotated(parts):
    ua = C.print_footprint(parts["upper_arm"], "Y")
    assert ua["axis_aligned_a_mm"] > P.PART_BOX            # 176 mm long
    assert ua["footprint_mm"] <= P.PART_BOX and ua["angle_deg"] == pytest.approx(45.0, abs = 1.0)
    for n in ("base", "turret", "forearm"):
        assert C.print_footprint(parts[n], C.PRINT_UP_AXIS[n])["footprint_mm"] <= P.PART_BOX

def test_mass_estimates_are_below_the_day2_assumption_for_the_links(parts):
    from robo_arm_mjcf.statics import MassAssumptions
    ma = MassAssumptions()
    assumed = ma.structure_g_per_mm * P.L1 + ma.joint_hardware_g + ma.wire_g_per_mm * P.L1
    for n in ("upper_arm", "forearm"):
        assert C.printed_mass_g(parts[n]) < C.mass_g(parts[n], 1.0) < assumed

def test_printed_mass_model_limits():
    solid = C.box(0, 2, 0, 2, 0, 2)                  # thinner than two skins: prints solid
    assert C.printed_mass_g(solid) == pytest.approx(C.mass_g(solid, 1.0))
    big = C.box(0, 100, 0, 100, 0, 100)
    assert C.mass_g(big, P.PRINT_INFILL) < C.printed_mass_g(big) < C.mass_g(big, 1.0)

def test_task_poses_cover_both_areas_at_both_heights():
    poses = C.task_poses()
    assert len(poses) == 20
    yaws = [y for y, _, _ in poses.values()]
    assert min(yaws) < -45 and max(yaws) > 45

def test_build_script_quick_run_and_compare(tmp_path):
    import importlib.util
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location("build_cad", root / "scripts" / "build_cad.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    out = tmp_path / "gen"
    assert mod.main(["--quick", "--out", str(out), "--report", str(tmp_path / "r.md")]) == 0
    assert (out / "upper_arm.step").exists() and (out / "forearm.stl").exists()
    assert "fits P-01" in (tmp_path / "r.md").read_text()
    assert mod.main(["--compare", str(out)]) == 0                   # the reference compared with itself
    (out / "forearm.step").unlink()
    assert mod.main(["--compare", str(out)]) == 1                   # a missing export is reported