"""Every headline number in docs/CAD_SPEC.md must match the parameters or the reference model (requirement R-05)."""

from pathlib import Path

import pytest

from robo_arm_mjcf import cad_params as P

DOC = (Path(__file__).resolve().parents[1] / "docs" / "CAD_SPEC.md").read_text(encoding = "utf-8")

def claims():
    st, sy, ey = P.j1_stack(), P.shoulder_y(), P.elbow_y()
    s = P.SERVO
    skip = ("deck_t", "lid_to_seat", "skirt_to_lid", "bearing_spacing", "floor_bottom", "housing_top", "skirt_bottom")
    out = {f"stack {k}": f"{v:.2f}" for k, v in st.items() if k not in skip}
    out["deck thickness"] = f"{st['deck_t']:.2f}".rstrip("0")
    out["bearing spacing"] = f"{st['bearing_spacing']:.1f}"
    x0, x1, hw = P.plate_opening()
    out["plate opening x0"] = f"{x0:.1f}"
    out["plate opening x1"] = f"{x1:.1f}"
    tip = P.turret_tipping()
    out["tipping moment"] = f"{tip['tipping_moment_nm']:.3f}"
    out["thrust-only resisting"] = f"{tip['thrust_only_resisting_nm']:.3f}"
    out["thrust-only to servo"] = f"{tip['thrust_only_to_servo_nm']:.3f}"
    out["pair radial load"] = f"{tip['pair_radial_load_n']:.0f} N"
    out["bearing"] = P.BEARING.name
    out["cheek inner"] = f"{sy['cheek_inner']:.1f}"
    out["cheek outer"] = f"{sy['cheek_outer']:.1f}"
    out["cheek gap"] = f"{sy['gap']:.1f}"
    out["spline top"] = f"{sy['spline_top']:.1f}"
    out["servo to servo"] = f"{sy['overall_width']:.1f}"
    out["forearm hub inner"] = f"{ey['hub_inner']:.1f}"
    out["forearm hub outer"] = f"{ey['hub_outer']:.1f}"
    out["forearm hub centre"] = f"{ey['hub_centre']:.1f}"
    out["z0 minimum"] = f"{P.min_shoulder_height():.2f}"
    out["z0 margin"] = f"{P.shoulder_height_budget()['margin']:.2f}"
    out["servo underside gap"] = f"{P.shoulder_height_budget()['servo_underside_gap']:.2f}"
    out["case height"] = f"{s.case_h:.1f}"
    out["far end"] = f"{s.far_end:.1f}"
    out["flange top below lid"] = f"{s.flange_top_below_lid:.1f}"
    out["protrusion"] = f"{s.protrusion:.1f}"
    for (hx, hy) in s.hole_positions():
        out[f"hole x {hx:.1f}"] = f"{hx:.1f}"
    out["body centre"] = f"{abs(s.body_centre_x):.2f}"
    out["opening x0"] = f"{-(s.far_end + P.CLEARANCE):.1f}"
    out["opening x1"] = f"{s.shaft_from_end + P.CLEARANCE:.1f}"
    out["opening half width"] = f"{s.body_w / 2 + P.CLEARANCE:.2f}"
    return out

@pytest.mark.parametrize("label,text", sorted(claims().items()))
def test_spec_quotes_the_parameter(label, text):
    assert text in DOC, f"{label}: {text!r} not found in docs/CAD_SPEC.md"

def test_spec_quotes_the_reference_model_volumes():
    pytest.importorskip("cadquery")
    from robo_arm_mjcf import cad_parts as C
    for name, f in C.PARTS.items():
        v = f"{C.volume_mm3(f()):,.0f}"
        assert v in DOC, f"{name} volume {v} not found in docs/CAD_SPEC.md"

def test_spec_states_the_servo_is_provisional():
    assert "provisional" in DOC.lower()
    assert all(name in DOC for name in P.ServoMech.PROVISIONAL)

def test_fusion_guide_lists_every_user_parameter_with_its_value():
    guide = (Path(__file__).resolve().parents[1] / "docs" / "FUSION_GUIDE.md").read_text(encoding = "utf-8")
    missing = [n for n, v, d in P.fusion_parameters() if f"| `{n}` | {v} | {d} |" not in guide]
    assert not missing, missing