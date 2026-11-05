"""
Audit docs/DESIGN.md: recompute every headline number from the code and check it appears in the document.

    python scripts/audit_design_doc.py            # prints each claim and PASS / MISSING
    python scripts/audit_design_doc.py --list     # prints the computed claims only

Supports requirement R-05 (every number in a document traces to a computation). A claim is the number as it
should be written in the document (for example "0.634"). The audit fails if a computed string is absent from
DESIGN.md, which happens when the code or assumptions change and the document was not updated. It cannot tell
whether the string appears in the right sentence, so it complements reading the document and does not replace it.
Exit code 0 only if every claim is found.
"""

import argparse
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "src"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

from robo_arm_mjcf.gripper import available_normal_force_n, required_normal_force_n, required_opening_mm  # noqa: E402
from robo_arm_mjcf.kinematics import ik_planar, task_points  # noqa: E402
from robo_arm_mjcf.servos import CATALOGUE  # noqa: E402
from robo_arm_mjcf import cad_params, sharing  # noqa: E402
from robo_arm_mjcf.statics import SAFETY_FACTOR, ArmDesign, MassAssumptions, joint_torques  # noqa: E402
from robo_arm_mjcf.study import (HEIGHTS_MM, PHI_TOPDOWN, REACH_MARGIN, SPAN_LIMIT_DEG, YAW_SPAN_MARGIN_DEG,  # noqa: E402
                            breakeven_derate, candidate_designs, evaluate_design, max_tcp_height_mm,
                            run_sweep, wrist_tilt_table, yaw_span_deg)

DESIGN_DOC = REPO_ROOT / "docs" / "DESIGN.md"
SWEEP_N, SWEEP_SEED = 300, 0          # the sample the design sweep uses (scripts/design_study.py defaults)
X150 = {"baseline": ArmDesign(140, 140, 100, 60, "baseline"),
        "dual_shoulder": ArmDesign(140, 140, 100, 60, "dual_shoulder"),
        "remote_elbow": ArmDesign(135, 140, 95, 70, "remote_elbow")}
SCENARIOS = {"nominal": dict(derate = 0.6, volts = 6.0, k = 1.0), "weak": dict(derate = 0.4, volts = 6.0, k = 1.0),
             "weak_heavy_low_supply": dict(derate = 0.4, volts = 4.8, k = 1.3), "good": dict(derate = 0.8, volts = 6.0, k = 1.0)}

def compute_claims():
    """Return a list of (label, text) pairs. The text is how the number is written in DESIGN.md."""
    claims = []
    add = lambda label, text: claims.append((label, text))

    # Yaw range depends only on where the areas are.
    for xc in (150.0, 165.0, 180.0):
        xy = task_points(SWEEP_N, seed = SWEEP_SEED, x_centre = xc)
        y = yaw_span_deg(xy)
        add(f"yaw range x = {xc:g}", f"{y:.1f}")
        add(f"yaw margin x = {xc:g}", f"{SPAN_LIMIT_DEG - YAW_SPAN_MARGIN_DEG - y:.1f}")
    add("yaw limit", f"{SPAN_LIMIT_DEG - YAW_SPAN_MARGIN_DEG:g}")

    # Count of geometrically feasible designs (geometry does not depend on topology).
    for xc in (150.0, 180.0):
        xy = task_points(SWEEP_N, seed = SWEEP_SEED, x_centre = xc)
        res = run_sweep(xy, candidate_designs(topologies = ("baseline",)))
        add(f"feasible designs x = {xc:g}", str(sum(r.geometric_ok for r in res)))

    # Utilisations of the three x = 150 mm designs under four assumption sets.
    xy150 = task_points(SWEEP_N, seed = SWEEP_SEED, x_centre = 150.0)
    nominal = {}
    for topo, d in X150.items():
        for name, s in SCENARIOS.items():
            r = evaluate_design(d, xy150, HEIGHTS_MM, MassAssumptions(struct_scale = s["k"]), s["volts"], s["derate"])
            add(f"util {topo} {name}", f"{r.util_max:.3f}")
            if name == "nominal":
                nominal[topo] = r
        add(f"moving mass {topo}", f"{nominal[topo].moving_mass_g:.0f}")
    add("break-even derate baseline x = 150", f"{breakeven_derate(nominal['baseline']):.2f}")
    add("elbow utilisation nominal", f"{nominal['dual_shoulder'].util_elbow:.2f}")
    add("yaw dynamic utilisation range",
        f"{min(r.yaw_util for r in nominal.values()):.2f} to {max(r.yaw_util for r in nominal.values()):.2f}")

    # Supply voltage effect: listed torque 9 against 11 kg.cm.
    ratio = CATALOGUE["MG996R"].stall_torque_nm(6.0) / CATALOGUE["MG996R"].stall_torque_nm(4.8)
    add("voltage effect", f"{100 * (ratio - 1):.0f}%")

    # Wrist at a tilted tool (design: the x = 150 mm remote-elbow design).
    tilt = {row["tool_angle_deg"]: row["util_wrist"] for row in wrist_tilt_table(X150["remote_elbow"])}
    add("wrist util horizontal", f"{tilt[0]:.3f}")
    add("wrist util -30 deg", f"{tilt[-30]:.3f}")

    # Hand-check pose: baseline 140/140/100/60 at r = 243 mm, height 15 mm.
    d = X150["baseline"]
    th2, th3, th4, ok = ik_planar(np.array([243.0]), np.array([15.0]), PHI_TOPDOWN, d.L1, d.L2, d.L3, d.z0)
    t = joint_torques(d, th2, th3, th4, MassAssumptions())
    add("hand check shoulder", f"{float(t[0][0]):.4f}")
    add("hand check elbow", f"{float(t[1][0]):.4f}")

    # Obstacle lift-over: tool-centre height needed and available at the far edge of the x = 150 mm areas.
    add("lift height needed", f"{100 + 10 + 15:g}")
    r_far = float(np.hypot(xy150[:, 0], xy150[:, 1]).max())
    for topo in ("dual_shoulder", "remote_elbow"):
        add(f"max TCP height far edge {topo}", f"{max_tcp_height_mm(X150[topo], r_far, REACH_MARGIN):.0f}")
        add(f"max TCP height r = 200 {topo}", f"{max_tcp_height_mm(X150[topo], 200.0, REACH_MARGIN):.0f}")

    # Gripper.
    add("jaw opening", f"{required_opening_mm():.1f}")
    add("force available per finger", f"{available_normal_force_n():.2f}")
    add("force required per finger", f"{required_normal_force_n(mu = 0.3):.2f}")
    add("force margin", f"{available_normal_force_n() / required_normal_force_n(mu = 0.3):.1f}")

    # The chosen CAD design, the stack-up and the A-11 (load sharing) table.
    add("CAD z0", f"z0 = {cad_params.Z0:g} mm")
    add("CAD L3", f"L3 = {cad_params.L3:g} mm")
    add("minimum z0 (stack-up)", f"{cad_params.min_shoulder_height():.2f}")
    for eta in (0.6, 0.8, 0.95):
        for derate in (0.6, 0.4):
            r = evaluate_design(cad_params.CHOSEN, xy150, HEIGHTS_MM, MassAssumptions(), 6.0, derate, eta)
            add(f"util chosen CAD design eta = {eta:g} derate = {derate:g}", f"{r.util_shoulder:.3f}")
    rng = sharing.efficiency_range()
    add("sharing model minimum", f"{rng['min']:.1f}")
    add("sharing model central", f"{rng['central']:.3f}")
    add("sharing model maximum", f"{rng['max']:.3f}")
    add("idle fight at the central values",
        f"{sharing.idle_fight_fraction(sharing.OFFSET_NOMINAL_DEG, sharing.SAT_ERROR_NOMINAL_DEG):.3f}")
    add("idle fight at the worst corner",
        f"{sharing.idle_fight_fraction(sharing.OFFSET_RANGE_DEG[1], sharing.SAT_ERROR_RANGE_DEG[0]):.1f}")
    tip = cad_params.turret_tipping()
    add("tipping moment on the J1 bearing", f"{tip['tipping_moment_nm']:.3f} N.m")
    add("thrust-only resisting moment", f"{tip['thrust_only_resisting_nm']:.3f} N.m")
    add("thrust-only moment passed to the servo", f"{tip['thrust_only_to_servo_nm']:.3f} N.m")
    add("radial load per bearing of the pair", f"{tip['pair_radial_load_n']:.0f} N per bearing")
    add("bearing spacing", f"{cad_params.j1_stack()['bearing_spacing']:.0f} mm apart")
    for row in sharing.efficiency_table():
        for key in ("e_sat_5", "e_sat_10", "e_sat_15"):
            add(f"sharing table d = {row['offset_deg']:g} {key}", f"{row[key]:.3g}")

    # Wrist and gripper (tool_params, no CAD kernel needed).
    from robo_arm_mjcf import tool_params as TL
    st = TL.tool_stack()
    g0, g1 = TL.opening_range()
    add("Opening", f"{g0:g} mm closed to {g1:.1f} mm open")
    add("Rack travel", f"each rack travels {TL.rack_travel():.1f} mm")
    add("Grip force", f"{TL.grip_force_n():.2f} N per finger")
    add("Grip margin", f"a margin of {TL.grip_force_n() / TL._required_grip():.1f}")
    add("Fingertips", f"fingertips are {st['table'] - st['pad_1']:.1f} mm above the table")
    add("Body to object", f"gripper body {st['object_top'] - st['guide_bot']:.1f} mm above the object top")
    add("Spline clearance", f"{st['guide_top'] - st['g_spline']:.1f} mm clear of the spline")
    add("Pinion hub", f"{TL.PINION_SPACER:g} mm hub")
    add("z0 margin", f"{cad_params.shoulder_height_budget()['margin']:.2f} mm of margin")
    base = evaluate_design(cad_params.CHOSEN, xy150, HEIGHTS_MM, MassAssumptions(), 6.0, 0.6)
    plus = evaluate_design(cad_params.CHOSEN, xy150, HEIGHTS_MM,
                           MassAssumptions(gripper_structure_g = MassAssumptions().gripper_structure_g + 1.0), 6.0, 0.6)
    add("Utilisation per gram at the tool", f"about {plus.util_shoulder - base.util_shoulder:.4f}")

    # Fixed assumptions quoted in the text.
    add("safety factor", f"{SAFETY_FACTOR:g}")
    add("MG996R usable torque", f"{CATALOGUE['MG996R'].usable_torque_nm(6.0, 0.6):.3f}")
    return claims

def audit(doc_text: str):
    """Return (found, missing) lists of (label, text) pairs."""
    found, missing = [], []
    for label, text in compute_claims():
        (found if text in doc_text else missing).append((label, text))
    return found, missing

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--list", action = "store_true", help = "print the computed claims and exit")
    ap.add_argument("--doc", default = str(DESIGN_DOC))
    a = ap.parse_args(argv)
    if a.list:
        for label, text in compute_claims():
            print(f"{label:48s} {text}")
        return 0
    found, missing = audit(Path(a.doc).read_text(encoding = "utf-8"))
    for label, text in found:
        print(f"[PASS]    {label}: {text}")
    for label, text in missing:
        print(f"[MISSING] {label}: {text}")
    print(f"{len(found)} of {len(found) + len(missing)} claims found in {a.doc}")
    return 0 if not missing else 1

if __name__ == "__main__":
    sys.exit(main())