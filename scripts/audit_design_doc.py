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
    add("break-even derate baseline x=150", f"{breakeven_derate(nominal['baseline']):.2f}")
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