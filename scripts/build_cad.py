"""
Build the reference models of CAD parts 1 and 2, export STEP and STL, run the checks and write a report.

    python scripts/build_cad.py                       # build, export to cad/generated/, write reports/cad_build.md
    python scripts/build_cad.py --quick               # skip the interference sweep (a few seconds instead of about 30 s)
    python scripts/build_cad.py --compare DIR         # compare STEP files exported from Fusion 360 with the reference
    python scripts/build_cad.py --servo-csv cad/servo_measurements.csv   # use measured servo dimensions

Needs the optional CAD dependencies (`pip install -r requirements-cad.txt`).

--compare expects DIR to hold one STEP file per part (base, turret, upper_arm, forearm, wrist_bracket,
gripper_body, finger, pinion), each exported in the frame described in docs/CAD_SPEC.md (base and turret in base_link,
links in their link frames, tool parts in the tool frame). It compares
volume (within 15%) and bounding box (within 2 mm per face), which catches a wrong dimension or a wrong frame
but not every detail. Exit code 0 only if every check passes.
"""

import argparse
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "src"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

try:
    import cadquery as cq  # noqa: E402
except ImportError:
    sys.exit("CadQuery is not installed. Run: pip install -r requirements-cad.txt")

from robo_arm_mjcf import cad_params as P  # noqa: E402
from robo_arm_mjcf import cad_parts as C  # noqa: E402
from robo_arm_mjcf import cad_tool as CT  # noqa: E402
from robo_arm_mjcf import study  # noqa: E402
from robo_arm_mjcf import tool_params as TL  # noqa: E402
from robo_arm_mjcf.servos import CATALOGUE  # noqa: E402
from robo_arm_mjcf.statics import MassAssumptions  # noqa: E402

VOLUME_TOL = 0.15
BBOX_TOL_MM = 2.0
OVERLAP_TOL_MM3 = 1.0

def export_all(parts, out_dir: Path):
    out_dir.mkdir(parents = True, exist_ok = True)
    for name, wp in parts.items():
        cq.exporters.export(wp, str(out_dir / f"{name}.step"))
        cq.exporters.export(wp, str(out_dir / f"{name}.stl"), tolerance = 0.05, angularTolerance = 0.1)

def compare_with_fusion(parts, directory: Path):
    rows, ok_all = [], True
    for name, ref in parts.items():
        f = directory / f"{name}.step"
        if not f.exists():
            rows.append((name, False, f"{f.name} not found"))
            ok_all = False
            continue
        got = cq.importers.importStep(str(f))
        vr, vg = C.volume_mm3(ref), C.volume_mm3(got)
        br, bg = C.bbox(ref), C.bbox(got)
        dv = (vg - vr) / vr
        db = max(abs(a - b) for a, b in zip(br, bg))
        ok = abs(dv) <= VOLUME_TOL and db <= BBOX_TOL_MM
        ok_all &= ok
        rows.append((name, ok, f"volume {vg:.0f} against {vr:.0f} mm3 ({100 * dv:+.1f}%), largest bounding-box difference {db:.1f} mm"))
    return ok_all, rows

def tool_rows(parts: dict) -> list:
    """Mass and joint-utilisation rows for the tool (F-03 with the CAD tool masses)."""
    m = {n: C.printed_mass_g(parts[n]) for n in CT.PARTS}
    structure = m["wrist_bracket"] + m["gripper_body"] + m["pinion"]
    fingers = 2 * m["finger"]
    xy = study.task_points()
    ua, fa = parts["upper_arm"], parts["forearm"]
    eq = (C.printed_mass_g(ua) * ua.val().Center().x + C.printed_mass_g(fa) * fa.val().Center().x) / 70.0 / 2.0 / P.L1
    sets = {"Assumptions": MassAssumptions(),
            "Links, CAD tool": MassAssumptions(gripper_structure_g = structure, fingers_g = fingers),
            "CAD links and tool": MassAssumptions(structure_g_per_mm = eq, gripper_structure_g = structure, fingers_g = fingers)}
    cases = {"nominal (derate 0.6, 6 V)": (0.6, 6.0, 1.0), "weak (derate 0.4, 6 V)": (0.4, 6.0, 1.0),
             "weak, 4.8 V, structure +30%": (0.4, 4.8, 1.3)}
    rows = []
    for sname, ma in sets.items():
        for cname, (der, v, k) in cases.items():
            mk = MassAssumptions(**{**ma.__dict__, "struct_scale": k})
            r = study.evaluate_design(P.CHOSEN, xy, study.HEIGHTS_MM, mk, v, der)
            rows.append((sname, cname, r.util_shoulder, r.util_elbow))
    return rows, structure, fingers, eq

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default = str(REPO_ROOT / "cad" / "generated"))
    ap.add_argument("--report", default = str(REPO_ROOT / "reports" / "cad_build.md"))
    ap.add_argument("--quick", action = "store_true", help = "skip the interference sweeps")
    ap.add_argument("--compare", default = None, help = "directory of STEP files exported from Fusion 360")
    ap.add_argument("--servo-csv", default = None, help = "measured MG996R dimensions (cad/servo_measurements.csv)")
    ap.add_argument("--micro-csv", default = None, help = "measured micro servo dimensions (cad/micro_servo_measurements.csv)")
    a = ap.parse_args(argv)

    if a.servo_csv:
        measured = P.ServoMech.from_measurements(Path(a.servo_csv))
        P.SERVO = measured
        C.SERVO = measured
        print(f"using measured servo dimensions from {a.servo_csv}")
    if a.micro_csv:
        measured = P.ServoMech.from_measurements(Path(a.micro_csv), base = TL.MICRO)
        TL.MICRO = measured
        CT.MICRO = measured
        print(f"using measured micro servo dimensions from {a.micro_csv}")

    all_parts = {**C.PARTS, **CT.PARTS}
    up_axis = {**C.PRINT_UP_AXIS, **CT.PRINT_UP_AXIS}
    parts = {n: f() for n, f in all_parts.items()}
    if a.compare:
        ok, rows = compare_with_fusion(parts, Path(a.compare))
        for n, o, d in rows:
            print(f"[{'PASS' if o else 'FAIL'}] {n}: {d}")
        return 0 if ok else 1

    all_ok = True
    L = []
    add = L.append
    add("# CAD build report, parts 1 and 2 (generated)")
    add("")
    add("Generated by `scripts/build_cad.py`. Do not edit by hand, regenerate instead. The MG996R outline is provisional "
        f"({', '.join(P.ServoMech.PROVISIONAL)}) until `cad/servo_measurements.csv` is filled in and so is the micro "
        "servo outline (`cad/micro_servo_measurements.csv`) except its body size, height and flange length.")
    add("")
    add("## Dimensional checks, part 1 (base, turret, links)")
    add("")
    add("| check | result | detail |")
    add("|---|---|---|")
    for name, ok, detail in P.stack_checks():
        all_ok &= ok
        add(f"| {name} | {'pass' if ok else 'FAIL'} | {detail} |")
    st = P.j1_stack()
    add("")
    add("J1 stack levels in base_link (mm): " + ", ".join(f"{k} {v:.2f}" for k, v in st.items()) + ".")
    add("")
    add("## Dimensional checks, part 2 (wrist, roll, gripper)")
    add("")
    add("| check | result | detail |")
    add("|---|---|---|")
    for name, ok, detail in TL.tool_checks():
        all_ok &= ok
        add(f"| {name} | {'pass' if ok else 'FAIL'} | {detail} |")
    add("")
    add("Tool stack along the tool axis, from the J4 axis (mm): " +
        ", ".join(f"{k} {v:.2f}" for k, v in TL.tool_stack().items()) + ".")

    add("")
    add("## Parts")
    add("")
    add(f"Printed mass is an estimate from a shell model: a {P.PRINT_WALL_MM:g} mm skin over the whole surface and "
        f"{100 * P.PRINT_INFILL:g}% infill inside, in PLA (1.24 g/cm3). Both print settings are assumptions. The solid "
        "column is the upper bound. The finger is printed twice.")
    add("")
    add("| part | valid solid | volume mm3 | mass if solid g | printed mass estimate g | axis-aligned extents mm | print up-axis | smallest square footprint mm (rotation deg) | height mm | fits P-01 |")
    add("|---|---|---|---|---|---|---|---|---|---|")
    masses = {}
    for n, wp in parts.items():
        v = wp.val()
        valid = bool(v.isValid()) and len(v.Solids()) == 1
        fp = C.print_footprint(wp, up_axis[n])
        fits = fp["footprint_mm"] <= P.PART_BOX and fp["height_mm"] <= P.PART_BOX
        all_ok &= valid and fits
        masses[n] = (C.mass_g(wp, 1.0), C.printed_mass_g(wp))
        add(f"| {n} | {'yes' if valid else 'NO'} | {C.volume_mm3(wp):.0f} | {C.mass_g(wp, 1.0):.1f} | {C.printed_mass_g(wp):.1f} | "
            f"{fp['axis_aligned_a_mm']:.1f} x {fp['axis_aligned_b_mm']:.1f} | {up_axis[n]} | "
            f"{fp['footprint_mm']:.1f} ({fp['angle_deg']:.1f}) | {fp['height_mm']:.1f} | {'yes' if fits else 'NO'} |")

    ma = MassAssumptions()
    assumed = {n: ma.structure_g_per_mm * length + ma.joint_hardware_g + ma.wire_g_per_mm * length
               for n, length in (("upper_arm", P.L1), ("forearm", P.L2))}
    add("")
    add("Cross-check of the mass assumptions (`MassAssumptions`: structure 0.30 g/mm, wire 0.02 g/mm, 4 g joint "
        "hardware per joint) with these models: "
        f"upper arm assumed {assumed['upper_arm']:.1f} g against {masses['upper_arm'][1]:.1f} g printed "
        f"({masses['upper_arm'][0]:.1f} g if fully solid), forearm assumed {assumed['forearm']:.1f} g against "
        f"{masses['forearm'][1]:.1f} g printed ({masses['forearm'][0]:.1f} g if fully solid). The link assumption is "
        "on the heavy side (a conservative error for the torque check).")

    rows, structure, fingers, eq = tool_rows(parts)
    add("")
    add("## Tool mass and joint utilisation (F-03)")
    add("")
    add(f"{ma.gripper_structure_g:g} g of gripper structure and {ma.fingers_g:g} g of fingers were assumed. The CAD "
        f"gives {structure:.1f} g of tool structure (wrist bracket {masses['wrist_bracket'][1]:.1f}, gripper body "
        f"{masses['gripper_body'][1]:.1f}, pinion {masses['pinion'][1]:.1f}) and {fingers:.1f} g of fingers (two). "
        f"The CAD links are equivalent to {eq:.3f} g/mm at mid-length (Day 2: 0.30). Shoulder and elbow utilisation "
        "(safety factor 1.5 included; at most 1.0 passes):")
    add("")
    add("| masses | case | shoulder | elbow |")
    add("|---|---|---|---|")
    for sname, cname, us, ue in rows:
        add(f"| {sname} | {cname} | {us:.3f} | {ue:.3f} |")
    tau = CATALOGUE["MG90S"].usable_torque_nm(6.0, 0.6)
    worst_wrist = max(CT.wrist_torque_nm(r) for r in (-45.0, 0.0, 45.0))
    add("")
    add(f"Wrist pitch (J4, MG90S) at the top-down pose with the payload, roll -45 to +45 degrees: static torque at most "
        f"{1000 * worst_wrist:.1f} N.mm against {1000 * tau:.0f} N.mm usable: utilisation {1.5 * worst_wrist / tau:.3f}.")

    # assembly paths of the gripper: servo slid into its bay along -w, pinion passed through the guide block along -u
    add("")
    add("## Assembly paths (gripper)")
    add("")
    body = parts["gripper_body"]
    paths = {"gripper servo slid into the bay along -w (30 mm to seated)": CT.gripper_servo_insertion_path(),
             "pinion passed up through the guide block along -u (20 mm to seated)": CT.pinion_insertion_path()}
    add("| path | positions checked | largest overlap with the gripper body mm3 | result |")
    add("|---|---|---|---|")
    for pname, steps in paths.items():
        worst = max(C.common_volume(s, body) for s in steps)
        ok = worst <= OVERLAP_TOL_MM3
        all_ok &= ok
        add(f"| {pname} | {len(steps)} | {worst:.2f} | {'pass' if ok else 'FAIL'} |")

    if not a.quick:
        tool = dict(tool = True, roll_deg = 0.0, gap = None)
        add("")
        add("## Interference over the working range")
        add("")
        add(f"Overlap volume of every pair of bodies: base, the two bearings, yaw servo, turret, shoulder and elbow servos, "
            f"links, wrist servo, wrist bracket, roll servo, gripper body, gripper servo, pinion and both fingers. Contact "
            f"without penetration gives 0. Tolerance {OVERLAP_TOL_MM3:g} mm3. The tool points down (phi = -90 degrees), "
            "roll 0, gripper open, in the first two tables. The third sweeps the wrist roll and the gripper opening at "
            "the two poses with the most extreme wrist angle.")
        add("")
        add("| pose | yaw deg | th2 deg | th3 deg | largest overlap mm3 | pair | lowest moving point mm |")
        add("|---|---|---|---|---|---|---|")
        for name, (t2, t3) in C.check_poses().items():
            for yaw in ((0.0,) if name not in ("near_high", "far_low") else (-55.0, 0.0, 55.0)):
                rows_i = C.interference(yaw, t2, t3, **tool)
                worst = max(rows_i, key = lambda r: r[2])
                ok = worst[2] <= OVERLAP_TOL_MM3
                all_ok &= ok
                low = C.lowest_point(yaw, t2, t3, **tool)
                add(f"| {name} | {yaw:g} | {t2:.1f} | {t3:.1f} | {worst[2]:.2f} {'' if ok else '(FAIL)'} | {worst[0]} / {worst[1]} | {low[1]:.1f} ({low[0]}) |")
        add("")
        add("| task pose | yaw deg | th2 deg | th3 deg | largest overlap mm3 | pair | lowest moving point mm |")
        add("|---|---|---|---|---|---|---|")
        worst_all, tips = 0.0, []
        for name, (yaw, t2, t3) in C.task_poses().items():
            rows_i = C.interference(yaw, t2, t3, **tool)
            worst = max(rows_i, key = lambda r: r[2])
            ok = worst[2] <= OVERLAP_TOL_MM3
            all_ok &= ok
            worst_all = max(worst_all, worst[2])
            low = C.lowest_point(yaw, t2, t3, **tool)
            if name.endswith("z15"):
                tips.append(low[1])
            add(f"| {name} | {yaw:.1f} | {t2:.1f} | {t3:.1f} | {worst[2]:.2f} {'' if ok else '(FAIL)'} | {worst[0]} / {worst[1]} | {low[1]:.1f} ({low[0]}) |")
        tip_ok = min(tips) >= TL.FINGERTIP_CLEARANCE_MIN - 1e-6
        all_ok &= tip_ok
        add("")
        add(f"Lowest point at the ten grasp poses (TCP 15 mm above the table): {min(tips):.2f} to {max(tips):.2f} mm, the "
            f"fingertips (F-07 asks for at least {TL.FINGERTIP_CLEARANCE_MIN:g}): {'pass' if tip_ok else 'FAIL'}.")
        print(f"task-area sweep: largest overlap {worst_all:.2f} mm3 over {len(C.task_poses())} poses")
        # wrist range: the two poses with the most extreme wrist angle, roll and opening swept
        allp = [(n, 0.0, t2, t3) for n, (t2, t3) in C.check_poses().items()] + \
               [(n, y, t2, t3) for n, (y, t2, t3) in C.task_poses().items()]
        ext = sorted(allp, key = lambda p: -90.0 - (p[2] + p[3]))
        add("")
        add("| pose | wrist angle th4 deg | roll deg | gripper | largest overlap mm3 | pair | closest approach of tool to forearm and wrist servo mm |")
        add("|---|---|---|---|---|---|---|")
        closest = 1e9
        for name, yaw, t2, t3 in (ext[0], ext[-1]):
            for roll in (-45.0, 0.0, 45.0):
                for gap, gname in ((None, "open"), (TL.GRIP_CLOSED, "closed")):
                    kw = dict(tool=True, roll_deg = roll, gap = gap)
                    rows_i = C.interference(yaw, t2, t3, **kw)
                    worst = max(rows_i, key = lambda r: r[2])
                    ok = worst[2] <= OVERLAP_TOL_MM3
                    all_ok &= ok
                    mv = C.yaw_set(yaw, t2, t3, **kw)
                    d = min(mv[x].val().distance(mv[y].val()) for x in ("roll_servo", "gripper_body", "gripper_servo",
                                                                      "finger_a", "finger_b")
                            for y in ("forearm", "wrist_servo"))
                    closest = min(closest, d)
                    add(f"| {name} | {-90.0 - (t2 + t3):.1f} | {roll:g} | {gname} | {worst[2]:.2f} {'' if ok else '(FAIL)'} | "
                        f"{worst[0]} / {worst[1]} | {d:.2f} |")
        add("")
        add(f"Closest approach of the moving tool to the forearm and the wrist servo over this sweep: {closest:.2f} mm.")

    out_dir = Path(a.out)
    export_all(parts, out_dir)
    Path(a.report).parent.mkdir(parents = True, exist_ok = True)
    Path(a.report).write_text("\n".join(L) + "\n", encoding = "utf-8")
    print(f"wrote {a.report} and STEP/STL files in {out_dir}")
    print("ALL CHECKS PASS" if all_ok else "SOME CHECKS FAILED")
    return 0 if all_ok else 1

if __name__ == "__main__":
    sys.exit(main())