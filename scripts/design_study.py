"""
Design study runner.

    python scripts/design_study.py
    python scripts/design_study.py --small --out-dir /tmp/x --report /tmp/x/report.md   (fast smoke run)

Sweeps arm designs (link lengths, shoulder height, tool length, actuation topology) over the pick and
place areas at several x-centres, writes every evaluated design to CSV and generates a markdown report.
Every number in the report comes from the code in src/robo_arm_mjcf, none is typed by hand. The report is a
GENERATED file (reports/design_study.md) and never overwrites the hand-written docs/DESIGN.md.
"""

import argparse
import csv
import math
import sys
import time
from pathlib import Path

# Scripts run as `python scripts/x.py` only see scripts/ on sys.path. The package lives in src/.
REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "src"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from robo_arm_mjcf.gripper import (available_normal_force_n, required_normal_force_n,  # noqa: E402
                              required_opening_mm)
from robo_arm_mjcf.kinematics import task_points, to_polar  # noqa: E402
from robo_arm_mjcf.servos import CATALOGUE  # noqa: E402
from robo_arm_mjcf.statics import SAFETY_FACTOR, TOPOLOGIES  # noqa: E402
from robo_arm_mjcf.study import (HEIGHTS_MM, REACH_MARGIN, SPAN_LIMIT_DEG, best_per_topology,  # noqa: E402
                            breakeven_derate, candidate_designs, margin_cost_table, max_tcp_height_mm,
                            near_optimal_ranges, run_sweep, select, sensitivity, wrist_tilt_table, yaw_ok,
                            yaw_span_deg, YAW_SPAN_MARGIN_DEG)

X_CENTRES = (180.0, 165.0, 150.0)   # 180 is REQUIREMENTS v0.2; the others are the design alternatives
OBSTACLE_HEIGHT_MM = 100.0          # docs/PROTOCOL.md scenario S2
OBSTACLE_CLEARANCE_MM = 10.0        # assumed clearance of the carried cube's underside over an obstacle
CUBE_MM = 30.0

def fmt(x, nd = 3):
    return "n/a" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{nd}f}"

def design_label(r):
    d = r.design
    return f"L1 = {d.L1:.0f} L2 = {d.L2:.0f} L3 = {d.L3:.0f} z0 = {d.z0:.0f}"

def write_csv(path: Path, rows):
    path.parent.mkdir(parents = True, exist_ok = True)
    with open(path, "w", newline = "") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

def md_table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)

ROBUST_KEYS_ORDER = [(0.6, 6.0, 1.0), (0.4, 6.0, 1.0), (0.4, 4.8, 1.3), (0.8, 6.0, 1.0)]
ROBUST_KEYS = set(ROBUST_KEYS_ORDER)
TABLE_NOTE = ("Break-even derate is the usable fraction of listed 6 V stall torque at which the worst joint just meets F-03 "
              "(nominal assumption 0.6; the plausible range is 0.4 to 0.8). Wrist utilisation is 0 with the tool vertical "
              "because the tool's centre of mass is assumed to sit exactly on the wrist axis, any real offset adds torque "
              "(see the wrist tilt tables). Where `slack met` is `no`, the design is the best geometrically feasible one "
              "that does NOT keep the reach-ratio (<= 0.92) and elbow-fold (<= 125 deg) slack.")

def topology_table(res):
    """Markdown table of the best design per topology, and {topology: (Result, slack_met)}."""
    rows, picked = [], {}
    fallback = best_per_topology(res, n = 1)
    for t in TOPOLOGIES:
        tr = [r for r in res if r.design.topology == t]
        geo = [r for r in tr if r.geometric_ok]
        tq = [r for r in geo if r.torque_ok]
        sel = select(res, t)
        if sel:
            b, slack = sel[0], True
        elif fallback.get(t):
            b, slack = fallback[t][0], False
        else:
            rows.append([t, len(tr), len(geo), len(tq), "no geometrically feasible design"] + [""] * 11)
            continue
        picked[t] = (b, slack)
        rows.append([t, len(tr), len(geo), len(tq), design_label(b), "yes" if slack else "no", fmt(b.util_shoulder),
                     fmt(b.util_elbow), fmt(b.util_wrist), fmt(b.util_max), "yes" if b.torque_ok else "NO",
                     fmt(breakeven_derate(b), 2), f"{b.moving_mass_g:.0f}", fmt(b.yaw_util),
                     f"{b.reach_ratio_max:.3f} / {b.fold_max_deg:.1f}"])
    header = ["topology", "designs", "geometric ok", "also F-03 ok", "best design (mm)", "slack met", "util shoulder",
              "util elbow", "util wrist", "util max", "F-03 met", "break-even derate", "moving mass g", "yaw util",
              "reach ratio / fold deg"]
    return md_table(header, rows), picked

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type = int, default = 300, help = "random task points per x-centre (plus a 5x5 grid per area)")
    ap.add_argument("--seed", type = int, default = 0)
    ap.add_argument("--out-dir", default = str(REPO_ROOT / "results" / "design"))
    ap.add_argument("--report", default = str(REPO_ROOT / "reports" / "design_study.md"))
    ap.add_argument("--small", action = "store_true", help = "tiny design grid for a quick smoke test")
    args = ap.parse_args(argv)

    out_dir, report_path = Path(args.out_dir), Path(args.report)
    designs = (candidate_designs(l12 = (120, 140), l3 = (100,), z0 = (80, 100)) if args.small else candidate_designs())
    lines = []
    L = lines.append
    L("# Design study (generated)")
    L("")
    L("Generated by `scripts/design_study.py`. Do not edit by hand, regenerate instead. "
      "All inputs are design-stage assumptions or supplier-listing values (see `docs/DESIGN.md`, `docs/SERVO_SPECS.md`).")
    L("")
    L(f"- Designs evaluated per x-centre: {len(designs)} ({', '.join(TOPOLOGIES)})")
    L(f"- Task points per x-centre: {args.n} random (seed {args.seed}) plus a 5x5 grid over each area")
    L(f"- TCP heights: {', '.join(f'{h:g}' for h in HEIGHTS_MM)} mm; tool pointing straight down")
    L(f"- Supply 6.0 V, usable-torque derating 0.6 (assumption A-01), safety factor {SAFETY_FACTOR} (F-03)")
    L(f"- Utilisation includes the safety factor: F-03 is met when utilisation <= 1.0")
    L(f"- Geometric feasibility: every sampled point reachable at both heights, every joint span <= {SPAN_LIMIT_DEG:g} deg "
      f"(MG996R datasheet travel), elbow fold and height limits, wrist-to-shoulder distance <= {REACH_MARGIN:g} x (L1 + L2)")
    L("")

    best_overall = {}
    robust_rows = []
    summary_rows = []  # best design per topology and sweep, written to a small CSV that is kept in git
    for xc in X_CENTRES:
        t0 = time.time()
        xy = task_points(args.n, seed = args.seed, x_centre = xc)
        r_pts, yaw = to_polar(xy)
        res = run_sweep(xy, designs)
        write_csv(out_dir / f"sweep_x{xc:.0f}.csv", [dict(x_centre = xc, **r.row()) for r in res])
        L(f"## Pick and place areas centred at x = {xc:.0f} mm")
        L("")
        L(f"Radial distance of targets from the J1 axis: {r_pts.min():.1f} to {r_pts.max():.1f} mm; "
          f"yaw range {yaw_span_deg(xy):.1f} deg (limit {SPAN_LIMIT_DEG - YAW_SPAN_MARGIN_DEG:g} deg = datasheet travel "
          f"{SPAN_LIMIT_DEG:g} deg minus {YAW_SPAN_MARGIN_DEG:g} deg margin: {'met' if yaw_ok(xy) else 'NOT MET'}). "
          f"Sweep took {time.time() - t0:.1f} s.")
        L("")
        table, picked = topology_table(res)
        L(table)
        L("")
        L(TABLE_NOTE)
        L("")
        for t, (b, slack) in picked.items():
            summary_rows.append(dict(sweep = f"x{xc:.0f}", x_centre = xc, slack_met = slack,
                                     breakeven_derate = round(breakeven_derate(b), 3), **b.row()))
            for s_ in sensitivity(b.design, xy):
                key = (s_["derate"], s_["volts"], s_["struct_scale"])
                if key in ROBUST_KEYS:
                    robust_rows.append((xc, t, design_label(b), "yes" if slack else "no", key, s_["util_max"]))
        if picked:
            top_t = min(picked, key = lambda t: (not picked[t][1], picked[t][0].util_max))
            best_overall[xc] = (top_t, picked[top_t][0], res, xy)
            L(f"Lowest maximum utilisation at this x-centre: **{top_t}**, {design_label(picked[top_t][0])}, "
              f"utilisation {fmt(picked[top_t][0].util_max)}"
              + ("" if picked[top_t][1] else " (no design keeps the reach and fold slack at this x-centre)") + ".")
            L("")
            for t in TOPOLOGIES:
                mc = margin_cost_table(res, t)
                L(f"Cost of tightening the reach-ratio slack, {t}: " +
                  "; ".join(f"cap {m['max_reach_ratio']:.2f}: {m['n_designs']} designs, best util {fmt(m['best_util_max'])}"
                            for m in mc))
                L("")
            nr = near_optimal_ranges(select(res, top_t), tol = 0.05)
            if nr:
                L(f"Designs within 0.05 of the best ({top_t}): {nr['n_near_optimal']}; "
                  f"L1 {nr['L1'][0]:.0f}-{nr['L1'][1]:.0f}, L2 {nr['L2'][0]:.0f}-{nr['L2'][1]:.0f}, "
                  f"L3 {nr['L3'][0]:.0f}-{nr['L3'][1]:.0f}, z0 {nr['z0'][0]:.0f}-{nr['z0'][1]:.0f} mm.")
                L("")

    # ------- the current requirement (x = 180) with longer links
    t0 = time.time()
    ext = (candidate_designs(l12 = (120, 140, 160), l3 = (100,), z0 = (80, 100)) if args.small
           else candidate_designs(l12 = tuple(range(100, 171, 5))))
    xy180 = task_points(args.n, seed = args.seed, x_centre = 180.0)
    res_ext = run_sweep(xy180, ext)
    write_csv(out_dir / "sweep_x180_long_links.csv", [dict(x_centre = 180.0, **r.row()) for r in res_ext])
    L("## Pick and place areas centred at x = 180 mm, links up to 170 mm")
    L("")
    L(f"The x = 180 mm sweep above only allows links up to 140 mm. This sweep allows 100 to 170 mm ({len(ext)} designs) "
      f"to test whether the current requirement is reachable with longer links, and at what torque cost. "
      f"Sweep took {time.time() - t0:.1f} s.")
    L("")
    table, picked_ext = topology_table(res_ext)
    L(table)
    L("")
    L(TABLE_NOTE)
    L("")
    for t, (b, slack) in picked_ext.items():
        summary_rows.append(dict(sweep = "x180_long_links", x_centre = 180.0, slack_met = slack,
                                 breakeven_derate = round(breakeven_derate(b), 3), **b.row()))
        for s_ in sensitivity(b.design, xy180):
            key = (s_["derate"], s_["volts"], s_["struct_scale"])
            if key in ROBUST_KEYS:
                robust_rows.append((180.0, t + " (long links)", design_label(b), "yes" if slack else "no", key, s_["util_max"]))

    # ------- robustness of every selected design
    L("## Robustness of the selected designs")
    L("")
    L("Maximum utilisation of each selected design under four combinations of derate / supply voltage / structure mass scale. "
      "F-03 is met when utilisation <= 1.0.")
    L("")
    by = {}
    for xc, t, lab, slack, key, u in robust_rows:
        by.setdefault((xc, t, lab, slack), {})[key] = u
    L(md_table(["x-centre mm", "topology", "design (mm)", "slack met", "nominal (0.6, 6 V, x1.0)", "weak servos (0.4, 6 V, x1.0)",
                "weak servos, low supply, heavy (0.4, 4.8 V, x1.3)", "good servos (0.8, 6 V, x1.0)"],
               [[f"{xc:.0f}", t, lab, slack] + [fmt(u_.get(k), 3) for k in ROBUST_KEYS_ORDER]
                for (xc, t, lab, slack), u_ in by.items()]))
    L("")

    # ------- detail for the best design at each x-centre
    L("## Detail of the lowest-utilisation design at each x-centre")
    L("")
    for xc, (t, b, res, xy) in best_overall.items():
        d = b.design
        L(f"### x = {xc:.0f} mm: {t}, {design_label(b)}")
        L("")
        L(f"Worst shoulder pose: r = {b.worst_shoulder_r_mm:.0f} mm, TCP z = {b.worst_shoulder_z_mm:.0f} mm. "
          f"Joint spans (deg): shoulder {b.span2_deg:.1f}, elbow {b.span3_deg:.1f}, wrist {b.span4_deg:.1f}. "
          f"Lowest elbow height {b.elbow_zmin_mm:.0f} mm.")
        L("")
        sens = sensitivity(d, xy)
        L(md_table(["derate", "volts", "mass scale", "util shoulder", "util elbow", "util wrist", "util max", "F-03 met"],
                   [[s["derate"], s["volts"], s["struct_scale"], s["util_shoulder"], s["util_elbow"], s["util_wrist"],
                     s["util_max"], "yes" if s["torque_ok"] else "NO"] for s in sens]))
        L("")
        L("Wrist-pitch utilisation versus tool angle (0 = horizontal, -90 = straight down), payload held:")
        L("")
        L(md_table(["tool angle deg", "wrist torque N.m", "wrist util"],
                   [[w["tool_angle_deg"], w["tau_wrist_Nm"], w["util_wrist"]] for w in wrist_tilt_table(d)]))
        L("")
        r_far = float(to_polar(xy)[0].max())
        need = OBSTACLE_HEIGHT_MM + OBSTACLE_CLEARANCE_MM + CUBE_MM / 2.0
        hmax = max_tcp_height_mm(d, r_far, margin = REACH_MARGIN)
        L(f"Carry-over-obstacle check (scenario S2, {OBSTACLE_HEIGHT_MM:.0f} mm obstacles): lifting the cube "
          f"clear needs a TCP height of about {need:.0f} mm; the highest TCP at r = {r_far:.0f} mm within the reach "
          f"margin is {fmt(hmax, 0)} mm, so " + ("the arm can lift over an obstacle at the farthest radius."
                                                if hmax >= need else "the planner must route around obstacles there, not over them."))
        L("")

    # ------- gripper
    L("## Gripper checks (design assumptions)")
    L("")
    opening = required_opening_mm()
    f_need_03 = required_normal_force_n()
    f_need_06 = required_normal_force_n(mu = 0.6)
    f_have = available_normal_force_n()
    L(f"- Required jaw opening for a 30 mm cube with 20 deg yaw error and 4 mm lateral error each side: {opening:.1f} mm "
      f"(requirement F-04: at least 40 mm).")
    L(f"- Required normal force per finger (20 g cube, 2 m/s^2, safety 2): {f_need_03:.2f} N at friction 0.3, "
      f"{f_need_06:.2f} N at friction 0.6.")
    L(f"- Available normal force per finger from one MG90S through a 12 mm pinion, efficiency 0.6, derate 0.6, 6 V: "
      f"{f_have:.2f} N. Margin at friction 0.3: {f_have / f_need_03:.1f}x.")
    L("")
    L("## Servo catalogue used")
    L("")
    L(md_table(["servo", "mass g", "stall kg.cm 4.8 V", "stall kg.cm 6 V", "s/60 deg 4.8 V", "s/60 deg 6 V",
                "listed span deg", "datasheet span deg", "datasheet stall A (6 V)", "datasheet running A (6 V)", "dimensions mm"],
               [[k, v.mass_g, v.stall_kgcm_4v8, v.stall_kgcm_6v, v.sec_per_60deg_4v8,
                 v.sec_per_60deg_6v if v.sec_per_60deg_6v else "not listed", v.span_deg,
                 v.datasheet_span_deg if v.datasheet_span_deg else "not checked",
                 v.stall_current_a_6v if v.stall_current_a_6v else "not checked",
                 v.running_current_a_6v if v.running_current_a_6v else "not checked",
                 "x".join(f"{x:g}" for x in v.dims_mm) if v.dims_mm else "not listed"] for k, v in CATALOGUE.items()]))
    L("")
    report_path.parent.mkdir(parents = True, exist_ok = True)
    report_path.write_text("\n".join(lines) + "\n")
    write_csv(out_dir / "summary_best_per_topology.csv", summary_rows)
    print(f"wrote {report_path}")
    print(f"wrote CSV sweeps and summary_best_per_topology.csv to {out_dir}")
    return 0

if __name__ == "__main__":
    sys.exit(main())