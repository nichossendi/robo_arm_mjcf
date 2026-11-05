"""
Topology study of the plate parts of CAD part 1: is topology optimisation worth it?

    python scripts/topology_study.py            # full study, about 10 minutes
    python scripts/topology_study.py --quick    # fewer optimisation runs and iterations (for tests)

For the upper arm, the forearm and one turret cheek it compares, on one print-aware finite-element model:

* the current design.
* simple changes that keep the part a plain extrusion: fillets at the beam junctions, a different beam height
  and (upper arm) a thicker wall around the elbow servo pocket.
* density-based topology optimisation (SIMP) at several material budgets, thresholded to a printable 0/1 design.

Every design is scored on stiffness (compliance, deflection at the joint), fatigue stress (notch stress averaged
over the critical distance, at the dynamic load), printed mass, first natural frequency and manufacturing and
pipeline measures (edge length printed as perimeters, enclosed holes, thinnest member). It writes
`reports/topology_study.md`, `results/topology/summary.csv` and two figures in `docs/figures/`.

Needs the optional CAD dependencies (`pip install -r requirements-cad.txt`, which includes scipy).
"""

import argparse
import csv
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "src"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

from robo_arm_mjcf import cad_params as P  # noqa: E402
from robo_arm_mjcf import topo_problems as TP  # noqa: E402
from robo_arm_mjcf import topopt as T  # noqa: E402
from robo_arm_mjcf.servos import CATALOGUE  # noqa: E402
from robo_arm_mjcf.statics import mass_points  # noqa: E402

# Fatigue allowable: endurance limit at 2e6 cycles = 10% of the ultimate tensile strength for printed PLA
# (Ezeh and Susmel 2018, maximum stress of the cycle governs). The printed UTS is taken as 30 MPa, 60% of the bulk
# value of about 50 MPa (makeitfrom.com, PLA 50, PETG 53), for layers and infill: an assumption.
PRINTED_UTS_MPA = 30.0
FATIGUE_ALLOWABLE_MPA = 0.10 * PRINTED_UTS_MPA
H_OPT, H_EVAL = 0.5, 0.25
FILLET_R = 4.0
REINFORCED_WALL = 6.0

def upsample(mask: np.ndarray, k: int = 2) -> np.ndarray:
    return np.kron(mask, np.ones((k, k), dtype = bool)).astype(bool)

def joint_mode_hz() -> float:
    """
    Rigid-link elbow mode on the elbow servo's position-loop stiffness, for comparison with the link modes.

    Servo stiffness = usable torque / saturation error (6 V, derate 0.6, saturation error 7.5 degrees, both
    assumptions). inertia of everything beyond the elbow about the elbow axis, arm horizontal.
    """
    k = CATALOGUE["MG996R"].usable_torque_nm(6.0, 0.6) / math.radians(7.5)
    d = P.CHOSEN
    J = 0.0
    for m in mass_points(d):
        if m.link == 2:
            J += m.mass_kg * (m.s_mm / 1000.0) ** 2
        elif m.link == 3:
            J += m.mass_kg * ((d.L2 / 1000.0) ** 2 + (m.s_mm / 1000.0) ** 2)
    return math.sqrt(k / J) / (2 * math.pi)

def mass_moment(p: T.Problem, mask: np.ndarray, part: str) -> float:
    """
    First moment of the printed mass about the shoulder axis (g.mm, horizontal lever) at the worst shoulder pose.

    The worst pose for the shoulder is far_low (`docs/DESIGN.md`). The cheek sits on the turret and adds nothing.
    """
    if part == "cheek":
        return 0.0
    th2, th3 = TP.extreme_poses()["far_low"]
    g = p.grid
    m = T.printed_fraction(mask, g.h, p.t, 1.2, 0.25) * g.h * g.h * p.t * T.DENSITY
    if part == "finger":                 # the tool hangs vertically under the wrist; two fingers
        psi = th2 + th3
        x_w = P.L1 * math.cos(th2) + P.L2 * math.cos(psi)
        return float(2.0 * m.sum() * x_w)
    if part == "upper_arm":
        x = g.xc * math.cos(th2) - g.zc * math.sin(th2)
    else:
        psi = th2 + th3
        x = P.L1 * math.cos(th2) + g.xc * math.cos(psi) - g.zc * math.sin(psi)
    return float((m * x).sum())

def util_change(moment_g_mm: float, base_moment_g_mm: float) -> float:
    """Change in shoulder utilisation (F-03, safety factor 1.5, dual shoulder, A-11 0.8, derate 0.6, 6 V)."""
    cap = 2 * CATALOGUE["MG996R"].usable_torque_nm(6.0, 0.6) * 0.8
    return 1.5 * (moment_g_mm - base_moment_g_mm) * 1e-6 * 9.80665 / cap

def row(part: str, family: str, ev: T.Evaluation, base: T.Evaluation, note: str = "") -> dict:
    return {"part": part, "family": family, "design": ev.name,
            "printed_mass_g": round(ev.printed_mass_g, 2), "mass_change_pct": round(100 * (ev.printed_mass_g / base.printed_mass_g - 1), 1),
            "compliance_nmm": round(ev.compliance, 4), "stiffness_change_pct": round(100 * (base.compliance / ev.compliance - 1), 1),
            "max_joint_deflection_mm": round(ev.max_disp_mm, 4),
            "notch_stress_mpa": round(ev.notch_stress_mpa, 2), "notch_stress_1mm_mpa": round(ev.notch_stress_1mm_mpa, 2),
            "peak_stress_grid_mpa": round(ev.peak_stress_mpa, 2), "p99_stress_mpa": round(ev.p99_stress_mpa, 2),
            "fatigue_margin": round(FATIGUE_ALLOWABLE_MPA / ev.notch_stress_mpa, 2),
            "first_freq_hz": round(ev.first_freq_hz, 1) if ev.first_freq_hz else "",
            "perimeter_mm": round(ev.perimeter_mm, 1), "perimeter_change_pct": round(100 * (ev.perimeter_mm / base.perimeter_mm - 1), 1),
            "holes": ev.n_holes, "min_member_mm": round(ev.min_member_mm, 2),
            "shoulder_util_change": round(util_change(ev.mass_moment, base.mass_moment), 4), "note": note}

def evaluate(p: T.Problem, mask: np.ndarray, label: str, part: str) -> T.Evaluation:
    ev = T.analyse(p, mask, label)
    ev.mass_moment = mass_moment(p, mask, part)
    return ev

def study_part(name: str, quick: bool, figs: dict) -> list:
    build = TP.PROBLEMS[name]
    d3 = TP.DAY3[name]
    pc, cur_c = build(h = H_OPT, **d3)
    pf, cur_f = build(h = H_EVAL, **d3)
    rows, masks = [], {}
    base = evaluate(pf, cur_f, "Improved design" if name == "finger" else "Default design", name)
    rows.append(row(name, "current", base, base))
    masks[base.name] = (pf, cur_f)
    # simple changes that keep a plain extruded profile
    if name in TP.BEAM_SPAN:
        pj, mj = build(h = H_EVAL, **{**d3, "junction_fillet": FILLET_R})
        ev = evaluate(pj, mj, f"junction fillets R{FILLET_R:g}", name)
        rows.append(row(name, "simple", ev, base))
        masks[ev.name] = (pj, mj)
        x0, x1 = TP.BEAM_SPAN[name]
        for hgt in (12.0, 20.0, 24.0):
            m = TP.beam_variant(pf, hgt, x0, x1)
            ev = evaluate(pf, m, f"beam {hgt:g} high", name)
            rows.append(row(name, "simple", ev, base))
            masks[ev.name] = (pf, m)
    if name == "finger":
        for thk in (6.0, 10.0):
            m = TP.finger_variant(pf, thk)
            ev = evaluate(pf, m, f"blade {thk:g} thick", name)
            rows.append(row(name, "simple", ev, base))
            masks[ev.name] = (pf, m)
    if name == "upper_arm":
        for wall, jf in ((REINFORCED_WALL, 0.0), (REINFORCED_WALL, FILLET_R)):
            pr, mr = TP.upper_arm(h = H_EVAL, block_wall = wall, pocket_relief = 0.0, junction_fillet = jf)
            label = f"pocket wall {wall:g}" + (f" + fillets R{jf:g}" if jf else "")
            ev = evaluate(pr, mr, label, name)
            rows.append(row(name, "simple", ev, base, "local reinforcement where the stress is highest"))
            masks[ev.name] = (pr, mr)
    # topology optimisation at several material budgets (solid volume fraction of the design region)
    vf_cur = float((cur_c & pc.design).sum() / pc.design.sum())
    if vf_cur > 0.9:              # the cheek: the design region is already full, try removing a quarter to three quarters
        scales = (0.5,) if quick else (0.25, 0.5, 0.75)
    else:
        scales = (0.5, 1.0) if quick else (0.5, 0.75, 1.0, 1.25)
    for sc in scales:
        vf = min(0.9, vf_cur * sc)
        x, info = T.simp(pc, vf, iters = 30 if quick else 120)
        m = upsample(T.threshold(pc, x)) | pf.solid
        m &= ~pf.void
        ev = evaluate(pf, m, f"SIMP volume {vf:.2f}", name)
        rows.append(row(name, "topology optimised", ev, base, f"{info['iterations']} iterations, {sc:g} x the current material in the design region"))
        masks[ev.name] = (pf, m)
    # the design now in cad_params (what the CAD and the reference model build)
    pa, ma = build(h = H_EVAL)
    ev = evaluate(pa, ma, "adopted (cad_params)", name)
    rows.append(row(name, "adopted", ev, base))
    figs[name] = masks
    return rows

def plot(figs: dict, rows: list, out: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out.mkdir(parents = True, exist_ok = True)
    # designs
    parts = list(figs)
    nmax = max(len(m) for m in figs.values())
    fig, axes = plt.subplots(nmax, len(parts), figsize = (5.2 * len(parts), 1.15 * nmax + 0.6), squeeze = False)
    for c, part in enumerate(parts):
        masks = figs[part]
        exts = [(p.grid.x0, p.grid.x0 + p.grid.nx * p.grid.h, p.grid.z0, p.grid.z0 + p.grid.nz * p.grid.h) for p, _ in masks.values()]
        lim = (min(e[0] for e in exts), max(e[1] for e in exts), min(e[2] for e in exts), max(e[3] for e in exts))
        for r in range(nmax):
            ax = axes[r][c]
            ax.axis("off")
            if r >= len(masks):
                continue
            name, (p, m) = list(masks.items())[r]
            g = p.grid
            ext = (g.x0, g.x0 + g.nx * g.h, g.z0, g.z0 + g.nz * g.h)
            img = np.where(m, 1.0, 0.0) + np.where(p.solid & m, 0.6, 0.0)
            ax.imshow(img.T, origin = "lower", extent = ext, cmap = "Greys", vmin = 0, vmax = 1.8, interpolation = "nearest")
            ax.set_title(f"{part}: {name}", fontsize = 7)
            ax.set_xlim(lim[0], lim[1])
            ax.set_ylim(lim[2], lim[3])
            ax.set_aspect("equal")
    fig.suptitle("Designs compared (black: non-design regions kept solid, grey: material each design places in the design region)", fontsize = 8)
    fig.tight_layout()
    fig.savefig(out / "topology_designs.png", dpi = 160)
    plt.close(fig)
    # mass against stiffness
    fig, axes = plt.subplots(1, 3, figsize = (15, 4))
    marks = {"current": ("o", "#222222"), "simple": ("s", "#2c7fb8"), "topology optimised": ("^", "#d95f02"),
             "adopted": ("*", "#1b9e77")}
    for ax, part in zip(axes, ("upper_arm", "forearm", "finger")):
        for fam, (mk, col) in marks.items():
            pts = [(r["printed_mass_g"], r["compliance_nmm"], r["design"]) for r in rows if r["part"] == part and r["family"] == fam]
            if pts:
                ax.scatter([p[0] for p in pts], [p[1] for p in pts], marker = mk, color = col, label = fam, zorder = 3,
                           s = 70 if fam == "adopted" else 30)
        # one label per distinct point, designs that coincide share it
        labelled = []
        for r in rows:
            if r["part"] != part:
                continue
            x, y = r["printed_mass_g"], r["compliance_nmm"]
            n = r["design"].replace("pocket wall", "wall").replace("junction ", "").replace(" (cad_params)", "")
            for item in labelled:
                if abs(item[0] - x) < 0.35 and abs(item[1] - y) / max(y, 1e-9) < 0.03:
                    item[2].append(n)
                    break
            else:
                labelled.append([x, y, [n]])
        for x, y, names in labelled:
            ax.annotate(" = ".join(names), (x, y), fontsize = 6, xytext = (4, 4), textcoords = "offset points")
        ax.set_xlabel("printed mass estimate (g)")
        ax.set_ylabel("compliance, 5 poses (N.mm)\nlower = stiffer", fontsize = 8)
        ax.set_title(part.replace("_", " "), fontsize = 9)
        ax.grid(alpha = 0.3)
        ax.legend(fontsize = 7)
    fig.tight_layout()
    fig.savefig(out / "topology_mass_stiffness.png", dpi = 160)
    plt.close(fig)

def write_report(rows: list, path: Path, joint_hz: float, quick: bool) -> None:
    L = []
    add = L.append
    add("# Topology study of the plate parts (generated)")
    add("")
    add("Generated by `scripts/topology_study.py`" + (" in quick mode (fewer runs)" if quick else "") +
        ". Do not edit by hand. The decision and its reasoning are in `docs/TOPOLOGY_STUDY.md`.")
    add("")
    add(f"Model: 2D plane stress, Q4 elements, evaluation grid {H_EVAL:g} mm, optimisation grid {H_OPT:g} mm, "
        f"PETG modulus {T.E_SOLID:g} MPa, print-aware material (solid within 1.2 mm of every edge, two 1.2 mm skins "
        "and 25% infill inside). Loads from the mass model at the five extreme poses, static for stiffness and "
        f"x {2.0:g} for stress. Fatigue allowable {FATIGUE_ALLOWABLE_MPA:g} MPa = 10% of an assumed printed UTS of "
        f"{PRINTED_UTS_MPA:g} MPa, the notch stress is averaged over a {T.TCD_RADIUS_MM:g} mm radius (Theory of Critical "
        "Distances, length assumed). The grid peak is singular at sharp corners and is listed only for comparison.")
    add("")
    add(f"For reference: the elbow joint mode on the servo's position-loop stiffness (rigid links) is about "
        f"{joint_hz:.1f} Hz.")
    add("")
    cols = ["part", "family", "design", "printed_mass_g", "mass_change_pct", "compliance_nmm", "stiffness_change_pct",
            "max_joint_deflection_mm", "notch_stress_mpa", "notch_stress_1mm_mpa", "fatigue_margin", "first_freq_hz",
            "perimeter_mm", "perimeter_change_pct", "holes", "min_member_mm", "shoulder_util_change"]
    add("| " + " | ".join(c.replace("_", " ") for c in cols) + " |")
    add("|" + "---|" * len(cols))
    for r in rows:
        add("| " + " | ".join(str(r[c]) for c in cols) + " |")
    add("")
    add("Columns: mass and stiffness changes are relative to the current design of the same part (positive stiffness "
        "change = stiffer), fatigue margin = allowable / notch stress, perimeter = in-plane edge length, printed as "
        "perimeters on every layer (a proxy for print time, seams and STL size), holes = enclosed openings, each a "
        "separate sketch profile in CAD and a separate perimeter loop in print, min member = thinnest solid member; "
        "shoulder util change = change in the shoulder utilisation of F-03 (0.634 for the default design) from the change "
        "in the part's printed mass moment at the worst shoulder pose.")
    path.parent.mkdir(parents = True, exist_ok = True)
    path.write_text("\n".join(L) + "\n", encoding = "utf-8")

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quick", action = "store_true")
    ap.add_argument("--report", default = str(REPO_ROOT / "reports" / "topology_study.md"))
    ap.add_argument("--csv", default = str(REPO_ROOT / "results" / "topology" / "summary.csv"))
    ap.add_argument("--figures", default = str(REPO_ROOT / "docs" / "figures"))
    a = ap.parse_args(argv)
    figs, rows = {}, []
    for name in ("upper_arm", "forearm", "cheek", "finger"):
        rows += study_part(name, a.quick, figs)
        print(f"{name}: done")
    Path(a.csv).parent.mkdir(parents = True, exist_ok = True)
    with open(a.csv, "w", newline = "", encoding = "utf-8") as f:
        w = csv.DictWriter(f, fieldnames = list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    write_report(rows, Path(a.report), joint_mode_hz(), a.quick)
    plot(figs, rows, Path(a.figures))
    print(f"wrote {a.report}, {a.csv} and figures in {a.figures}")
    return 0

if __name__ == "__main__":
    sys.exit(main())