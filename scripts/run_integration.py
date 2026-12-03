"""
Integrated pick-and-place over development seeds: configurations, failure categories, secondary metrics, gripper test.

    python scripts/run_integration.py                  # 150 development seeds per cell, writes docs/INTEGRATION.md
    python scripts/run_integration.py --seeds 20       # quicker
    python scripts/run_integration.py --jobs 1         # one process

Cells (`docs/PROTOCOL.md` section 4, configurations C0, A1, A2 on S1 and S2 and A3 on S2): every episode starts in the stow pose, takes
the camera image, estimates the poses, plans, executes through the servo model with contacts and is judged by the criteria of
section 5. Failed episodes get one category by the earliest-event rule of section 7 (`src/robo_arm_mjcf/failure.py`). The statistics are
those of section 6 (`src/robo_arm_mjcf/stats.py`). Only development seeds (0 to 999) are used, the held-out seeds are never touched.

The gripper test (requirements F-04 and F-07) has two parts: static clearances of the open gripper around the cube for injected pose errors
(no servo model) and episodes with a pose error injected into the true pose (A2-style, so that the error is the only one).
"""

from __future__ import annotations

import argparse
import csv
import math
import multiprocessing as mp
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

import numpy as np  # noqa: E402

import robo_arm_mjcf  # noqa: E402,F401  (sets the headless GL environment before mujoco is imported)
import mujoco  # noqa: E402

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import failure as FL  # noqa: E402
from robo_arm_mjcf import ik as IK  # noqa: E402
from robo_arm_mjcf import perception as PC  # noqa: E402
from robo_arm_mjcf import results as RS  # noqa: E402
from robo_arm_mjcf import scenario as SCN  # noqa: E402
from robo_arm_mjcf import scene as SC  # noqa: E402
from robo_arm_mjcf import stats as ST  # noqa: E402
from robo_arm_mjcf import system as SY  # noqa: E402
from robo_arm_mjcf import trajectory as T  # noqa: E402

XML = REPO_ROOT / "sim" / "robo_arm.xml"
PARAMS = REPO_ROOT / "cad" / "arm_parameters.csv"
CELLS = (("C0", "S1"), ("C0", "S2"), ("A1", "S1"), ("A1", "S2"), ("A2", "S1"), ("A2", "S2"), ("A3", "S2"))
COMPARISONS = (("A1", "S1"), ("A1", "S2"), ("A2", "S1"), ("A2", "S2"), ("A3", "S2"))
STATIC_JAW = tuple(range(-14, 15, 2))
STATIC_YAW = (0.0, 10.0, 20.0)
STATIC_SEEDS = 10
EPISODE_JAW = (-10.0, -7.0, -4.0, 0.0, 4.0, 7.0, 10.0)
EPISODE_YAW = (-20.0, -10.0, 0.0, 10.0, 20.0)
EPISODE_PERP = (-8.0, -4.0, 0.0, 4.0, 8.0)
EPISODE_SEEDS = 6

_RIG = {}

def rig():
    if not _RIG:
        par = AP.read(PARAMS)
        model = mujoco.MjModel.from_xml_path(str(XML))
        _RIG.update(par = par, kin = IK.ArmKinematics(par), lim = T.limits_from_model(model, par),
                    q0 = np.append(model.key_qpos[2][:5], 0.0), fo = par["finger_travel"] * 1e-3, model = model)
    return _RIG

# ------------------------------------------------------------------------------------------------------------------- workers

def config_episode(job):
    name, family, seed = job
    r = rig()
    t0 = time.perf_counter()
    res = SY.run_config(name, seed, family, r["par"], r["kin"], r["lim"], r["q0"], r["fo"])
    return RS.episode_row(res, name, RS.config_hash(name, r["par"]), time.perf_counter() - t0)

def injected_episode(job):
    seed, jaw, perp, yaw = job
    r = rig()
    res = SY.run_system_episode(seed, "S1", r["par"], r["kin"], r["lim"], r["q0"], r["fo"], perception = "truth",
                                pose_error = (jaw, perp, yaw))
    o = res.outcome
    return dict(seed = seed, jaw = jaw, perp = perp, yaw = yaw, success = int(res.success), category = res.category,
                grasped = int(bool(o and o.grasped)), carry_mm = o.carry_offset_mm if o else float("nan"),
                pad_table_mm = o.pad_table_clearance_mm if o else float("nan"), place_err_mm = o.place_error_mm if o else float("nan"))

def static_clearance(job):
    """
    Open gripper at the grasp pose of an estimate that is off by (jaw, perp, yaw): distances (mm) from the pads to the cube, from
    the rest of the arm to the cube and from the pads to the table. Negative means overlap.
    """

    seed, jaw, perp, yaw = job
    r = rig()
    sc = SCN.make_scenario(seed, "S1")
    est = PC.Perception(True, "", tuple(sc.pick_xy), float(sc.yaw) % (math.pi / 2), ())
    est = SY.inject_pose_error(sc, est, r["kin"], jaw, perp, yaw)
    q = r["kin"].solve(np.array([est.cube_xy[0], est.cube_xy[1], T.GRASP_Z]), est.cube_yaw).q
    m = SC.build_scene(sc, True)
    d = mujoco.MjData(m)
    d.qpos[:] = m.qpos0
    for name, v in zip(("J1_yaw", "J2_shoulder", "J3_elbow", "J4_wrist_pitch", "J5_wrist_roll"), q):
        d.qpos[m.jnt_qposadr[m.joint(name).id]] = v
    for name in ("finger_a_slide", "finger_b_slide"):
        d.qpos[m.jnt_qposadr[m.joint(name).id]] = r["fo"]
    mujoco.mj_forward(m, d)
    ids = {m.geom(i).name: i for i in range(m.ngeom)}
    pads = [ids["finger_a_pad"], ids["finger_b_pad"]]
    arm = [i for i in range(m.ngeom) if m.geom_contype[i] == SC.ARM and i not in pads]
    fromto = np.zeros(6)
    dist = lambda a, b: mujoco.mj_geomDistance(m, d, a, b, 0.05, fromto) * 1e3
    return dict(seed = seed, jaw = jaw, perp = perp, yaw = yaw, pad_cube = min(dist(p, ids["cube"]) for p in pads),
                body_cube = min(dist(a, ids["cube"]) for a in arm), pad_table = min(dist(p, ids["table"]) for p in pads))

def opening_gap():
    """Gap between the two pads (mm) with the fingers closed and fully open, from the model."""
    r = rig()
    m = r["model"]
    d = mujoco.MjData(m)
    out = {}
    fromto = np.zeros(6)
    ids = {m.geom(i).name: i for i in range(m.ngeom)}
    for label, v in (("closed", 0.0), ("open", r["fo"])):
        d.qpos[:] = m.qpos0
        for name in ("finger_a_slide", "finger_b_slide"):
            d.qpos[m.jnt_qposadr[m.joint(name).id]] = v
        mujoco.mj_forward(m, d)
        out[label] = mujoco.mj_geomDistance(m, d, ids["finger_a_pad"], ids["finger_b_pad"], 0.2, fromto) * 1e3
    return out

# ------------------------------------------------------------------------------------------------------------------ analysis

def pmap(pool, fn, jobs):
    return pool.map(fn, jobs, chunksize = 1) if pool else [fn(j) for j in jobs]

def fmt(v, digits = 1):
    return "n/a" if v is None or not np.isfinite(v) else f"{v:.{digits}f}"

def med_iqr_p95(values, digits = 1):
    s = ST.summary(values)
    if s["n"] == 0:
        return "n/a"
    return f"{fmt(s['median'], digits)} ({fmt(s['q1'], digits)} to {fmt(s['q3'], digits)}) / {fmt(s['p95'], digits)}"

def cell_rows(rows, name, family):
    return sorted((r for r in rows if r["config"] == name and r["family"] == family), key = lambda r: r["seed"])

def success_table(rows):
    lines = ["| Cell | Episodes | Successes | Success rate (95 % Wilson) |", "|---|---|---|---|"]
    for name, family in CELLS:
        rs = cell_rows(rows, name, family)
        k = sum(r["success"] for r in rs)
        p, lo, hi = ST.wilson(k, len(rs))
        lines.append(f"| {name} {family} | {len(rs)} | {k} | {100 * p:.1f} % ({100 * lo:.1f} to {100 * hi:.1f}) |")
    return "\n".join(lines)

def category_table(rows):
    head = "| Cell | Failed | " + " | ".join(FL.CATEGORIES) + " |"
    lines = [head, "|---|---|" + "---|" * len(FL.CATEGORIES)]
    for name, family in CELLS:
        rs = cell_rows(rows, name, family)
        failed = [r["category"] for r in rs if not r["success"]]
        c = FL.count(failed)
        lines.append(f"| {name} {family} | {len(failed)} | " + " | ".join(str(c[k]) for k in FL.CATEGORIES) + " |")
    return "\n".join(lines)

def paired_table(rows):
    lines = ["| Comparison | Seeds | C0 | X | X minus C0 | 95 % bootstrap interval |", "|---|---|---|---|---|---|"]
    for name, family in COMPARISONS:
        x, c0 = cell_rows(rows, name, family), cell_rows(rows, "C0", family)
        assert [r["seed"] for r in x] == [r["seed"] for r in c0]
        xv, cv = [bool(r["success"]) for r in x], [bool(r["success"]) for r in c0]
        d, lo, hi = ST.paired_difference(xv, cv)
        lines.append(f"| {name} vs C0, {family} | {len(x)} | {100 * np.mean(cv):.1f} % | {100 * np.mean(xv):.1f} % | "
                     f"{100 * d:+.1f} points | {100 * lo:+.1f} to {100 * hi:+.1f} |")
    return "\n".join(lines)

def secondary_table(rows):
    cols = ["Cell", "Cycle time, successes (s)", "Placement error, successes (mm)", "Planning time, all (ms)",
            "Torque saturation, all (% of frames)", "Perception error, detected (mm)", "Detection rate"]
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for name, family in CELLS:
        rs = cell_rows(rows, name, family)
        ok = [r for r in rs if r["success"]]
        det = [r for r in rs if r["detected"]]
        perception = "n/a (true poses)" if name == "A2" else med_iqr_p95([r["perception_err_mm"] for r in det], 2)
        lines.append(f"| {name} {family} | {med_iqr_p95([r['cycle_s'] for r in ok])} | "
                     f"{med_iqr_p95([r['place_err_mm'] for r in ok])} | "
                     f"{med_iqr_p95([1e3 * r['planning_s'] for r in rs], 0)} | "
                     f"{med_iqr_p95([100 * r['saturation'] for r in rs], 2)} | {perception} | "
                     f"{'n/a' if name == 'A2' else f'{100 * len(det) / len(rs):.1f} %'} |")
    return "\n".join(lines)

def static_tables(static):
    by = {}
    for r in static:
        by.setdefault((r["yaw"], r["jaw"]), []).append(r)
    lines = ["| Jaw-axis error (mm) | " + " | ".join(f"yaw error {y:g} deg" for y in STATIC_YAW) + " |",
             "|---|" + "---|" * len(STATIC_YAW)]
    for j in STATIC_JAW:
        cells = [fmt(min(r["pad_cube"] for r in by[(y, float(j))]), 1) for y in STATIC_YAW]
        lines.append(f"| {j:+d} | " + " | ".join(cells) + " |")
    tol = {}
    for y in STATIC_YAW:
        ok = [j for j in STATIC_JAW if min(r["pad_cube"] for r in by[(y, float(j))]) > 0]
        tol[y] = (min(ok), max(ok)) if ok else None
    return "\n".join(lines), tol

def injected_tables(inj):
    lines = ["| Jaw-axis error (mm) | " + " | ".join(f"yaw {y:+g} deg" for y in EPISODE_YAW) + " | all |", "|---|" + "---|" * (len(EPISODE_YAW) + 1)]
    grid = [r for r in inj if r["perp"] == 0.0]
    for j in EPISODE_JAW:
        cells = []
        for y in EPISODE_YAW:
            rs = [r for r in grid if r["jaw"] == j and r["yaw"] == y]
            cells.append(f"{sum(r['success'] for r in rs)}/{len(rs)}")
        rs = [r for r in grid if r["jaw"] == j]
        lines.append(f"| {j:+g} | " + " | ".join(cells) + f" | {sum(r['success'] for r in rs)}/{len(rs)} |")
    perp = ["| Perpendicular error (mm) | yaw 0 deg | yaw +20 deg |", "|---|---|---|"]
    for p in EPISODE_PERP:
        cells = []
        for y in (0.0, 20.0):
            rs = [r for r in inj if r["jaw"] == 0.0 and r["perp"] == p and r["yaw"] == y]
            cells.append(f"{sum(r['success'] for r in rs)}/{len(rs)}")
        perp.append(f"| {p:+g} | " + " | ".join(cells) + " |")
    return "\n".join(lines), "\n".join(perp)

def write_csv(path: Path, rows):
    path.parent.mkdir(exist_ok = True)
    with open(path, "w", newline = "") as f:
        w = csv.DictWriter(f, fieldnames = list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def report(path: Path, n, rows, gap, static, inj, minutes):
    jaw_tab, tol = static_tables(static)
    inj_tab, perp_tab = injected_tables(inj)
    nominal = [r for r in inj if r["jaw"] == 0.0 and r["perp"] == 0.0 and r["yaw"] == 0.0]
    clearances = [r["pad_table_mm"] for r in rows if np.isfinite(r["pad_table_mm"])]
    carry = [r["carry_mm"] for r in rows if r["success"] and np.isfinite(r["carry_mm"])]
    body = [r["body_cube"] for r in static if r["jaw"] == 0.0 and r["perp"] == 0.0 and r["yaw"] == 0.0]
    stat_pad_table = [r["pad_table"] for r in static if r["jaw"] == 0.0 and r["perp"] == 0.0 and r["yaw"] == 0.0]
    wall = [r["episode_wall_s"] for r in rows]
    tol_txt = "; ".join(f"{y:g} deg: " + (f"{t[0]:+d} to {t[1]:+d} mm" if t else "none") for y, t in tol.items())
    all_failed = [r for r in rows if not r["success"]]
    txt = f"""# Integrated pick-and-place (generated)

*Generated by `scripts/run_integration.py`, do not edit by hand. Development seeds 0 to {n - 1} in every cell, the held-out seeds are not used.
The run took {minutes:.1f} minutes of wall-clock time.*

**Setting.** Every episode starts in the stow pose, takes the overhead camera image, estimates the cube pose and the obstacle positions,
plans with RRT-Connect, executes the plan through the servo model with contacts (free 20 g cube held by friction, free obstacles) and is judged
1.0 s after the gripper has opened at the target, by the six criteria and the 30 s limit of `docs/PROTOCOL.md` section 5. Configurations:
**C0**, the full system. **A1**, C0 with servo latency, backlash, deadband and quantisation set to zero (torque and speed limits kept, the 20 ms
command frame stays). **A2**, the true poses instead of the image. **A3** (S2 only), C0 with a straight joint-space transfer and no collision
checking. Failed episodes get one category by the earliest-event rule of section 7. All cells run on the same seeds, so the comparisons are paired.

## Success and failure categories

*Table 1. Success rate with the 95 % Wilson interval.*

{success_table(rows)}

*Table 2. Failure categories (counts of failed episodes, one category per episode). `unclassified` must be zero.*

{category_table(rows)}

*Table 3. Paired difference in success rate against C0 on the same seeds, with the 95 % percentile bootstrap interval over seeds
(10,000 resamples, generator seed {ST.BOOTSTRAP_SEED}). These are the five comparisons prespecified in section 6, no significance threshold is claimed.*

{paired_table(rows)}

**Unclassified failures:** {sum(1 for r in all_failed if r['category'] == 'unclassified')} of {len(all_failed)} failed episodes.

## Secondary metrics

*Table 4. Median (first to third quartile) / 95th percentile, as in section 6. Cycle time is the simulated time until the gripper has finished opening
at the target. Planning time is wall-clock time of the planner on this machine and is not comparable across machines. It covers the episodes
in which the planner ran (a failed search counts with its time, an episode that stopped at perception has no value). Torque saturation is the
share of 20 ms control frames in which at least one of the five arm joints is at its torque limit. Perception error is the cube position
error of the estimate in the episodes where the cube was found. The detection rate is the share of episodes in which it was found. The
secondary metrics are not tested for differences.*

{secondary_table(rows)}

## Gripper test (F-04 and F-07)

**Opening.** The gap between the two pads is {fmt(gap['closed'])} mm closed and **{fmt(gap['open'])} mm open** (F-04: at least 50 mm).

**Static clearance.** The gripper is put at the grasp pose of an estimate that is off by an injected error, fully open and without the servo model
and the closest distance from a pad to the cube is read from the model (negative: the pad would overlap the cube, so the cube would be pushed).
Worst case over {STATIC_SEEDS} S1 seeds (cube yaw differs between seeds).

*Table 5. Smallest pad-to-cube distance (mm) with the gripper open, by jaw-axis error and yaw error of the estimate.*

{jaw_tab}

Jaw-axis errors with the pads clear of the cube at every seed ({tol_txt}). At the grasp pose with no error the rest of the arm is
{fmt(min(body))} mm from the cube (F-07: at least 5 mm for the gripper body) and the pads {fmt(min(stat_pad_table))} mm above the table (F-07: at least 3 mm).

**Holding under contact.** Episodes with the true pose plus an injected error ({EPISODE_SEEDS} S1 seeds per cell, perception by the true pose so that the injected
error is the only one. The cell is a success only if the whole pick and place passes the criteria of section 5).

*Table 6. Successes per cell by jaw-axis error and yaw error (perpendicular error 0).*

{inj_tab}

*Table 7. Successes per cell by perpendicular error (across the jaw axis, jaw-axis error 0).*

{perp_tab}

**Under contact, no injected error:** {sum(r['success'] for r in nominal)} of {len(nominal)} succeeded. In the successful episodes of Tables 1 to 4 the
cube centre stayed within {fmt(max(carry), 1)} mm of the tool point while it was carried (median {fmt(float(np.median(carry)), 1)} mm).
The smallest pad-to-table distance at the grasp height, measured in the dynamic episodes before the fingers close, has median {fmt(float(np.median(clearances)), 2)} mm and
minimum {fmt(min(clearances), 2)} mm, {sum(c < 3.0 for c in clearances)} of {len(clearances)} episodes ({100 * np.mean([c < 3.0 for c in clearances]):.1f} %) are below 3 mm (the static pose, with no servo error, gives {fmt(min(stat_pad_table), 2)} mm, F-07 asks for 3 mm).

## Cost

Wall-clock time per episode over Tables 1 to 4 (this machine, software rendering, one process per core): median {np.median(wall):.2f} s, 95th percentile {np.percentile(wall, 95):.2f} s,
largest {max(wall):.2f} s. The held-out benchmark has 7,500 episodes, at the median that is {7500 * np.median(wall) / 3600:.1f} h in one process.

## Limits of these numbers

* Development seeds only. The obstacle clearance and the image thresholds were chosen on these seeds, so Table 1 is not an independent estimate, the held-out evaluation is.
* Everything is simulation. The failure categories describe what the simulator did, not what hardware would do. Friction, contact stiffness, the servo parameters (A-11 to A-15) and the camera (A-09, A-10) are assumptions of `docs/PROTOCOL.md` section 8.
* The classifier needs a threshold for a lost cube (the centre farther than {FL.DROP_DISTANCE_MM:g} mm from the tool point during the carry). The protocol does not give one and it is recorded in the amendment log.
* The gripper test injects errors along the true jaw axis and across it. The errors of the real system have other directions and correlations. The static table uses the open gripper only. The cube is not moved by the pads before the table is read.
"""
    path.write_text(txt)

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type = int, default = 150)
    ap.add_argument("--jobs", type = int, default = 2)
    ap.add_argument("--out", default = str(REPO_ROOT / "docs" / "INTEGRATION.md"))
    ap.add_argument("--csv-dir", default = str(REPO_ROOT / "results"))
    a = ap.parse_args(argv)
    if a.seeds > 1000:
        raise SystemExit("development seeds are 0 to 999 only")
    t0 = time.perf_counter()
    pool = mp.get_context("spawn").Pool(a.jobs) if a.jobs > 1 else None
    try:
        jobs = [(name, family, seed) for name, family in CELLS for seed in range(a.seeds)]
        rows = pmap(pool, config_episode, jobs)
        print(f"configurations done ({len(rows)} episodes, {time.perf_counter() - t0:.0f} s)", flush = True)
        stat_jobs = [(s, float(j), 0.0, y) for s in range(STATIC_SEEDS) for j in STATIC_JAW for y in STATIC_YAW]
        static = pmap(pool, static_clearance, stat_jobs)
        inj_jobs = [(s, j, 0.0, y) for s in range(EPISODE_SEEDS) for j in EPISODE_JAW for y in EPISODE_YAW]
        inj_jobs += [(s, 0.0, p, y) for s in range(EPISODE_SEEDS) for p in EPISODE_PERP for y in (0.0, 20.0) if p != 0.0]
        inj = pmap(pool, injected_episode, inj_jobs)
    finally:
        if pool:
            pool.close()
            pool.join()
    gap = opening_gap()
    minutes = (time.perf_counter() - t0) / 60.0
    out_dir = Path(a.csv_dir)
    RS.write_rows(out_dir / "integration_dev.csv", rows)
    write_csv(out_dir / "gripper_static_dev.csv", static)
    write_csv(out_dir / "gripper_injected_dev.csv", inj)
    report(Path(a.out), a.seeds, rows, gap, static, inj, minutes)
    print(f"wrote {a.out}")
    return 0

if __name__ == "__main__":
    sys.exit(main())