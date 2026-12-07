"""
The benchmark of `docs/PROTOCOL.md`: 15 configuration-family cells on the same seeds.

    python scripts/run_benchmark.py --set dev --seeds 20            # dry run on development seeds (any look is allowed)
    python scripts/run_benchmark.py --set heldout --freeze          # write results/heldout/FREEZE.json (code, parameters, cell hashes)
    python scripts/run_benchmark.py --set heldout --confirm         # the single run on the held-out seeds 10000 to 10499
    python scripts/run_benchmark.py --set heldout --report-only     # rebuild docs/BENCHMARK.md from the rows already run

The held-out run is guarded by the conduct rules of PROTOCOL section 9:

* it needs `results/heldout/FREEZE.json`, written by `--freeze` and refuses to run when the code, the parameter table, the meshes, the
  protocol text or the cell definitions differ from the frozen record (rule 4: no change that affects results after the freeze),
* it needs `--confirm`,
* it refuses to run again when `results/heldout/DONE.json` exists (rule 3: each cell runs once). An interrupted run is resumed:
  episodes already in `episodes.csv` are not run again, the others are run exactly as they would have been (an episode is a pure function of
  its seed, configuration and the frozen code), so the resumption cannot depend on any outcome,
* held-out and development seeds are never mixed: `--set dev` takes seeds from 0 to 999 only.

Rows follow `results.FIELDS` (requirement R-04). The report is generated from the rows only (requirement R-05).
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import multiprocessing as mp
import platform
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

import robo_arm_mjcf  # noqa: E402,F401  (sets the headless GL environment before mujoco is imported)
from robo_arm_mjcf import failure as FL  # noqa: E402
from robo_arm_mjcf import results as RS  # noqa: E402
from robo_arm_mjcf import stats as ST  # noqa: E402
from robo_arm_mjcf import system as SY  # noqa: E402

XML = REPO_ROOT / "sim" / "robo_arm.xml"
PARAMS = REPO_ROOT / "cad" / "arm_parameters.csv"
CELLS = (("C0", "S1"), ("C0", "S2"), ("A1", "S1"), ("A1", "S2"), ("A2", "S1"), ("A2", "S2"), ("A3", "S2"),
         ("R1", "S1"), ("R1", "S2"), ("R2", "S1"), ("R2", "S2"), ("R3", "S1"), ("R3", "S2"), ("R4", "S1"), ("R4", "S2"))
COMPARISONS = (("A1", "S1"), ("A1", "S2"), ("A2", "S1"), ("A2", "S2"), ("A3", "S2"))      # the prespecified ones, PROTOCOL section 6
HELDOUT_SEEDS = range(10000, 10500)
DEV_MAX = 1000
HELDOUT_DIR = REPO_ROOT / "results" / "heldout"
PROTOCOL_TAG = "protocol-v1"
FROZEN_FILES = ("cad/arm_parameters.csv", "sim/robo_arm.xml", "docs/PROTOCOL.md", "scripts/run_benchmark.py")

class GuardError(SystemExit):
    pass

# ------------------------------------------------------------------------------------------------------------------ guards

def code_files(root: Path = REPO_ROOT):
    files = sorted(p for p in (root / "src" / "robo_arm_mjcf").glob("*.py"))
    files += [root / f for f in FROZEN_FILES]
    files += sorted((root / "sim" / "meshes").glob("*.stl"))
    return [p for p in files if p.exists()]

def code_hash(root: Path = REPO_ROOT) -> str:
    """SHA-256 over the library code, the parameter table, the generated model and meshes and the protocol text, in a fixed order."""
    h = hashlib.sha256()
    for p in code_files(root):
        h.update(str(p.relative_to(root)).encode())
        h.update(hashlib.sha256(p.read_bytes()).digest())
    return h.hexdigest()

def cell_hashes() -> dict:
    import mujoco  # noqa: F401
    from robo_arm_mjcf import arm_parameters as AP
    par = AP.read(PARAMS)
    return {f"{name} {family}": RS.config_hash(name, par) for name, family in CELLS}

def versions() -> dict:
    import mujoco
    return dict(python = platform.python_version(), numpy = np.__version__, mujoco = mujoco.__version__, platform = platform.platform())

def freeze_record(tag: str = PROTOCOL_TAG) -> dict:
    return dict(protocol_tag = tag, code_sha256 = code_hash(), cells = cell_hashes(), cell_order = [f"{n} {f}" for n, f in CELLS],
                heldout_seeds = [HELDOUT_SEEDS.start, HELDOUT_SEEDS.stop - 1], versions = versions(),
                frozen_utc = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S"))

def write_freeze(out_dir: Path, tag: str = PROTOCOL_TAG) -> dict:
    out_dir.mkdir(parents = True, exist_ok = True)
    path = out_dir / "FREEZE.json"
    if path.exists():
        raise GuardError(f"{path} exists: the freeze is written once")
    rec = freeze_record(tag)
    path.write_text(json.dumps(rec, indent = 2) + "\n")
    return rec

def check_heldout(out_dir: Path, confirm: bool):
    """Raise GuardError unless a held-out run may start (or resume) now."""
    if not confirm:
        raise GuardError("the held-out run needs --confirm")
    if (out_dir / "DONE.json").exists():
        raise GuardError("results/heldout/DONE.json exists: each cell runs once (PROTOCOL section 9, rule 3), "
                         "a defect found later spends the held-out set and the reserve seeds are used (rule 5)")
    path = out_dir / "FREEZE.json"
    if not path.exists():
        raise GuardError("no FREEZE.json: run with --freeze first (PROTOCOL section 9, rule 1)")
    frozen = json.loads(path.read_text())
    now = freeze_record(frozen["protocol_tag"])
    if frozen["code_sha256"] != now["code_sha256"]:
        raise GuardError("the code, parameters, model, meshes or protocol text differ from the frozen record (rule 4)")
    if frozen["cells"] != now["cells"] or frozen["cell_order"] != now["cell_order"]:
        raise GuardError("the cell definitions differ from the frozen record (rule 4)")
    if frozen["heldout_seeds"] != now["heldout_seeds"]:
        raise GuardError("the held-out seeds differ from the frozen record")
    return frozen

def seeds_for(kind: str, n: int | None):
    if kind == "heldout":
        if n not in (None, len(HELDOUT_SEEDS)):
            raise GuardError("the held-out set is always the 500 seeds 10000 to 10499")
        return HELDOUT_SEEDS
    n = 20 if n is None else n
    if not 0 < n <= DEV_MAX:
        raise GuardError("development seeds are 0 to 999")
    return range(n)

def cell_jobs(seeds):
    return [(name, family, s) for s in seeds for name, family in CELLS]

# ------------------------------------------------------------------------------------------------------------------ running

_RIG = {}

def episode_worker(job):
    import mujoco
    from robo_arm_mjcf import arm_parameters as AP
    from robo_arm_mjcf import ik as IK
    from robo_arm_mjcf import trajectory as T
    if not _RIG:
        par = AP.read(PARAMS)
        model = mujoco.MjModel.from_xml_path(str(XML))
        _RIG.update(par = par, kin = IK.ArmKinematics(par), lim = T.limits_from_model(model, par),
                    q0 = np.append(model.key_qpos[2][:5], 0.0), fo = par["finger_travel"] * 1e-3,
                    hashes = {n: RS.config_hash(n, par) for n in SY.CONFIG_KWARGS})
    r = _RIG
    name, family, seed = job
    t0 = time.perf_counter()
    res = SY.run_config(name, seed, family, r["par"], r["kin"], r["lim"], r["q0"], r["fo"])
    return RS.episode_row(res, name, r["hashes"][name], time.perf_counter() - t0)

def done_keys(path: Path):
    if not path.exists():
        return set()
    return {(r["config"], r["family"], int(r["seed"])) for r in RS.read_rows(path)}

def run(jobs, out_dir: Path, worker = episode_worker, n_jobs: int = 2, log = print):
    """Run the jobs not yet in `episodes.csv`, appending each row as it finishes. Returns the number run now."""
    out_dir.mkdir(parents = True, exist_ok = True)
    path = out_dir / "episodes.csv"
    have = done_keys(path)
    todo = [j for j in jobs if j not in have]
    if not todo:
        return 0
    new_file = not path.exists()
    t0 = time.perf_counter()
    pool = mp.get_context("spawn").Pool(n_jobs) if n_jobs > 1 else None
    try:
        with open(path, "a", newline = "") as f:
            w = csv.DictWriter(f, fieldnames = RS.FIELDS)
            if new_file:
                w.writeheader()
            it = pool.imap(worker, todo, chunksize = 1) if pool else map(worker, todo)
            for i, row in enumerate(it, 1):
                RS.validate(row)
                w.writerow(row)
                f.flush()
                if i % 100 == 0 or i == len(todo):
                    el = time.perf_counter() - t0
                    log(f"{i}/{len(todo)} episodes, {el / 60:.1f} min, about {(len(todo) - i) * el / i / 60:.1f} min left", flush = True)
    finally:
        if pool:
            pool.close()
            pool.join()
    return len(todo)

# ------------------------------------------------------------------------------------------------------------------ report

def load_rows(path: Path):
    ints = ("seed", "success", "grasped", "detected")
    floats = ("cycle_s", "place_err_mm", "tilt_deg", "saturation", "carry_mm", "pad_table_mm", "perception_err_mm", "yaw_err_deg",
              "max_lag_mm", "perception_s", "planning_s", "episode_wall_s")
    rows = []
    for r in RS.read_rows(path):
        for k in ints:
            r[k] = int(r[k])
        for k in floats:
            r[k] = float(r[k])
        rows.append(r)
    return rows

def cell_rows(rows, name, family):
    return sorted((r for r in rows if r["config"] == name and r["family"] == family), key = lambda r: r["seed"])

def fmt(v, digits=1):
    return "n/a" if v is None or not np.isfinite(v) else f"{v:.{digits}f}"

def med_iqr_p95(values, digits = 1):
    s = ST.summary(values)
    if s["n"] == 0:
        return "n/a"
    return f"{fmt(s['median'], digits)} ({fmt(s['q1'], digits)} to {fmt(s['q3'], digits)}) / {fmt(s['p95'], digits)}"

def headline_table(rows):
    lines = ["| Cell | Configuration | Episodes | Successes | Success rate (95 % Wilson) |", "|---|---|---|---|---|"]
    meaning = {"C0": "full system", "A1": "servo latency, backlash, deadband, quantisation off", "A2": "true poses",
               "A3": "straight path, no collision checking", "R1": "randomisation k = 0.5", "R2": "randomisation k = 1.0",
               "R3": "randomisation k = 1.5", "R4": "randomisation k = 2.0"}
    for name, family in CELLS:
        rs = cell_rows(rows, name, family)
        k = sum(r["success"] for r in rs)
        p, lo, hi = ST.wilson(k, len(rs))
        lines.append(f"| {name} {family} | {meaning[name]} | {len(rs)} | {k} | {100 * p:.1f} % ({100 * lo:.1f} to {100 * hi:.1f}) |")
    return "\n".join(lines)

def paired_table(rows):
    lines = ["| Comparison | Seeds | C0 | X | X minus C0 | 95 % bootstrap interval |", "|---|---|---|---|---|---|"]
    for name, family in COMPARISONS:
        x, c0 = cell_rows(rows, name, family), cell_rows(rows, "C0", family)
        if [r["seed"] for r in x] != [r["seed"] for r in c0]:
            raise ValueError(f"{name} {family} and C0 {family} are not on the same seeds")
        xv, cv = [bool(r["success"]) for r in x], [bool(r["success"]) for r in c0]
        d, lo, hi = ST.paired_difference(xv, cv)
        lines.append(f"| {name} vs C0, {family} | {len(x)} | {100 * np.mean(cv):.1f} % | {100 * np.mean(xv):.1f} % | "
                     f"{100 * d:+.1f} points | {100 * lo:+.1f} to {100 * hi:+.1f} |")
    return "\n".join(lines)

def category_table(rows):
    lines = ["| Cell | Failed | " + " | ".join(FL.CATEGORIES) + " | Instability share |", "|---|---|" + "---|" * (len(FL.CATEGORIES) + 1)]
    for name, family in CELLS:
        rs = cell_rows(rows, name, family)
        failed = [r["category"] for r in rs if not r["success"]]
        c = FL.count(failed)
        share = c["sim_instability"] / len(rs) if rs else float("nan")
        flag = " (above 1 %)" if share > 0.01 else ""
        lines.append(f"| {name} {family} | {len(failed)} | " + " | ".join(str(c[k]) for k in FL.CATEGORIES) + f" | {100 * share:.1f} %{flag} |")
    return "\n".join(lines)

def secondary_table(rows):
    cols = ["Cell", "Cycle time, successes (s)", "Placement error, successes (mm)", "Planning time, all (ms)",
            "Torque saturation, all (% of frames)", "Perception error, detected (mm)", "Detection rate"]
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for name, family in CELLS:
        rs = cell_rows(rows, name, family)
        ok = [r for r in rs if r["success"]]
        det = [r for r in rs if r["detected"]]
        a2 = name == "A2"
        lines.append(f"| {name} {family} | {med_iqr_p95([r['cycle_s'] for r in ok])} | {med_iqr_p95([r['place_err_mm'] for r in ok])} | "
                     f"{med_iqr_p95([1e3 * r['planning_s'] for r in rs], 0)} | {med_iqr_p95([100 * r['saturation'] for r in rs], 2)} | "
                     f"{'n/a (true poses)' if a2 else med_iqr_p95([r['perception_err_mm'] for r in det], 2)} | "
                     f"{'n/a' if a2 else f'{100 * len(det) / len(rs):.1f} %'} |")
    return "\n".join(lines)

def report(path: Path, rows, kind: str, freeze: dict | None, wall_hours: float):
    seeds = sorted({r["seed"] for r in rows})
    n_cell = len(cell_rows(rows, "C0", "S1"))
    unclass = sum(1 for r in rows if not r["success"] and r["category"] == "unclassified")
    nfail = sum(1 for r in rows if not r["success"])
    inst_cells = [f"{n} {f}" for n, f in CELLS if cell_rows(rows, n, f) and
                  sum(1 for r in cell_rows(rows, n, f) if r["category"] == "sim_instability") / len(cell_rows(rows, n, f)) > 0.01]
    head = ("held-out seeds 10000 to 10499, run once" if kind == "heldout" else
            f"development seeds 0 to {seeds[-1]} (a dry run, not a result)")
    fz = ""
    if freeze:
        fz = (f"\n**Freeze.** Protocol tag `{freeze['protocol_tag']}`; code hash `{freeze['code_sha256'][:16]}`; frozen {freeze['frozen_utc']} UTC, "
              f"Python {freeze['versions']['python']}, NumPy {freeze['versions']['numpy']}, MuJoCo {freeze['versions']['mujoco']}. "
              f"Cell hashes: " + ", ".join(f"{k} `{v}`" for k, v in freeze["cells"].items()) + ".\n")
    txt = f"""# Benchmark (generated)

*Generated by `scripts/run_benchmark.py`, do not edit by hand. {head}. {len(rows)} episodes, {n_cell} per cell, all cells on the same seeds. Wall-clock time of the run: {wall_hours:.2f} h.*
{fz}
**What this is.** The 15 configuration-family cells of `docs/PROTOCOL.md` section 4, each run once. Every cell is reported, with its
confidence interval, whatever the result (section 10). The setting of an episode (stow start, camera image, estimate, RRT-Connect plan, servo model with
contacts, the six criteria of section 5 judged 1.0 s after release) is that of `docs/INTEGRATION.md`. The configurations A1, A2, A3 are defined there and R1 to R4 are C0 with
every assumption of the register drawn once per episode at scale k (`src/robo_arm_mjcf/randomisation.py`). The planner and the gravity feed-forward keep
the nominal model, only the plant is randomised.

## Headline

*Table 1. Success rate with the 95 % Wilson interval, per cell.*

{headline_table(rows)}

## Prespecified comparisons

*Table 2. Difference in success rate against C0 on the same seeds with a 95 % percentile bootstrap interval over seeds (10,000 resamples, generator seed {ST.BOOTSTRAP_SEED}).
These five comparisons are the only prespecified ones (section 6), no significance threshold is claimed.*

{paired_table(rows)}

## Failure categories

*Table 3. Failed episodes by category (one category per episode, earliest-event rule of section 7). Unclassified failures: {unclass} of {nfail}. Cells with more than 1 % simulation
instabilities: {', '.join(inst_cells) if inst_cells else 'none'} (section 9, rule 6: any such cell is investigated on the reserve seeds before a claim is made).*

{category_table(rows)}

## Secondary metrics

*Table 4. Median (first to third quartile) / 95th percentile. Cycle time and placement error over successful episodes, planning time (wall-clock, this machine) and torque
saturation over the episodes in which they were measured, perception error over the episodes in which the cube was found. Not tested for differences.*

{secondary_table(rows)}

## Limits

* All results are from simulation with assumed servo, friction, mass and camera parameters (`docs/PROTOCOL.md` section 8), no hardware validation exists.
* The development seeds chose the planner clearance and the image thresholds, the held-out seeds did not. The held-out seeds are used once (section 9).
* Randomisation ranges scaled by k beyond 1 are extrapolations, floors and ceilings that keep a parameter physical are in `randomisation.LIMITS` and are active at k above 1.
* Planning time is wall-clock on one laptop-class machine with software rendering and is not comparable across machines.
"""
    path.write_text(txt)

# ------------------------------------------------------------------------------------------------------------------ main

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", choices = ("dev", "heldout"), required = True)
    ap.add_argument("--seeds", type = int, default = None, help = "development seeds 0..N-1 (default 20)")
    ap.add_argument("--jobs", type = int, default = 2)
    ap.add_argument("--freeze", action = "store_true", help = "held-out: write FREEZE.json and stop")
    ap.add_argument("--confirm", action = "store_true", help = "held-out: start the single run")
    ap.add_argument("--report-only", action = "store_true")
    ap.add_argument("--out", default = None, help = "directory of the rows (default results/heldout or results/benchmark_dev)")
    a = ap.parse_args(argv)
    heldout = a.set == "heldout"
    out_dir = Path(a.out) if a.out else (HELDOUT_DIR if heldout else REPO_ROOT / "results" / "benchmark_dev")
    seeds = seeds_for(a.set, a.seeds)
    if heldout and a.freeze:
        rec = write_freeze(out_dir)
        print(f"wrote {out_dir / 'FREEZE.json'} (code {rec['code_sha256'][:16]})")
        return 0
    frozen = None
    if heldout:
        if not a.report_only:
            frozen = check_heldout(out_dir, a.confirm)
        elif (out_dir / "FREEZE.json").exists():
            frozen = json.loads((out_dir / "FREEZE.json").read_text())
    t0 = time.perf_counter()
    if not a.report_only:
        n = run(cell_jobs(seeds), out_dir, n_jobs = a.jobs)
        print(f"ran {n} episodes", flush = True)
    rows = load_rows(out_dir / "episodes.csv")
    expected = len(CELLS) * len(seeds)
    complete = len(rows) == expected
    if heldout and not a.report_only and complete:
        (out_dir / "DONE.json").write_text(json.dumps(dict(episodes = len(rows), finished_utc = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S")), indent = 2) + "\n")
    if not complete:
        print(f"{len(rows)} of {expected} episodes are in the file, no report written")
        return 1
    wall = float(sum(r["episode_wall_s"] for r in rows)) / 3600.0 / max(1, a.jobs)
    target = REPO_ROOT / "docs" / "BENCHMARK.md" if heldout else out_dir / "BENCHMARK_dev.md"
    report(target, rows, a.set, frozen, wall)
    print(f"wrote {target}")
    return 0

if __name__ == "__main__":
    sys.exit(main())