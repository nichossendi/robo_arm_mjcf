"""
Optional module: what is a measured servo stiffness worth? (exploratory, development seeds only)

    python scripts/run_calibration_experiment.py run --seeds 100      # about 25 minutes
    python scripts/run_calibration_experiment.py report               # docs/CALIBRATION_EXPERIMENT.md

The stiffness the controller does not know (A-15, with A-01) accounts for about half of the loss when all assumptions are randomised:
the gravity feed-forward cancels the static sag of each servo with `torque / stiffness` and a stiffness other than the nominal one leaves a
residual lift or sag of the tool. The measurement that would replace A-15 is a bench test (a mass on a lever, `docs/PROTOCOL.md` section 8).
This experiment asks how accurately it has to be done. The controller's feed-forward is given the plant's true stiffness with a multiplicative
log-normal error per joint of standard deviation sigma (a bench measurement with that relative error) and the success rate is compared with the
nominal feed-forward (no measurement) and with the exact stiffness (sigma = 0).

Randomised cells R2 (k = 1) and R4 (k = 2) of `docs/PROTOCOL.md` on development seeds 0 to 99, both families, paired by seed. The library is frozen
(`results/heldout/FREEZE.json`): the feed-forward stiffness is replaced inside the worker process, as in `run_error_analysis.py`. Nothing here is a held-out result.
"""

from __future__ import annotations

import argparse
import copy
import csv
import multiprocessing as mp
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402
from scipy.stats import binomtest  # noqa: E402

import robo_arm_mjcf  # noqa: E402,F401  (sets the headless GL environment before mujoco is imported)
from robo_arm_mjcf import randomisation as RD  # noqa: E402
from robo_arm_mjcf import stats as ST  # noqa: E402
from robo_arm_mjcf import system as SY  # noqa: E402
from robo_arm_mjcf.scenario import FAMILY_ID  # noqa: E402

XML = REPO_ROOT / "sim" / "robo_arm.xml"
PARAMS = REPO_ROOT / "cad" / "arm_parameters.csv"
OUT = REPO_ROOT / "results" / "analysis" / "calibration_dev.csv"
STREAM_BENCH = 111
VARIANTS = {"nominal": None, "bench_50": 0.50, "bench_25": 0.25, "bench_10": 0.10, "exact": 0.0}   # sigma of the log-error, None = no measurement
VARIANT_TEXT = {"nominal": "no measurement (nominal stiffness assumed)", "bench_50": "bench measurement, 50 % error", "bench_25": "bench measurement, 25 % error",
                "bench_10": "bench measurement, 10 % error", "exact": "exact stiffness"}
CELLS = (("R2", 1.0), ("R4", 2.0))
FIELDS = ("variant", "cell", "family", "seed", "success", "category", "failed_criteria", "episode_wall_s")

def measured_stiffness(true_kp: np.ndarray, sigma: float, seed: int, family_id: int) -> np.ndarray:
    """The stiffness a bench measurement with relative error `sigma` would give: true value times exp(sigma z), z normal per joint."""
    rng = np.random.default_rng(np.random.SeedSequence([seed, family_id, STREAM_BENCH]))
    z = rng.standard_normal(len(true_kp))
    return np.asarray(true_kp, float) * np.exp(sigma * z)

_RIG = {}

def worker(job):
    import mujoco
    from robo_arm_mjcf import arm_parameters as AP
    from robo_arm_mjcf import ik as IK
    from robo_arm_mjcf import trajectory as T
    if not _RIG:
        par = AP.read(PARAMS)
        model = mujoco.MjModel.from_xml_path(str(XML))
        _RIG.update(par = par, kin = IK.ArmKinematics(par), lim = T.limits_from_model(model, par),
                    q0 = np.append(model.key_qpos[2][:5], 0.0), fo = par["finger_travel"] * 1e-3)
    r = _RIG
    variant, cell, family, seed = job
    k = dict(CELLS)[cell]
    sigma = VARIANTS[variant]
    fid = FAMILY_ID[family]
    orig = RD.nominal_stiffness
    if sigma is not None:
        draw = RD.draw(seed, fid, k)

        def stiffness(model):                              # the plant's stiffness, as the bench would measure it
            plant = copy.deepcopy(model)
            RD.apply(plant, r["par"], draw)
            return measured_stiffness(plant.actuator_gainprm[:, 0], sigma, seed, fid)

        RD.nominal_stiffness = stiffness
    t0 = time.perf_counter()
    try:
        res = SY.run_system_episode(seed, family, r["par"], r["kin"], r["lim"], r["q0"], r["fo"], k = k)
    finally:
        RD.nominal_stiffness = orig
    o = res.outcome
    return dict(variant = variant, cell = cell, family = family, seed = seed, success = int(res.success), category = res.category,
                failed_criteria = " ".join(o.failed) if o else "", episode_wall_s = time.perf_counter() - t0)

def run(n_seeds: int, jobs: int, out: Path = OUT, work=worker, log = print):
    if not 0 < n_seeds <= 1000:
        raise SystemExit("development seeds are 0 to 999")
    out.parent.mkdir(parents = True, exist_ok = True)
    have = set()
    if out.exists():
        with open(out, newline = "") as f:
            have = {(r["variant"], r["cell"], r["family"], int(r["seed"])) for r in csv.DictReader(f)}
    todo = [(v, c, fam, s) for s in range(n_seeds) for fam in ("S1", "S2") for c, _ in CELLS for v in VARIANTS
            if (v, c, fam, s) not in have]
    if not todo:
        return 0
    new = not out.exists()
    pool = mp.get_context("spawn").Pool(jobs) if jobs > 1 else None
    t0 = time.perf_counter()
    try:
        with open(out, "a", newline = "") as f:
            w = csv.DictWriter(f, fieldnames = FIELDS)
            if new:
                w.writeheader()
            for i, row in enumerate(pool.imap(work, todo, chunksize = 1) if pool else map(work, todo), 1):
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

def load(path: Path = OUT):
    with open(path, newline = "") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["seed"], r["success"] = int(r["seed"]), int(r["success"])
    return rows

def summarise(rows):
    """{(cell, family): {variant: (successes, n, lost, gained)}}, lost / gained against the nominal feed-forward on the same seeds."""
    out = {}
    for cell, _ in CELLS:
        for fam in ("S1", "S2"):
            base = {r["seed"]: r["success"] for r in rows if r["variant"] == "nominal" and r["cell"] == cell and r["family"] == fam}
            d = {}
            for v in VARIANTS:
                rs = [r for r in rows if r["variant"] == v and r["cell"] == cell and r["family"] == fam]
                lost = sum(1 for r in rs if base.get(r["seed"]) == 1 and r["success"] == 0)
                gained = sum(1 for r in rs if base.get(r["seed"]) == 0 and r["success"] == 1)
                d[v] = (sum(r["success"] for r in rs), len(rs), lost, gained)
            out[(cell, fam)] = d
    return out

def category_counts(rows, cell, fam, variant):
    c = {}
    for r in rows:
        if r["variant"] == variant and r["cell"] == cell and r["family"] == fam and not r["success"]:
            c[r["category"]] = c.get(r["category"], 0) + 1
    return c

def sign_test_p(gained: int, lost: int) -> float:
    """Exact two-sided sign test on the episodes that changed (1 when none changed)."""
    return float(binomtest(gained, gained + lost, 0.5).pvalue) if gained + lost else 1.0

def p_text(p: float) -> str:
    return "< 0.001" if p < 0.001 else f"{p:.3f}"

def build():
    rows = load()
    seeds = sorted({r["seed"] for r in rows})
    summ = summarise(rows)
    lines = ["| Randomisation | Family | " + " | ".join(VARIANT_TEXT[v] for v in VARIANTS) + " |", "|---|---|" + "---|" * len(VARIANTS)]
    for (cell, fam), d in summ.items():
        cells = []
        for v in VARIANTS:
            k, n, lost, gained = d[v]
            p, lo, hi = ST.wilson(k, n)
            extra = "" if v == "nominal" else f"; +{gained} / -{lost}"
            cells.append(f"{100 * p:.0f} % ({100 * lo:.0f} to {100 * hi:.0f}){extra}")
        lines.append(f"| {cell} (k = {dict(CELLS)[cell]:g}) | {fam} | " + " | ".join(cells) + " |")
    cats = ["| Randomisation | Family | Variant | grasp_failure | collision | drop_in_transit | placement_error | other |", "|---|---|---|---|---|---|---|---|"]
    for cell, _ in CELLS:
        for fam in ("S1", "S2"):
            for v in ("nominal", "exact"):
                c = category_counts(rows, cell, fam, v)
                other = sum(n for k_, n in c.items() if k_ not in ("grasp_failure", "collision", "drop_in_transit", "placement_error"))
                cats.append(f"| {cell} | {fam} | {v} | {c.get('grasp_failure', 0)} | {c.get('collision', 0)} | {c.get('drop_in_transit', 0)} | {c.get('placement_error', 0)} | {other} |")
    pooled = ["| Randomisation | Variant | Success (both families) | Gained / lost | Exact sign test p |", "|---|---|---|---|---|"]
    for cell, _ in CELLS:
        for v in VARIANTS:
            k = n = lost = gained = 0
            for fam in ("S1", "S2"):
                a, b, c, d = summ[(cell, fam)][v]
                k, n, lost, gained = k + a, n + b, lost + c, gained + d
            p, lo, hi = ST.wilson(k, n)
            pv = "" if v == "nominal" else p_text(sign_test_p(gained, lost))
            pooled.append(f"| {cell} | {v} | {100 * p:.0f} % ({100 * lo:.0f} to {100 * hi:.0f}) | {'' if v == 'nominal' else f'+{gained} / -{lost}'} | {pv} |")
    txt = f"""# Calibration experiment: what is a measured stiffness worth? (generated, exploratory)

*Generated by `scripts/run_calibration_experiment.py report`, do not edit by hand. Development seeds 0 to {seeds[-1]} ({len(seeds)} per cell, the same seeds in every column), the randomised cells R2 and R4 of
`docs/PROTOCOL.md`. Not a held-out result and not a prespecified comparison.*

**Question.** The gravity feed-forward of the controller cancels the static sag of each servo with `torque / stiffness`. When the true stiffness differs from the nominal one (assumptions A-15 and A-01),
a residual lift or sag of the tool remains (`docs/ERROR_ANALYSIS.md`). How accurate must a bench measurement of the stiffness be (`docs/PROTOCOL.md` section 8, A-15: a mass on a lever) to remove that loss?

**Method.** Same episodes as the cells R2 and R4 (all assumptions randomised at k = 1 and k = 2, camera included). The only change is the stiffness the feed-forward uses: the nominal one (the benchmark), the true one of the plant multiplied
by exp(sigma z) per joint with z standard normal (sigma = 0.5, 0.25, 0.1: a bench measurement with that relative error, independent per joint) and the exact one. Nothing else in the controller changes.

*Table 1. Success rate (95 % Wilson) and for each measured variant, the episodes gained (+) and lost (-) against the nominal feed-forward on the same seeds.*

{chr(10).join(lines)}

*Table 2. Failures by category for the nominal feed-forward and for the exact stiffness.*

{chr(10).join(cats)}

*Table 3. Both families together (200 episodes per row): success rate and the sign test on the episodes that changed against the nominal feed-forward (exact, two-sided, exploratory, no correction for the number of rows).*

{chr(10).join(pooled)}

## Limits

* The measured value replaces the stiffness of all five joints, a real measurement is made per joint on a bench, with other errors (the lever arm, the supply voltage) that the log-normal error stands in for.
* It corrects only the feed-forward. A controller with feedback on the tool position would also correct the deadband, backlash and camera errors. This experiment does not test that.
* One hundred episodes per cell: an interval for 5 failures in 100 episodes is 2 to 11 %. Development seeds only.
* The library was not changed (it is frozen). The experiment replaces the stiffness inside the worker process.
"""
    (REPO_ROOT / "docs" / "CALIBRATION_EXPERIMENT.md").write_text(txt)
    print("wrote docs/CALIBRATION_EXPERIMENT.md")

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest = "cmd", required = True)
    r = sub.add_parser("run")
    r.add_argument("--seeds", type = int, default = 100)
    r.add_argument("--jobs", type = int, default = 2)
    sub.add_parser("report")
    a = ap.parse_args(argv)
    if a.cmd == "run":
        print(f"ran {run(a.seeds, a.jobs)} episodes")
        return 0
    build()
    return 0

if __name__ == "__main__":
    sys.exit(main())