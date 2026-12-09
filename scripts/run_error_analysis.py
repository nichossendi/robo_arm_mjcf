"""
Exploratory error analysis and sim-to-real gap table. Nothing here is a prespecified comparison.

    python scripts/run_error_analysis.py ofat --seeds 100       # one-factor-at-a-time runs on development seeds (about 50 minutes)
    python scripts/run_error_analysis.py report                 # docs/ERROR_ANALYSIS.md, docs/SIM2REAL_GAP.md, docs/figures/*.png

Two sources, kept apart in the documents:

* **The held-out rows** (`results/heldout/episodes.csv`, read only, no held-out episode is run). The randomised draws of every episode
  are recomputed from its seed (`randomisation.draw`, the camera draws of `system.py`) and related to the outcome: the success curve over k,
  univariate separation of the failures and a logistic regression. These are associations in data that were produced once.
* **New episodes on development seeds 0 to 99** (`ofat`): the 13 plant assumptions randomised one at a time at k = 2 with everything else
  nominal, the camera alone, all plant assumptions together, all plant assumptions with a gravity feed-forward that knows the true stiffness and
  everything together (R4 on development seeds). This is the controlled test of the hypotheses read from the associations. The library
  is not changed (it is frozen, `results/heldout/FREEZE.json`): the one-at-a-time draws are made by replacing `randomisation.draw` inside the worker process.
"""

from __future__ import annotations

import argparse
import csv
import math
import multiprocessing as mp
import re
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

import robo_arm_mjcf  # noqa: E402,F401  (sets the headless GL environment before mujoco is imported)
from robo_arm_mjcf import camera as C  # noqa: E402
from robo_arm_mjcf import randomisation as RD  # noqa: E402
from robo_arm_mjcf import results as RS  # noqa: E402
from robo_arm_mjcf import stats as ST  # noqa: E402
from robo_arm_mjcf import system as SY  # noqa: E402
from robo_arm_mjcf.scenario import FAMILY_ID  # noqa: E402

XML = REPO_ROOT / "sim" / "robo_arm.xml"
PARAMS = REPO_ROOT / "cad" / "arm_parameters.csv"
HELDOUT_ROWS = REPO_ROOT / "results" / "heldout" / "episodes.csv"
OUT_DIR = REPO_ROOT / "results" / "analysis"
K_OF = {"R1": 0.5, "R2": 1.0, "R3": 1.5, "R4": 2.0}
OFAT_K = 2.0
OFAT_FIELDS = ("group", "family", "seed", "success", "category", "failed_criteria", "episode_wall_s")
OFAT_GROUPS = (["none"] + list(RD.ORDER) + ["camera", "plant", "plant_ff_true", "all"])
GROUP_TEXT = {"none": "nothing randomised (C0)", "camera": "camera only (A-09, A-10)",
              "plant": "all 13 plant assumptions, camera nominal", "plant_ff_true": "all 13 plant assumptions, feed-forward knows the true stiffness",
              "all": "everything (R4 on development seeds)"}
for _aid, (_name, *_r) in RD.RANGES.items():
    GROUP_TEXT[_aid] = f"{_aid} {_name} only"
PREDICTORS = tuple(RD.ORDER) + ("noise_sigma", "cam_translation_mm", "cam_rotation_deg")
PREDICTOR_TEXT = {**{a: f"{a} {RD.RANGES[a][0]}" for a in RD.ORDER}, "noise_sigma": "A-10 image noise sigma",
                  "cam_translation_mm": "A-09 camera translation (mm)", "cam_rotation_deg": "A-09 camera rotation (deg)"}

# ----------------------------------------------------------------------------------------------------- one-factor-at-a-time

def ofat_draw(only, seed: int, family_id: int, k: float, draw = None) -> RD.Draw:
    """The draw of `randomisation.draw` for the assumptions in `only`, nominal values for the others."""
    full = (draw or RD.draw)(seed, family_id, k)
    return RD.Draw(k, {a: (full.values[a] if a in only else RD.RANGES[a][1]) for a in RD.ORDER})

def group_settings(group: str):
    """(k, plant assumptions randomised, camera randomised, feed-forward knows the true stiffness) of an OFAT group."""
    if group == "none":
        return 0.0, (), False, False
    if group in RD.RANGES:
        return OFAT_K, (group,), False, False
    return OFAT_K, {"camera": (), "plant": tuple(RD.ORDER), "plant_ff_true": tuple(RD.ORDER), "all": tuple(RD.ORDER)}[group], \
        group in ("camera", "all"), group == "plant_ff_true"

_RIG = {}

def ofat_worker(job):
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
    group, family, seed = job
    k, only, camera, ff_true = group_settings(group)
    kwargs = dict(k = k)
    if not camera and k > 0:                                  # the camera stays nominal
        kwargs.update(noise_sigma = 2.0, camera_error = C.CameraError())
    orig_draw, orig_kp = RD.draw, RD.nominal_stiffness
    RD.draw = lambda s, f, kk: ofat_draw(only, s, f, kk, orig_draw)
    if ff_true:
        RD.nominal_stiffness = lambda model: None
    t0 = time.perf_counter()
    try:
        res = SY.run_system_episode(seed, family, r["par"], r["kin"], r["lim"], r["q0"], r["fo"], **kwargs)
    finally:
        RD.draw, RD.nominal_stiffness = orig_draw, orig_kp
    o = res.outcome
    return dict(group = group, family = family, seed = seed, success = int(res.success), category = res.category,
                failed_criteria = " ".join(o.failed) if o else "", episode_wall_s = time.perf_counter() - t0)

def run_ofat(n_seeds: int, jobs: int, out: Path = OUT_DIR / "ofat_dev.csv", worker = ofat_worker, log = print):
    if not 0 < n_seeds <= 1000:
        raise SystemExit("development seeds are 0 to 999")
    out.parent.mkdir(parents = True, exist_ok = True)
    have = set()
    if out.exists():
        with open(out, newline = "") as f:
            have = {(r["group"], r["family"], int(r["seed"])) for r in csv.DictReader(f)}
    todo = [(g, fam, s) for s in range(n_seeds) for fam in ("S1", "S2") for g in OFAT_GROUPS if (g, fam, s) not in have]
    if not todo:
        return 0
    new = not out.exists()
    pool = mp.get_context("spawn").Pool(jobs) if jobs > 1 else None
    t0 = time.perf_counter()
    try:
        with open(out, "a", newline = "") as f:
            w = csv.DictWriter(f, fieldnames = OFAT_FIELDS)
            if new:
                w.writeheader()
            for i, row in enumerate(pool.imap(worker, todo, chunksize = 1) if pool else map(worker, todo), 1):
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

def load_ofat(path: Path):
    with open(path, newline = "") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["seed"], r["success"] = int(r["seed"]), int(r["success"])
    return rows

# ----------------------------------------------------------------------------------------------------- held-out associations

def heldout_rows(path: Path = HELDOUT_ROWS):
    with open(path, newline = "") as f:
        return [r for r in csv.DictReader(f)]

def recompute_predictors(config: str, family: str, seed: int) -> dict:
    """The randomised quantities of an episode, recomputed from its seed (the same calls the episode made)."""
    k, fid = K_OF[config], FAMILY_ID[family]
    d = RD.draw(seed, fid, k).values
    sigma = SY.draw_noise_sigma(np.random.default_rng(np.random.SeedSequence([seed, fid, SY.STREAM_SIGMA])), k)
    cam = C.draw_camera_error(np.random.default_rng(np.random.SeedSequence([seed, fid, SY.STREAM_CAMERA])), k)
    out = dict(d)
    out["noise_sigma"] = sigma
    out["cam_translation_mm"] = float(np.linalg.norm(cam.translation_mm))
    out["cam_rotation_deg"] = math.degrees(float(np.linalg.norm(cam.rotation_vec_rad)))
    return out

def design_matrix(rows):
    """Rows of R-cells -> (X with the predictors and two stiffness terms, success vector, config names)."""
    X, y, cfg = [], [], []
    for r in rows:
        if r["config"] not in K_OF:
            continue
        p = recompute_predictors(r["config"], r["family"], int(r["seed"]))
        lnk = math.log(p["A-15"] / RD.RANGES["A-15"][1])
        X.append([p[a] for a in PREDICTORS] + [abs(lnk)])
        y.append(int(r["success"]))
        cfg.append(r["config"])
    return np.array(X), np.array(y), cfg

def auc(score, positive):
    """Probability that a random positive has a larger score than a random negative (Mann-Whitney U / (n+ n-)), ties count half."""
    score, positive = np.asarray(score, float), np.asarray(positive, bool)
    n1, n0 = int(positive.sum()), int((~positive).sum())
    if n1 == 0 or n0 == 0:
        return float("nan")
    order = np.argsort(score, kind = "mergesort")
    ranks = np.empty(len(score))
    s = score[order]
    i = 0
    while i < len(s):
        j = i
        while j + 1 < len(s) and s[j + 1] == s[i]:
            j += 1
        ranks[order[i:j + 1]] = 0.5 * (i + j) + 1.0
        i = j + 1
    return float((ranks[positive].sum() - n1 * (n1 + 1) / 2.0) / (n1 * n0))

def logistic_fit(X, y, ridge: float = 1e-6, iters: int = 50):
    """Maximum-likelihood logistic regression by Newton steps on standardised columns, returns (coef, se, intercept) per SD."""
    X = np.asarray(X, float)
    mu, sd = X.mean(axis = 0), X.std(axis = 0)
    sd[sd == 0] = 1.0
    Z = np.column_stack([np.ones(len(X)), (X - mu) / sd])
    b = np.zeros(Z.shape[1])
    pen = np.eye(Z.shape[1]) * ridge
    pen[0, 0] = 0.0
    for _ in range(iters):
        p = 1.0 / (1.0 + np.exp(-np.clip(Z @ b, -30, 30)))
        g = Z.T @ (y - p) - pen @ b
        H = Z.T @ (Z * (p * (1 - p))[:, None]) + pen
        step = np.linalg.solve(H, g)
        b = b + step
        if np.max(np.abs(step)) < 1e-9:
            break
    p = 1.0 / (1.0 + np.exp(-np.clip(Z @ b, -30, 30)))
    H = Z.T @ (Z * (p * (1 - p))[:, None]) + pen
    se = np.sqrt(np.diag(np.linalg.inv(H)))
    return b[1:], se[1:], b[0]

# ----------------------------------------------------------------------------------------------------- sim-to-real table

def protocol_register(path: Path = REPO_ROOT / "docs" / "PROTOCOL.md"):
    """Rows of the assumption register: id -> (parameter, nominal, range at k = 1, measurement), parsed from the protocol text."""
    out = {}
    for line in path.read_text().splitlines():
        if re.match(r"\| A-\d\d \|", line):
            c = [x.strip() for x in line.strip().strip("|").split("|")]
            out[c[0]] = (c[1], c[2], c[3], c[4])
    return out

def wilson_text(k, n):
    p, lo, hi = ST.wilson(k, n)
    return f"{100 * p:.0f} % ({100 * lo:.0f} to {100 * hi:.0f})"

def first_sentence(text: str, limit: int = 220) -> str:
    s = re.split(r"(?<=[.;]) ", text)[0]
    return s if len(s) <= limit else s[:limit].rsplit(" ", 1)[0] + " ..."

# ----------------------------------------------------------------------------------------------------- report

def spearman(a, b):
    ra, rb = np.argsort(np.argsort(a)).astype(float), np.argsort(np.argsort(b)).astype(float)
    return float(np.corrcoef(ra, rb)[0, 1])

def curve_data(rows):
    """{family: [(k, successes, n)]} for k = 0 (C0) and the four R cells."""
    out = {}
    for fam in ("S1", "S2"):
        pts = []
        for cfg, k in (("C0", 0.0), ("R1", 0.5), ("R2", 1.0), ("R3", 1.5), ("R4", 2.0)):
            rs = [r for r in rows if r["config"] == cfg and r["family"] == fam]
            pts.append((k, sum(int(r["success"]) for r in rs), len(rs)))
        out[fam] = pts
    return out

def draw_curve(curve, path: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize = (6.4, 4.0), dpi = 160)
    style = {"S1": ("#0072B2", "o", "S1 (no obstacles)"), "S2": ("#D55E00", "s", "S2 (two obstacles)")}
    for fam, pts in curve.items():
        col, mk, label = style[fam]
        ks = np.array([p[0] for p in pts])
        w = np.array([ST.wilson(p[1], p[2]) for p in pts]) * 100
        ax.errorbar(ks + (0.015 if fam == "S2" else -0.015), w[:, 0], yerr = [w[:, 0] - w[:, 1], w[:, 2] - w[:, 0]], color = col, marker = mk,
                    capsize = 3, lw = 1.6, ms = 5, label = label)
    ax.axhline(50, color = "#999999", lw = 0.8, ls = ":")
    ax.set_xlabel("randomisation scale k (0 = nominal)")
    ax.set_ylabel("success rate (%), 500 episodes per point")
    ax.set_xticks([0, 0.5, 1, 1.5, 2])
    ax.set_ylim(40, 101)
    ax.legend(loc = "lower left", frameon = False)
    ax.set_title("Held-out success against randomisation scale (95 % Wilson)", fontsize = 10)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)

def auc_table(X, y, cats, family_rows_cat, positive_cat = None):
    """Rows (name, auc_failure, direction) sorted by strength. `positive_cat` None = any failure."""
    pos = np.array([(c != "") if positive_cat is None else (c == positive_cat) for c in family_rows_cat])
    keep = np.array([c == "" or positive_cat is None or c == positive_cat for c in family_rows_cat])
    out = []
    for j, name in enumerate(list(PREDICTORS) + ["abs_ln_A15"]):
        a = auc(X[keep, j], pos[keep])
        out.append((name, a))
    out.sort(key = lambda t: -abs(t[1] - 0.5) if np.isfinite(t[1]) else 0)
    return out

def predictor_name(n):
    return "|ln(A-15 / nominal)| (stiffness off nominal either way)" if n == "abs_ln_A15" else PREDICTOR_TEXT[n]

def association_text(rows):
    lines = []
    check_rows = [r for r in rows if r["config"] in K_OF]
    cam = np.array([recompute_predictors(r["config"], r["family"], int(r["seed"]))["cam_translation_mm"] for r in check_rows])
    perr = np.array([float(r["perception_err_mm"]) for r in check_rows])
    rho = spearman(cam, perr)
    lines.append(f"**Check of the recomputed draws.** The camera translation recomputed from the seed has Spearman correlation {rho:.2f} with the perception error logged "
                 f"during the episode, over {len(check_rows)} randomised episodes (a recomputation with the wrong seeds would give about 0).")
    for fam in ("S1", "S2"):
        fr = [r for r in rows if r["config"] in K_OF and r["family"] == fam]
        X, y, cfg = design_matrix(fr)
        cats = [r["category"] if not int(r["success"]) else "" for r in fr]
        lines.append(f"\n### {fam}\n")
        lines.append(f"*Table A-{fam}. Univariate separation of failures from successes over the {len(fr)} randomised episodes of {fam} (R1 to R4 pooled). "
                     f"AUC is the probability that a failed episode has a larger value of the quantity than a successful one: 0.5 is no separation, "
                     f"above 0.5 failures have larger values, below 0.5 smaller values. The six strongest of any failure and of grasp_failure alone"
                     f"{' and of collision alone' if fam == 'S2' else ''}.*\n")
        cols = [("any failure", None), ("grasp_failure", "grasp_failure")] + ([("collision", "collision")] if fam == "S2" else [])
        tabs = {name: auc_table(X, y, cats, cats, pc) for name, pc in cols}
        lines.append("| Rank | " + " | ".join(f"{name}: quantity (AUC)" for name, _ in cols) + " |")
        lines.append("|---|" + "---|" * len(cols))
        for i in range(6):
            lines.append(f"| {i + 1} | " + " | ".join(f"{predictor_name(tabs[n][i][0]).split(' (')[0]} ({tabs[n][i][1]:.2f})" for n, _ in cols) + " |")
        hi = np.array([c in ("R2", "R3", "R4") for c in cfg])
        coef, se, _ = logistic_fit(X[hi], 1 - y[hi])
        names = list(PREDICTORS) + ["abs_ln_A15"]
        order = np.argsort(-np.abs(coef / se))
        lines.append(f"\n*Table L-{fam}. Logistic regression of failure on the standardised quantities, R2 to R4 pooled ({int(hi.sum())} episodes, "
                     f"{int((1 - y[hi]).sum())} failures). The odds ratio is the change in the odds of failure for one standard deviation of the quantity, the others held "
                     f"fixed. Interval: Wald, 95 %. The quantities are correlated by construction (A-01 with A-11 through the J2 torque, A-15 with its absolute value), so single coefficients are not "
                     f"stable estimates. Exploratory.*\n")
        lines.append("| Quantity | Odds ratio per SD | 95 % interval | z |")
        lines.append("|---|---|---|---|")
        for j in order[:10]:
            lo, hi_ = math.exp(coef[j] - 1.96 * se[j]), math.exp(coef[j] + 1.96 * se[j])
            lines.append(f"| {predictor_name(names[j])} | {math.exp(coef[j]):.2f} | {lo:.2f} to {hi_:.2f} | {coef[j] / se[j]:+.1f} |")
    return "\n".join(lines)

def ofat_summary(ofat_rows):
    """{group: {family: (successes, n)}} and the discordant counts against 'none' by seed."""
    table, disc = {}, {}
    base = {(r["family"], r["seed"]): r["success"] for r in ofat_rows if r["group"] == "none"}
    for g in OFAT_GROUPS:
        table[g], disc[g] = {}, {}
        for fam in ("S1", "S2"):
            rs = [r for r in ofat_rows if r["group"] == g and r["family"] == fam]
            table[g][fam] = (sum(r["success"] for r in rs), len(rs))
            lost = sum(1 for r in rs if base.get((fam, r["seed"])) == 1 and r["success"] == 0)
            gained = sum(1 for r in rs if base.get((fam, r["seed"])) == 0 and r["success"] == 1)
            disc[g][fam] = (lost, gained)
    return table, disc

def ofat_text(ofat_rows):
    table, disc = ofat_summary(ofat_rows)
    seeds = sorted({r["seed"] for r in ofat_rows})
    lines = [f"*Table O. Success rate with one group of assumptions randomised at k = {OFAT_K:g}, everything else nominal, development seeds 0 to {seeds[-1]} "
             f"({len(seeds)} per cell, the same seeds in every row, 95 % Wilson interval). Lost / gained: episodes that succeed with nothing randomised and fail in this group, "
             f"and the reverse.*\n",
             "| Group | S1 success | S1 lost / gained | S2 success | S2 lost / gained |", "|---|---|---|---|---|"]
    for g in OFAT_GROUPS:
        c1, c2 = table[g]["S1"], table[g]["S2"]
        lines.append(f"| {GROUP_TEXT[g]} | {wilson_text(*c1)} | {disc[g]['S1'][0]} / {disc[g]['S1'][1]} | {wilson_text(*c2)} | {disc[g]['S2'][0]} / {disc[g]['S2'][1]} |")
    return "\n".join(lines), table

def build():
    rows = heldout_rows()
    curve = curve_data(rows)
    fig = REPO_ROOT / "docs" / "figures" / "degradation_curve.png"
    draw_curve(curve, fig)
    ofat_path = OUT_DIR / "ofat_dev.csv"
    ofat_rows = load_ofat(ofat_path) if ofat_path.exists() else []
    curve_lines = ["| Scale k | S1 successes | S1 rate (95 % Wilson) | S2 successes | S2 rate (95 % Wilson) |", "|---|---|---|---|---|"]
    for (k, s1, n1), (_, s2, n2) in zip(curve["S1"], curve["S2"]):
        curve_lines.append(f"| {k:g} | {s1} / {n1} | {wilson_text(s1, n1)} | {s2} / {n2} | {wilson_text(s2, n2)} |")
    if ofat_rows:
        otext, table = ofat_text(ofat_rows)
    else:
        otext, table = "*The one-factor-at-a-time runs have not been made.*", None
    txt = f"""# Error analysis (generated, exploratory)

*Generated by `scripts/run_error_analysis.py report`, do not edit by hand. Everything in this document is exploratory: none of it is among the comparisons prespecified in
`docs/PROTOCOL.md` section 6. Part 1 reads the held-out rows that exist (`results/heldout/episodes.csv`, no held-out episode is run). Part 3 runs new episodes on development seeds.*

## 1. Success against the randomisation scale

![Success against the randomisation scale](figures/degradation_curve.png)

*Table 1. The held-out cells C0 (k = 0), R1 to R4, 500 episodes each.*

{chr(10).join(curve_lines)}

## 2. What separates the failures from the successes (held-out rows)

The randomised quantities of each episode are recomputed from its seed with the functions the episode used (`randomisation.draw`, `system.draw_noise_sigma`, `camera.draw_camera_error`).
These are associations in data produced once, not tests of cause (Part 3 is the test).

{association_text(rows)}

## 3. One group at a time (development seeds, new episodes)

{otext}

## Limits

* Part 2 is correlational and uses only the episodes that were run. Part 3 uses development seeds, which the planner clearance and the image thresholds were tuned on, and 100 episodes per cell
  (a 95 % interval is wide: for 5 failures in 100 episodes it is 2 to 11 %).
* The gravity feed-forward, planner and trajectory limits are nominal in every group except `plant_ff_true`, where the feed-forward uses the stiffness of the true plant.
* The one-at-a-time draws are those of the full draw at k = 2 with the other quantities set to nominal, so an interaction between quantities is not seen except in the groups that combine them.
"""
    (REPO_ROOT / "docs" / "ERROR_ANALYSIS.md").write_text(txt)
    # sim-to-real gap table
    reg = protocol_register()
    sens = lambda a: table and table[a]
    lines = ["| ID | Parameter | Nominal used | Range at k = 1 | Success when randomised alone at k = 2 (S1 / S2, development seeds) | Exercised by | Measurement that would replace it |",
             "|---|---|---|---|---|---|---|"]
    for aid in sorted(reg):
        name, nominal, rng, meas = reg[aid]
        if aid in RD.RANGES and table:
            t = table[aid]
            alone = f"{wilson_text(*t['S1']).split(' (')[0]} / {wilson_text(*t['S2']).split(' (')[0]}"
            ex = "R1 to R4, one-at-a-time" + (", A1 (together with A-03 to A-06)" if aid in ("A-03", "A-04", "A-05", "A-06") else "")
        elif aid in ("A-09", "A-10") and table:
            t = table["camera"]
            alone = f"{wilson_text(*t['S1']).split(' (')[0]} / {wilson_text(*t['S2']).split(' (')[0]} (A-09 and A-10 together)"
            ex = "R1 to R4, camera alone, A2 (true poses)"
        else:
            alone, ex = "n/a", "none"
        lines.append(f"| {aid} | {name} | {nominal} | {rng} | {alone} | {ex} | {first_sentence(meas)} |")
    extra = ""
    if table:
        _, disc = ofat_summary(ofat_rows)
        n_ep = {fam: table["none"][fam][1] for fam in ("S1", "S2")}
        alone = sorted(((disc[g]["S1"][0] + disc[g]["S2"][0], g) for g in list(RD.ORDER) + ["camera"]), reverse = True)
        ranked = ", ".join(f"{GROUP_TEXT[g].replace(' only', '')} ({n} of {n_ep['S1'] + n_ep['S2']})" for n, g in alone if n > 0)
        singles = {fam: sum(disc[g][fam][0] for g in RD.ORDER) for fam in ('S1', 'S2')}
        comb = lambda g: f"{wilson_text(*table[g]['S1']).split(' (')[0]} / {wilson_text(*table[g]['S2']).split(' (')[0]}"
        extra = f"""
**Which to measure first.** Episodes lost (succeed with nothing randomised, fail with that assumption alone at k = 2, S1 and S2 together): {ranked or 'none'}. The other assumptions
alone lost nothing at this scale (they may still matter in combination).

**Combinations.** All thirteen plant assumptions together, camera nominal: {comb('plant')} (S1 / S2), the camera alone: {comb('camera')}, both: {comb('all')},
all plant assumptions with a feed-forward that knows the true stiffness: {comb('plant_ff_true')}. The thirteen plant assumptions alone lose {singles['S1']} (S1) and {singles['S2']} (S2) episodes of {n_ep['S1']} when added up one by one, together they lose {disc['plant']['S1'][0]} and {disc['plant']['S2'][0]}.
"""
    gap = f"""# Sim-to-real gap table (generated)

*Generated by `scripts/run_error_analysis.py report` from the assumption register of `docs/PROTOCOL.md` section 8 and the one-at-a-time runs of `docs/ERROR_ANALYSIS.md` Part 3. Do not edit by hand. None of the nominal values has been measured on hardware.*

For each assumption: the nominal value the simulation used, how sensitive the success rate was to it and the measurement that would replace it. Sensitivity here is the success rate on
development seeds when that assumption alone is moved to its range scaled by k = 2 (S1 / S2). With nothing randomised the same seeds succeed
{wilson_text(*table['none']['S1']).split(' (')[0] if table else 'n/a'} / {wilson_text(*table['none']['S2']).split(' (')[0] if table else 'n/a'} of the time. A value close to that rate means the assumption alone
did not matter at the scale tried, it says nothing about interactions. The ablation A1 (A-03 to A-06 set to zero) and A2 (true poses) did not change the held-out success rate at nominal
values (`docs/BENCHMARK.md`, Table 2). The measurement column gives the first sentence of the protocol's entry, the full text is in `docs/PROTOCOL.md` section 8.

{chr(10).join(lines)}

Items not exercised by any experiment: none of the thirteen plant assumptions or the two camera assumptions, the table lists what exercises each. Not covered by any assumption of the register: the
geometry of the printed parts (tolerances, flexure), servo-to-servo variation within a model, the supply voltage sag under load, the lighting of a real scene and the real friction of the table and
the obstacles (fixed at 0.8 and 0.6 in all runs).
{extra}"""
    (REPO_ROOT / "docs" / "SIM2REAL_GAP.md").write_text(gap)
    print("wrote docs/ERROR_ANALYSIS.md, docs/SIM2REAL_GAP.md,", fig)

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest = "cmd", required = True)
    o = sub.add_parser("ofat")
    o.add_argument("--seeds", type = int, default = 100)
    o.add_argument("--jobs", type = int, default = 2)
    sub.add_parser("report")
    a = ap.parse_args(argv)
    if a.cmd == "ofat":
        n = run_ofat(a.seeds, a.jobs)
        print(f"ran {n} episodes")
        return 0
    build()
    return 0

if __name__ == "__main__":
    sys.exit(main())