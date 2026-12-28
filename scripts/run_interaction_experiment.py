"""
Exploratory test of the finding that the assumptions interact: pairs of assumptions against the same two alone (development seeds only).

    python scripts/run_interaction_experiment.py run --seeds 100     # 3,600 episodes, about 55 minutes on two cores
    python scripts/run_interaction_experiment.py report             # docs/INTERACTION_EXPERIMENT.md

(`docs/ERROR_ANALYSIS.md`) found that the thirteen plant assumptions randomised together at k = 2 lose 20 of 100 episodes in S1 and 37 of 100 in S2, against 1 and 23
added one by one and `docs/RESULTS.md` left the reason as a hypothesis: a softer servo, a deadband and a lower torque each add a few millimetres of tool error and the
tolerances are exceeded only by the sum. This experiment runs pairs.

Players. The six assumptions or groups that lost at least one episode alone at k = 2 (`docs/SIM2REAL_GAP.md`): A-01 usable torque, A-04 deadband, A-05 backlash,
A-13 servo inertia, A-15 position-loop stiffness and the camera (A-09 and A-10 together). All 15 pairs. Three control pairs among assumptions that lost nothing alone:
A-07 with A-08, A-02 with A-06, A-12 with A-14. Each pair is run at k = 2 on development seeds 0 to 99, both families, with everything else nominal. The draws are
those of the single runs of `results/analysis/ofat_dev.csv` (same seeds, same stream), so the episodes are paired with the singles.

Comparison. For a pair (A, B), the seeds lost (succeeded with nothing randomised, failed with the randomisation) by A alone or by B alone form the union U. The pair
is compared with U: new = seeds lost by the pair but in neither single, rescued = seeds in U that the pair does not lose. New and rescued episodes also arise from
chance (an episode close to a tolerance flips with any change), so only an excess of new over rescued is read as an interaction. An exact two-sided sign test on the two
counts is reported, not corrected for the number of pairs.

The predictions below were written before any episode of this experiment was run (they are part of this file and the report prints their hash).
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import itertools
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
import run_error_analysis as EA  # noqa: E402
from robo_arm_mjcf import camera as C  # noqa: E402
from robo_arm_mjcf import randomisation as RD  # noqa: E402
from robo_arm_mjcf import system as SY  # noqa: E402
from robo_arm_mjcf.scenario import FAMILY_ID  # noqa: E402

XML = REPO_ROOT / "sim" / "robo_arm.xml"
PARAMS = REPO_ROOT / "cad" / "arm_parameters.csv"
OFAT = REPO_ROOT / "results" / "analysis" / "ofat_dev.csv"
OUT = REPO_ROOT / "results" / "analysis" / "interaction_dev.csv"
DOC = REPO_ROOT / "docs" / "INTERACTION_EXPERIMENT.md"
K = 2.0
FIELDS = ("pair", "family", "seed", "success", "category", "failed_criteria", "episode_wall_s")
PLAYERS = ("A-01", "A-04", "A-05", "A-13", "A-15", "camera")
KEY = ("A-01", "A-04", "A-15", "camera")                         # the four that lost 5 or more of 200 alone
PAIRS = tuple("+".join(p) for p in itertools.combinations(PLAYERS, 2))
CONTROL_PAIRS = ("A-07+A-08", "A-02+A-06", "A-12+A-14")
KEY_PAIRS = tuple("+".join(p) for p in itertools.combinations(KEY, 2))
ALL_PAIRS = PAIRS + CONTROL_PAIRS
ALL13 = {"S1": 20, "S2": 37}                                     # lost of 100 by the thirteen plant assumptions together (docs/ERROR_ANALYSIS.md)

PREDICTIONS = (
    ("P1", "Pairs among the four assumptions that lose most alone (A-01, A-04, A-15, camera) interact: in at least 3 of their 6 pairs, both families pooled (200 episodes), "
           "the pair loses more new episodes than it rescues."),
    ("P2", "Pairs among assumptions that lose nothing alone (A-07 with A-08, A-02 with A-06, A-12 with A-14) lose at most 1 episode of 200 each."),
    ("P3", "The pair with the largest excess of new over rescued episodes contains A-15 (the stiffness), because the sag it allows adds to the position errors of the others."),
    ("P4", "No pair loses as many episodes as the thirteen plant assumptions together (20 of 100 in S1 and 37 of 100 in S2): the interaction needs more than two players."),
)
PREDICTION_TEXT = "\n".join(f"{i}: {t}" for i, t in PREDICTIONS)
PREDICTION_HASH = hashlib.sha256(PREDICTION_TEXT.encode()).hexdigest()[:16]

# ------------------------------------------------------------------------------------------------------------ running

_RIG = {}

def parts(pair: str):
    p = pair.split("+")
    return tuple(a for a in p if a != "camera"), "camera" in p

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
    pair, family, seed = job
    only, camera = parts(pair)
    kwargs = dict(k = K)
    if not camera:                                            # the camera stays nominal
        kwargs.update(noise_sigma = 2.0, camera_error = C.CameraError())
    orig_draw = RD.draw
    RD.draw = lambda s, f, kk: EA.ofat_draw(only, s, f, kk, orig_draw)
    t0 = time.perf_counter()
    try:
        res = SY.run_system_episode(seed, family, r["par"], r["kin"], r["lim"], r["q0"], r["fo"], **kwargs)
    finally:
        RD.draw = orig_draw
    o = res.outcome
    return dict(pair = pair, family = family, seed = seed, success = int(res.success), category = res.category,
                failed_criteria = " ".join(o.failed) if o else "", episode_wall_s = time.perf_counter() - t0)

def run(n_seeds: int, jobs: int, out: Path = OUT, work = worker, log = print, pairs = ALL_PAIRS):
    if not 0 < n_seeds <= 1000:
        raise SystemExit("development seeds are 0 to 999")
    out.parent.mkdir(parents = True, exist_ok = True)
    have = set()
    if out.exists():
        with open(out, newline = "") as f:
            have = {(r["pair"], r["family"], int(r["seed"])) for r in csv.DictReader(f)}
    todo = [(p, fam, s) for s in range(n_seeds) for fam in ("S1", "S2") for p in pairs if (p, fam, s) not in have]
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

# ---------------------------------------------------------------------------------------------------------- analysis

def load(path: Path):
    with open(path, newline = "") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["seed"], r["success"] = int(r["seed"]), int(r["success"])
    return rows

def lost_sets(single_rows, pair_rows):
    """{(group, family): set of seeds lost}: succeeded with nothing randomised ('none' rows of the single runs), failed with the randomisation."""
    base = {(r["family"], r["seed"]) for r in single_rows if r["group"] == "none" and r["success"]}
    out = {}
    for r in single_rows:
        if r["group"] != "none":
            out.setdefault((r["group"], r["family"]), set())
            if (r["family"], r["seed"]) in base and not r["success"]:
                out[(r["group"], r["family"])].add(r["seed"])
    for r in pair_rows:
        out.setdefault((r["pair"], r["family"]), set())
        if (r["family"], r["seed"]) in base and not r["success"]:
            out[(r["pair"], r["family"])].add(r["seed"])
    return out

def compare(lost, pair: str, families = ("S1", "S2")):
    """Counts for one pair, summed over `families`: lost by each single, the union, lost by the pair, new, rescued."""
    a, b = pair.split("+")
    la = lb = lu = lp = new = resc = 0
    for fam in families:
        sa, sb, sp = lost.get((a, fam), set()), lost.get((b, fam), set()), lost.get((pair, fam), set())
        u = sa | sb
        la, lb, lu, lp = la + len(sa), lb + len(sb), lu + len(u), lp + len(sp)
        new, resc = new + len(sp - u), resc + len(u - sp)
    return dict(a = la, b = lb, union = lu, pair = lp, new = new, rescued = resc)

def sign_p(new: int, rescued: int) -> float:
    return float(binomtest(new, new + rescued, 0.5).pvalue) if new + rescued else 1.0

def p_text(p: float) -> str:
    return "< 0.001" if p < 0.001 else f"{p:.3f}"

def evaluate(lost):
    """Verdicts of the four predictions: [(id, supported, evidence text)]."""
    cmp_ = {p: compare(lost, p) for p in ALL_PAIRS}
    out = []
    n_inter = sum(1 for p in KEY_PAIRS if cmp_[p]["new"] > cmp_[p]["rescued"])
    out.append(("P1", n_inter >= 3, f"{n_inter} of {len(KEY_PAIRS)} pairs among the four have more new than rescued episodes (needed: 3)"))
    worst = max(CONTROL_PAIRS, key = lambda p: cmp_[p]["pair"])
    out.append(("P2", all(cmp_[p]["pair"] <= 1 for p in CONTROL_PAIRS),
                f"the control pairs lose " + ", ".join(f"{cmp_[p]['pair']} ({p})" for p in CONTROL_PAIRS) + f" of 200. The largest is {cmp_[worst]['pair']}"))
    best = max(PAIRS, key = lambda p: (cmp_[p]["new"] - cmp_[p]["rescued"], cmp_[p]["pair"]))
    ex = cmp_[best]["new"] - cmp_[best]["rescued"]
    out.append(("P3", "A-15" in best.split("+"), f"the largest excess of new over rescued episodes is {ex} for {best}"))
    per_fam = {fam: max(compare(lost, p, (fam,))["pair"] for p in ALL_PAIRS) for fam in ("S1", "S2")}
    out.append(("P4", all(per_fam[f] < ALL13[f] for f in ALL13),
                f"the largest loss by one pair is {per_fam['S1']} of 100 in S1 (the thirteen together lose {ALL13['S1']}) and {per_fam['S2']} of 100 in S2 ({ALL13['S2']})"))
    return out

def build(pair_path: Path = OUT, ofat_path: Path = OFAT, doc: Path = DOC):
    pair_rows, single_rows = load(pair_path), load(ofat_path)
    lost = lost_sets(single_rows, pair_rows)
    seeds = sorted({r["seed"] for r in pair_rows})
    head = ("| Pair | Lost by A alone | Lost by B alone | Lost by A or B (U) | Lost by the pair | New (not in U) | Rescued (in U) | Excess | Sign test p |",
            "|---|---|---|---|---|---|---|---|---|")
    body = []
    for p in sorted(ALL_PAIRS, key = lambda q: -(compare(lost, q)["new"] - compare(lost, q)["rescued"])):
        c = compare(lost, p)
        a, b = p.split("+")
        body.append(f"| {a} + {b}{' (control)' if p in CONTROL_PAIRS else ''} | {c['a']} | {c['b']} | {c['union']} | {c['pair']} | {c['new']} | {c['rescued']} | "
                    f"{c['new'] - c['rescued']:+d} | {p_text(sign_p(c['new'], c['rescued']))} |")
    fam_rows = ["| Pair | Lost in S1 (of 100) | Lost in S2 (of 100) |", "|---|---|---|"]
    for p in ALL_PAIRS:
        fam_rows.append(f"| {p.replace('+', ' + ')} | {compare(lost, p, ('S1',))['pair']} | {compare(lost, p, ('S2',))['pair']} |")
    verdict = ["| Prediction | Statement | Outcome | Evidence |", "|---|---|---|---|"]
    for (pid, text), (_, ok, ev) in zip(PREDICTIONS, evaluate(lost)):
        verdict.append(f"| {pid} | {text} | **{'supported' if ok else 'not supported'}** | {ev} |")
    nocam = {fam: max(compare(lost, p, (fam,))["pair"] for p in ALL_PAIRS if "camera" not in p.split("+")) for fam in ("S1", "S2")}
    allc = {fam: len(lost.get(("all", fam), set())) for fam in ("S1", "S2")}
    plant = {fam: len(lost.get(("plant", fam), set())) for fam in ("S1", "S2")}
    posthoc = (f"P4 compares every pair with the thirteen plant assumptions together, which keep the camera nominal ({plant['S1']} lost in S1, {plant['S2']} in S2 in these runs), "
               f"but five of the pairs contain the camera, which is not among the thirteen. The like-for-like comparison for a pair with the camera is all assumptions together, the camera "
               f"included ({allc['S1']} lost in S1, {allc['S2']} in S2). Among the pairs without the camera the largest loss is {nocam['S1']} of 100 in S1 and {nocam['S2']} of 100 in S2. "
               f"The verdict of P4 in the table stands as the rule was written. This paragraph is a reading after the result.")
    txt = f"""# Interaction experiment: pairs of assumptions (generated, exploratory)

*Generated by `scripts/run_interaction_experiment.py report`, do not edit by hand. Development seeds 0 to {seeds[-1]} ({len(seeds)} per cell), randomisation scale k = 2, everything else nominal.
Not a held-out result and not a prespecified comparison of the protocol. The four predictions below were written in the script before any of these episodes was run (hash of their text: `{PREDICTION_HASH}`).*

**Question.** `docs/ERROR_ANALYSIS.md` found that the thirteen plant assumptions together lose far more episodes than the sum of the single assumptions (20 and 37 of 100 against 1 and 23). Is
that an interaction of pairs or does it need many assumptions at once?

**Method.** The six assumptions or groups that lost at least one episode alone (A-01, A-04, A-05, A-13, A-15, camera) in all 15 pairs and three control pairs of assumptions that lost nothing
alone. Each pair is run on the same 100 seeds and both families as the single runs of `results/analysis/ofat_dev.csv`, with the same draws, so each episode can be compared with its two singles.
Lost = succeeded with nothing randomised, failed with the randomisation. For a pair (A, B), U is the set of seeds lost by A alone or by B alone, new = lost by the pair and not in U, rescued = in U and
not lost by the pair, excess = new minus rescued. Chance flips an episode that is close to a tolerance in either direction, so only a positive excess is read as an interaction.

## Predictions and outcomes

{chr(10).join(verdict)}

## Post-hoc reading of P4 (not a prediction)

{posthoc}

## Results

*Table 1. Pairs, S1 and S2 together (200 episodes per pair), sorted by excess. Exact two-sided sign test on new against rescued, uncorrected for the 18 pairs.*

{head[0]}
{head[1]}
{chr(10).join(body)}

*Table 2. Episodes lost by each pair, by family (100 episodes each). The thirteen plant assumptions together lose {ALL13['S1']} (S1) and {ALL13['S2']} (S2).*

{chr(10).join(fam_rows)}

## Limits

* One hundred episodes per cell and family and k = 2, beyond the range of the register, development seeds only.
* The pairs are a choice of mine: six players that lost something alone. A pair of assumptions that lose nothing alone but interact strongly is only tested by the three control pairs.
* The comparison with the union of the two single runs is one way to define "no interaction". A different baseline would change the counts.
* A positive excess shows that two assumptions together lose episodes that neither loses alone, it does not show the mechanism. The mechanism in `docs/RESULTS.md` (errors add until a tolerance is exceeded) remains a hypothesis.
"""
    doc.write_text(txt)
    print(f"wrote {doc}")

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