"""
Collision-aware planning and its execution with contacts, over development seeds.

    python scripts/run_planning.py                 # 150 development seeds per configuration, writes docs/PLANNING.md
    python scripts/run_planning.py --seeds 20      # quicker

Scenarios come from `scenario.make_scenario` (families S1 and S2 of `docs/PROTOCOL.md`). Only development seeds (0 to 999) are used,
the held-out seeds are never touched. Every plan is executed through the servo model (with gravity feed-forward) in the physics
scene with a free cube held by friction and free obstacles and judged with the success criteria of PROTOCOL section 5.

Configurations: the planner on S1 and on S2, the planner on S2 with other obstacle clearances (sensitivity) and A3, the straight
joint-space transfer without collision checking, on S2.
"""

from __future__ import annotations

import argparse
import collections
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import episode as E  # noqa: E402
from robo_arm_mjcf import ik as IK  # noqa: E402
from robo_arm_mjcf import planner as P  # noqa: E402
from robo_arm_mjcf import scenario as SCN  # noqa: E402
from robo_arm_mjcf import scene as SC  # noqa: E402
from robo_arm_mjcf import trajectory as T  # noqa: E402

XML = REPO_ROOT / "sim" / "robo_arm.xml"
PARAMS = REPO_ROOT / "cad" / "arm_parameters.csv"
CRITERIA = {"1": "position within 15 mm", "2": "upright within 10 deg", "3": "at rest", "4": "on the table",
            "5": "no arm collision", "6": "no obstacle moved over 5 mm", "time": "within 30 s"}
SENSITIVITY_CLEARANCES = (0.0, 4.0, 8.0, P.CLEARANCE_MM, 16.0)
SENSITIVITY_SEEDS = 100

def rig():
    par = AP.read(PARAMS)
    model = mujoco.MjModel.from_xml_path(str(XML))
    kin = IK.ArmKinematics(par)
    lim = T.limits_from_model(model, par)
    return par, kin, lim, np.append(model.key_qpos[2][:5], 0.0), par["finger_travel"] * 1e-3

def run_config(par, kin, lim, q_ready, fo, family: str, seeds, clearance = P.CLEARANCE_MM, collision_free = True):
    """Plan and execute each seed, returns a dict of statistics."""
    out = dict(n = 0, plan_fail = collections.Counter(), ok = 0, fails = collections.Counter(), collisions = collections.Counter(),
               plan_s = [], cycle = [], err = [], lag = [], obstacle = [], grasped = 0, executed = 0, failed_seeds = [])
    for seed in seeds:
        sc = SCN.make_scenario(seed, family)
        out["n"] += 1
        t0 = time.perf_counter()
        try:
            plan = P.plan_episode(kin, lim, sc, q_ready, fo, clearance_mm = clearance, collision_free = collision_free)
        except P.PlanningFailure as e:
            out["plan_fail"][e.reason.split(":")[0]] += 1
            out["failed_seeds"].append(seed)
            continue
        out["plan_s"].append(time.perf_counter() - t0)
        o = E.run_episode(sc, plan, SC.build_scene(sc, True), par)
        out["executed"] += 1
        out["ok"] += int(o.success)
        out["grasped"] += int(o.grasped)
        for f in o.failed:
            out["fails"][f] += 1
        for k in o.collisions:
            out["collisions"][k] += 1
        out["cycle"].append(o.cycle_time_s)
        out["err"].append(o.place_error_mm)
        out["lag"].append(o.max_lag_mm)
        out["obstacle"].append(o.obstacle_move_mm)
        if not o.success:
            out["failed_seeds"].append(seed)
    return out

def direct_transfer_fraction(kin, lim, q_ready, fo, family: str, seeds):
    """Share of scenarios whose straight joint-space transfer is collision-free (so the search had nothing to do)."""
    hits = 0
    for seed in seeds:
        sc = SCN.make_scenario(seed, family)
        chk = P.CollisionChecker(sc)
        chk.set_carrying(True)
        a = kin.solve(np.array([sc.pick_xy[0], sc.pick_xy[1], T.APPROACH_Z]), sc.yaw).q
        b = kin.solve(np.array([sc.place_xy[0], sc.place_xy[1], T.APPROACH_Z]), sc.yaw).q
        hits += int(chk.edge_free(a, b, (0.005,)))
    return hits / len(seeds)

def pct(k, n):
    return f"{100.0 * k / n:.1f} %" if n else "n/a"

def row(name, r):
    n = r["n"]
    pf = sum(r["plan_fail"].values())
    mean = lambda v: f"{np.mean(v):.1f}" if len(v) else "n/a"
    mx = lambda v: f"{np.max(v):.1f}" if len(v) else "n/a"
    return (f"| {name} | {n} | {pf} | {r['ok']} ({pct(r['ok'], n)}) | {pct(r['grasped'], r['executed'])} | "
            f"{mean(r['err'])} / {mx(r['err'])} | {mean(r['cycle'])} | {mean(r['lag'])} / {mx(r['lag'])} | "
            f"{1e3 * np.mean(r['plan_s']):.0f} / {1e3 * np.max(r['plan_s']):.0f} |" if r["plan_s"] else
            f"| {name} | {n} | {pf} | 0 | n/a | n/a | n/a | n/a | n/a |")

def failure_table(configs):
    keys = list(CRITERIA)
    lines = ["| Configuration | " + " | ".join(f"({k})" if k != "time" else "time" for k in keys) + " | arm-obstacle | pad-obstacle | arm-table |",
             "|---|" + "---|" * (len(keys) + 3)]
    for name, r in configs:
        cells = [str(r["fails"].get(k, 0)) for k in keys]
        cells += [str(r["collisions"].get(k, 0)) for k in ("arm-obstacle", "pad-obstacle", "arm-table")]
        lines.append(f"| {name} | " + " | ".join(cells) + " |")
    return "\n".join(lines)

def report(path: Path, n: int, main_cfg, sens, direct, par, lim):
    cols = ("| Configuration | Scenarios | Planning failures | Successes | Lifted by the pads | Place error mean / max (mm) | "
            "Cycle time mean (s) | Tracking lag mean / max of the maxima (mm) | Planning time mean / max (ms) |\n"
            "|---|---|---|---|---|---|---|---|---|")
    main_rows = "\n".join(row(name, r) for name, r in main_cfg)
    sens_rows = "\n".join(row(f"S2, clearance {c:g} mm", r) for c, r in sens)
    txt = f"""# Collision-aware planning (generated)

*Generated by `scripts/run_planning.py`, do not edit by hand. Development seeds 0 to {n - 1} per configuration (the sensitivity runs use
seeds 0 to {SENSITIVITY_SEEDS - 1}). The held-out seeds are not used.*

**Setting.** Scenarios come from `scenario.make_scenario`. S1 draws the object and target uniformly in their 80 mm areas with a
random yaw. S2 adds two cylindrical obstacles (radius 15 mm, height 100 mm, 71 g) in the corridor between them. Each plan is
executed through the servo model with gravity feed-forward in a physics scene with a free cube (20 g) held by friction between the
pads and free obstacles. The criteria are those of `docs/PROTOCOL.md` section 5, judged 1.0 s after the gripper has opened at the target.

**Planner.** RRT-Connect in the five joint angles inside the joint windows, 8 degree steps, edges checked every 2 degrees at three
finger openings (closed, half, open) or at the carried-cube width, random shortcutting, obstacle clearance {P.CLEARANCE_MM:g} mm, table
clearance {P.TABLE_CLEARANCE_MM:g} mm, cube clearance {P.CUBE_CLEARANCE_MM:g} mm. The cube is an obstacle until it is grasped and part of
the arm (a box on the gripper) afterwards. Each leg is executed rest to rest, so the executed path is the checked path in joint space.

## Results

*Table 1. Episodes executed with contacts (development seeds). The lag is the largest distance between the planned and the actual tool point in an episode.*

{cols}
{main_rows}

*Table 2. Failed criteria and collision categories (counts of episodes, an episode can fail several criteria). The criteria are
(1) position within 15 mm, (2) upright within 10 degrees, (3) at rest, (4) on the table, (5) no arm collision, (6) no obstacle moved over 5 mm.*

{failure_table(main_cfg)}

**Share of S2 scenarios whose straight transfer is already collision-free:** {pct(direct[0], direct[1])} (these need no search, the rest do).

## Clearance sensitivity

*Table 3. Planner on S2 with other obstacle clearances ({SENSITIVITY_SEEDS} seeds). The tracking lag of the servo model reaches tens of
millimetres during fast legs, so a plan checked with too small a clearance can touch an obstacle while the plan itself is collision free.*

{cols}
{sens_rows}

{failure_table([(f"S2, clearance {c:g} mm", r) for c, r in sens])}

## Limits of these numbers

* Development seeds only. The obstacle clearance was chosen with these seeds (Table 3), so Table 1 is not an independent estimate, the
  held-out evaluation is. The tracking lag is largest in S2 (the transfer legs are long), up to the value in Table 1.
* Obstacle mass (71 g), friction (0.6) and the stow start pose (`mjcf_build.STOW_DEG`) are assumptions recorded in `docs/DESIGN.md`.
* The base and the finger meshes are not in the collision geometry (the base stands on the table by design, the finger pads stand in for the
  fingers). Convex hulls fill hollows, which makes the check conservative. Collisions of the arm with itself are not checked.
* The cube position and yaw are the scenario's true values (no perception yet).
* Contact parameters of the cube and pads are MuJoCo defaults with friction 0.6 and 0.8: the grasp success depends on them.
"""
    path.write_text(txt)

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type = int, default = 150)
    ap.add_argument("--out", default = str(REPO_ROOT / "docs" / "PLANNING.md"))
    a = ap.parse_args(argv)
    if a.seeds > 1000:
        raise SystemExit("development seeds are 0 to 999 only")
    par, kin, lim, q_ready, fo = rig()
    seeds = range(a.seeds)
    sens_seeds = range(min(a.seeds, SENSITIVITY_SEEDS))
    main_cfg = [("S1, planner", run_config(par, kin, lim, q_ready, fo, "S1", seeds)),
                ("S2, planner", run_config(par, kin, lim, q_ready, fo, "S2", seeds)),
                ("S2, A3 straight transfer", run_config(par, kin, lim, q_ready, fo, "S2", seeds, collision_free = False))]
    sens = [(c, main_cfg[1][1] if (c == P.CLEARANCE_MM and len(sens_seeds) == len(seeds))
             else run_config(par, kin, lim, q_ready, fo, "S2", sens_seeds, clearance = c)) for c in SENSITIVITY_CLEARANCES]
    direct = (int(round(direct_transfer_fraction(kin, lim, q_ready, fo, "S2", seeds) * len(seeds))), len(seeds))
    report(Path(a.out), a.seeds, main_cfg, sens, direct, par, lim)
    print(f"wrote {a.out}")
    return 0

if __name__ == "__main__":
    sys.exit(main())