"""
Reachability of the task areas and tracking error of pick-and-place trajectories through the servo model.

    python scripts/run_trajectories.py                 # 100 development seeds, writes docs/TRAJECTORIES.md
    python scripts/run_trajectories.py --seeds 20      # quicker

Seeds are development seeds (0 to 999, `docs/PROTOCOL.md` section 3), the held-out seeds are never used here. The scenario is a
plain draw (object position uniform in the pick area, yaw uniform in [0, 90) degrees, target uniform in the place area, the
object keeps its yaw), not the protocol's scenario function. No cube is simulated: the gripper closes on nothing.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import ik as IK  # noqa: E402
from robo_arm_mjcf import kinematics as K  # noqa: E402
from robo_arm_mjcf import servo_model as SM  # noqa: E402
from robo_arm_mjcf import trajectory as T  # noqa: E402

MODES = {"servo model": dict(off = (), gravity_ff = False),
         "servo model with gravity feed-forward": dict(off = (), gravity_ff = True),
         "ideal position actuators": dict(off=SM.IDEAL, gravity_ff = False)}
F04_LATERAL_MM = 4.0       # REQUIREMENTS F-04: lateral error each side the gripper opening allows
F07_FINGERTIP_MM = 5.0     # fingertip height above the table at the grasp pose (F-07 reference model), minimum allowed 3.0
F07_MIN_MM = 3.0
EPISODE_LIMIT_S = 30.0

def scenario(seed: int):
    rng = np.random.default_rng(seed)
    pick = np.array(K.PICK_CENTRE) + rng.uniform(-K.AREA_SIZE / 2, K.AREA_SIZE / 2, 2)
    place = np.array(K.PLACE_CENTRE) + rng.uniform(-K.AREA_SIZE / 2, K.AREA_SIZE / 2, 2)
    yaw = rng.uniform(0.0, math.pi / 2)
    return pick, yaw, place

def reachability(kin: IK.ArmKinematics, n: int = 10000, seed: int = 12345):
    xy = K.task_points(n, seed = seed)
    out = {}
    for z in (T.GRASP_Z, T.APPROACH_Z):
        xyz = np.column_stack([xy, np.full(len(xy), z)])
        rng = np.random.default_rng(seed)
        _, reach, within = kin.solve_many(xyz, rng.uniform(0, math.pi / 2, len(xy)))
        out[z] = (float(reach.mean()), float(within.mean()), len(xy))
    return out

def grasp_errors(plan: T.Plan, log: T.Log, kin: IK.ArmKinematics, yaw: float, which: str):
    """
    Tool-point error (mm) at the last frame before closing (pick) or opening (place): horizontal, vertical,
    along the jaw axis (lateral to the fingers) and along the approach direction.
    """
    a, b = plan.segment("settle_pick_lo" if which == "pick" else "settle_place_lo")
    e = log.tcp[b] - log.tcp_plan[b]
    jaw = kin.jaw_axis_yaw(plan.q[b])
    along_jaw = e[0] * math.cos(jaw) + e[1] * math.sin(jaw)
    h = math.hypot(e[0], e[1])
    return h, e[2], along_jaw, math.sqrt(max(h * h - along_jaw ** 2, 0.0))

def sat_sensitivity(par, kin, lim, q_home, finger_open, seeds: int, values = (2.5, 7.5, 15.0)):
    """Grasp errors when the true position-loop saturation error (A-15) differs from the 7.5 degrees the feed-forward assumes."""
    import tempfile
    import csv as _csv
    from robo_arm_mjcf import mjcf_build as MB
    nominal = mujoco.MjModel.from_xml_path(str(REPO_ROOT / "sim" / "robo_arm.xml"))
    kp_believed = nominal.actuator_gainprm[:, 0].copy()
    rows = MB.read_table(REPO_ROOT / "cad" / "arm_parameters.csv")
    out = {}
    tmp_xml = REPO_ROOT / "sim" / "_sat_sensitivity.xml"
    try:
        for sat in values:
            with tempfile.TemporaryDirectory() as td:
                for r in rows:
                    if r["name"] == "servo_sat_error":
                        r["value"] = str(sat)
                csv_path = Path(td) / "p.csv"
                with open(csv_path, "w", newline = "", encoding = "utf-8") as fh:
                    w = _csv.DictWriter(fh, fieldnames = list(rows[0]))
                    w.writeheader()
                    w.writerows(rows)
                tmp_xml.write_text(MB.build_xml(REPO_ROOT / "cad" / "mass_properties.csv",
                                                REPO_ROOT / "cad" / "mass_properties_parts.csv", csv_path), encoding = "utf-8")
                model = mujoco.MjModel.from_xml_path(str(tmp_xml))
            res = {"plain": [], "ff": []}
            for seed in range(seeds):
                pick, yaw, place = scenario(seed)
                plan = T.plan_pick_place(kin, lim, q_home, finger_open, pick, yaw, place, yaw)
                for key, kw in (("plain", dict(gravity_ff = False)), ("ff", dict(gravity_ff = True, ff_kp = kp_believed))):
                    log = T.execute(model, par, plan, **kw)
                    h, z, jaw, ap = grasp_errors(plan, log, kin, yaw, "pick")
                    res[key].append((h, z, abs(jaw)))
            out[sat] = {k: np.array(v) for k, v in res.items()}
    finally:
        if tmp_xml.exists():
            tmp_xml.unlink()
    return out

def pct(x, p):
    return float(np.percentile(x, p))

def run(seeds: int):
    par = AP.read(REPO_ROOT / "cad" / "arm_parameters.csv")
    model = mujoco.MjModel.from_xml_path(str(REPO_ROOT / "sim" / "robo_arm.xml"))
    kin = IK.ArmKinematics(par)
    lim = T.limits_from_model(model, par)
    q_home = np.append(model.key_qpos[0][:5], 0.0)
    finger_open = par["finger_travel"] * 1e-3
    reach = reachability(kin)
    stats = {m: {k: [] for k in ("pick_h", "pick_z", "pick_jaw", "pick_ap", "place_h", "place_z", "place_jaw", "place_ap",
                                  "motion_max", "sat", "dur")} for m in MODES}
    for seed in range(seeds):
        pick, yaw, place = scenario(seed)
        plan = T.plan_pick_place(kin, lim, q_home, finger_open, pick, yaw, place, yaw)
        for mode, kw in MODES.items():
            log = T.execute(model, par, plan, **kw)
            s = stats[mode]
            for which in ("pick", "place"):
                h, z, jaw, ap = grasp_errors(plan, log, kin, yaw, which)
                s[f"{which}_h"].append(h)
                s[f"{which}_z"].append(z)
                s[f"{which}_jaw"].append(abs(jaw))
                s[f"{which}_ap"].append(ap)
            e = np.linalg.norm(T.tracking_error(log), axis = 1)
            s["motion_max"].append(float(e.max()))
            s["sat"].append(float(log.saturated[:, :5].mean()))
            s["dur"].append(len(plan.q) * T.FRAME)
    sens = sat_sensitivity(par, kin, lim, q_home, finger_open, min(seeds, 20))
    return par, lim, reach, stats, plan, sens

def report(par, lim, reach, stats, plan, sens, seeds, out: Path):
    L = []
    add = L.append
    add("# TRAJECTORIES")
    add("")
    add("Generated by `scripts/run_trajectories.py`. Do not edit by hand. Everything below is simulation: the servo model's "
        "parameters are assumptions (A-01 to A-15 of `docs/PROTOCOL.md`), no cube is simulated and the scenarios are plain draws "
        f"from development seeds 0 to {seeds - 1}, not the protocol's scenario function.")
    add("")
    add("## Reachability (F-02)")
    add("")
    add("The 10,000 uniformly sampled points of the pick and place areas (seed 12345) plus the 5 x 5 grids, tool pointing down, "
        "random object yaw, solved by `ik.ArmKinematics` and checked against the 110 degree window of each joint.")
    add("")
    add("| tool height mm | points | reachable | reachable within the joint windows |")
    add("|---|---|---|---|")
    for z, (r, w, n) in reach.items():
        add(f"| {z:g} | {n} | {100 * r:.2f}% | {100 * w:.2f}% |")
    add("")
    add("## Limits used")
    add("")
    add(f"Speed is {T.SPEED_FRACTION:g} of each servo's no-load speed and acceleration is the one that {T.ACCEL_TORQUE_FRACTION:g} of the usable torque gives at the highest inertia of three task poses.")
    add("")
    add("| channel | speed limit | acceleration limit |")
    add("|---|---|---|")
    for i, name in enumerate(IK.JOINT_NAMES):
        add(f"| {name} | {math.degrees(lim.vmax[i]):.0f} deg/s | {math.degrees(lim.amax[i]):.0f} deg/s2 |")
    add(f"| gripper (finger A) | {lim.vmax[5] * 1e3:.1f} mm/s | {lim.amax[5] * 1e3:.0f} mm/s2 |")
    add("")
    add("## Plan")
    add("")
    add("| segment | duration s (last scenario) |")
    add("|---|---|")
    for n, a, b in plan.segments:
        add(f"| {n} | {(b - a + 1) * T.FRAME:.2f} |")
    d = stats["servo model"]["dur"]
    add("")
    add(f"Whole plan: {min(d):.1f} to {max(d):.1f} s over the {seeds} scenarios, against the {EPISODE_LIMIT_S:g} s episode limit. "
        "It contains no perception, no replanning and no grasp retry.")
    add("")
    add("## Error of the tool point at the grasp pose")
    add("")
    add("The error is the actual tool point minus the planned one in the last frame before the gripper closes (pick) or opens "
        "(place), after a 0.3 s settle. *Jaw* is the component along the jaw axis, the one that the gripper opening of F-04 has to absorb "
        f"({F04_LATERAL_MM:g} mm each side with the perception error still to come). *Vertical* is negative when the tool is too low.")
    add("")
    add("| mode | where | horizontal median / 95th / max mm | jaw axis 95th / max mm | vertical median / 5th / min mm |")
    add("|---|---|---|---|---|")
    for mode, s in stats.items():
        for which in ("pick", "place"):
            h, jaw, z = s[f"{which}_h"], s[f"{which}_jaw"], s[f"{which}_z"]
            add(f"| {mode} | {which} | {pct(h, 50):.1f} / {pct(h, 95):.1f} / {max(h):.1f} | {pct(jaw, 95):.1f} / {max(jaw):.1f} | "
                f"{pct(z, 50):+.1f} / {pct(z, 5):+.1f} / {min(z):+.1f} |")
    add("")
    drop = F07_FINGERTIP_MM - F07_MIN_MM
    add(f"F-07 allows the tool to be {drop:g} mm lower than planned before the fingertips come within {F07_MIN_MM:g} mm of the table.")
    add("")
    add("| mode | grasps lower than that | grasps with the jaw error above 4 mm |")
    add("|---|---|---|")
    for mode, s in stats.items():
        z = np.array(s["pick_z"] + s["place_z"])
        jaw = np.array(s["pick_jaw"] + s["place_jaw"])
        add(f"| {mode} | {100 * np.mean(z < -drop):.1f}% of {len(z)} | {100 * np.mean(jaw > F04_LATERAL_MM):.1f}% |")
    add("")
    add("## Sensitivity to the position-loop stiffness (A-15)")
    add("")
    add("The sag under gravity is the torque divided by the servo's stiffness, which the model sets by A-15, the angle error at which "
        "a servo reaches its usable torque (7.5 degrees nominal, 2.5 to 15 in the register). Pick grasps of the first 20 scenarios with the "
        "true A-15 changed. The feed-forward always assumes 7.5 degrees, as it would if the stiffness had not been measured.")
    add("")
    add("| true A-15 degrees | no feed-forward: vertical median mm | no feed-forward: horizontal median mm | feed-forward (assumes 7.5): vertical median mm | feed-forward: horizontal median mm | feed-forward: jaw 95th mm |")
    add("|---|---|---|---|---|---|")
    for sat, r in sens.items():
        p_, f_ = r["plain"], r["ff"]
        add(f"| {sat:g} | {np.median(p_[:, 1]):+.1f} | {np.median(p_[:, 0]):.1f} | {np.median(f_[:, 1]):+.1f} | {np.median(f_[:, 0]):.1f} | {np.percentile(f_[:, 2], 95):.1f} |")
    add("")
    add("## During the motion")
    add("")
    add("| mode | largest tool-point lag behind the plan, median / max mm | fraction of frames with a servo at its force limit |")
    add("|---|---|---|")
    for mode, s in stats.items():
        add(f"| {mode} | {pct(s['motion_max'], 50):.0f} / {max(s['motion_max']):.0f} | {100 * np.mean(s['sat']):.2f}% |")
    add("")
    add("The lag is mostly the tool speed (up to about 0.7 m/s in the transfers) times the delays (frame wait, latency, position-loop lag). It matters only if something is in the way, "
        "because the error at the grasp pose is measured after the settle.")
    out.write_text("\n".join(L) + "\n", encoding = "utf-8")

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type = int, default = 100)
    ap.add_argument("--out", default = str(REPO_ROOT / "docs" / "TRAJECTORIES.md"))
    a = ap.parse_args(argv)
    if a.seeds > 1000:
        raise SystemExit("development seeds are 0 to 999 only")
    par, lim, reach, stats, plan, sens = run(a.seeds)
    report(par, lim, reach, stats, plan, sens, a.seeds, Path(a.out))
    print(f"wrote {a.out}")
    return 0

if __name__ == "__main__":
    sys.exit(main())