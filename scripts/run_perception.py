"""
Perception from the rendered overhead image and the whole system on development seeds.

    python scripts/run_perception.py                 # 150 development seeds per cell, writes docs/PERCEPTION.md and a figure
    python scripts/run_perception.py --seeds 20      # quicker

Each episode: stow pose, rendered image with sensor noise (A-10) and a wrong camera calibration (A-09), estimate of the cube pose and the
obstacle positions, planning on the estimate, execution with contacts, success criteria of PROTOCOL section 5. The randomised
perception parameters are drawn at scale k (0 = nominal: noise 2 of 255, no calibration residual). The servo parameters stay nominal.
A2 is the same episodes with the true poses instead of the image. Only development seeds (0 to 999) are used.
"""

from __future__ import annotations

import argparse
import collections
import math
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

import robo_arm_mjcf  # noqa: E402,F401  (sets up headless rendering before MuJoCo is imported)
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import camera as C  # noqa: E402
from robo_arm_mjcf import ik as IK  # noqa: E402
from robo_arm_mjcf import perception as PC  # noqa: E402
from robo_arm_mjcf import scenario as SCN  # noqa: E402
from robo_arm_mjcf import scene as SC  # noqa: E402
from robo_arm_mjcf import system as SY  # noqa: E402
from robo_arm_mjcf import trajectory as T  # noqa: E402

XML = REPO_ROOT / "sim" / "robo_arm.xml"
PARAMS = REPO_ROOT / "cad" / "arm_parameters.csv"
FIGURE = REPO_ROOT / "docs" / "figures" / "perception_example.png"
LEVELS = (0.0, 1.0, 2.0)
SENS_SEEDS = 60
SERVO_JAW_P95_MM = 3.6        # servo error along the jaw axis, 95th percentile with the feed-forward (docs/TRAJECTORIES.md, DESIGN section 13)
YAW_ALLOWED_DEG = 20.0        # F-04: the opening is sized for this yaw error

def rig():
    par = AP.read(PARAMS)
    model = mujoco.MjModel.from_xml_path(str(XML))
    return par, IK.ArmKinematics(par), T.limits_from_model(model, par), np.append(model.key_qpos[2][:5], 0.0), par["finger_travel"] * 1e-3

def run_cell(rg, family, seeds, perception, k):
    par, kin, lim, q0, fo = rg
    return [SY.run_system_episode(s, family, par, kin, lim, q0, fo, perception = perception, k = k) for s in seeds]

def stats(v):
    v = np.asarray([x for x in v if x == x], float)
    if not len(v):
        return "n/a"
    return f"{v.mean():.2f} / {np.percentile(v, 50):.2f} / {np.percentile(v, 95):.2f} / {v.max():.2f}"

def pct(k, n):
    return f"{100.0 * k / n:.1f} %" if n else "n/a"

def accuracy_table(cells):
    lines = ["| Family | k | Episodes | Detected | Perception failures | Cube position error (mm) mean / median / p95 / max | "
             "Along the jaw axis (mm), abs, same | Yaw error (deg), abs, same | Obstacle position error (mm), same | Obstacle count wrong |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for (fam, k), rs in cells:
        n = len(rs)
        det = sum(1 for r in rs if r.estimate is not None and r.estimate.ok)
        pf = sum(1 for r in rs if r.perception_failed)
        wrong = sum(1 for r in rs if r.obstacle_miscount)
        lines.append(f"| {fam} | {k:g} | {n} | {pct(det, n)} | {pf} | {stats([r.pos_error_mm for r in rs])} | "
                     f"{stats([abs(r.jaw_error_mm) for r in rs])} | {stats([abs(r.yaw_error_deg) for r in rs])} | "
                     f"{stats([r.obstacle_error_mm for r in rs]) if fam == 'S2' else 'n/a'} | {wrong} |")
    return "\n".join(lines)

def system_table(cells):
    crit = ("1", "2", "3", "4", "5", "6", "time")
    head = ("| Family | Configuration | Episodes | Successes | Perception failures | Planning failures | " +
            " | ".join(f"({c})" if c != "time" else "time" for c in crit) + " |")
    lines = [head, "|---|---|---|---|---|---|" + "---|" * len(crit)]
    for (fam, name), rs in cells:
        n = len(rs)
        ok = sum(r.success for r in rs)
        pf = sum(1 for r in rs if r.perception_failed)
        plf = sum(1 for r in rs if r.stage == "planning")
        fails = collections.Counter(f for r in rs if r.outcome for f in r.outcome.failed)
        lines.append(f"| {fam} | {name} | {n} | {ok} ({pct(ok, n)}) | {pf} | {plf} | " + " | ".join(str(fails.get(c, 0)) for c in crit) + " |")
    return "\n".join(lines)

def sensitivity(rg, seeds):
    """Cube position error for one error source at a time (S1, perception only)."""
    par, kin, lim, q0, fo = rg
    cases = [(f"image noise sigma {s:g} of 255", dict(noise_sigma = float(s), camera_error = None)) for s in (0, 2, 6, 12)]
    for name, vec in (("x", (1, 0, 0)), ("y", (0, 1, 0)), ("z", (0, 0, 1))):
        cases.append((f"camera translated 3 mm along world {name}", dict(noise_sigma = 2.0, camera_error = C.CameraError(tuple(3.0 * np.array(vec)), (0, 0, 0)))))
    for name, vec in (("x", (1, 0, 0)), ("y", (0, 1, 0)), ("z", (0, 0, 1))):
        cases.append((f"camera rotated 1 degree about world {name}", dict(noise_sigma = 2.0, camera_error = C.CameraError((0, 0, 0), tuple(math.radians(1.0) * np.array(vec))))))
    lines = ["| Error source | Cube position error (mm) mean / median / p95 / max | Yaw error (deg), abs, same |", "|---|---|---|"]
    for name, kw in cases:
        rs = [SY.run_system_episode(s, "S1", par, kin, lim, q0, fo, execute = False, **kw) for s in seeds]
        lines.append(f"| {name} | {stats([r.pos_error_mm for r in rs])} | {stats([abs(r.yaw_error_deg) for r in rs])} |")
    return "\n".join(lines)

def figure(rg, path: Path):
    """Image, masks and the fitted silhouettes of one S2 scenario, at k = 1."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    par, kin, lim, q0, fo = rg
    seed, family, k = 3, "S2", 1.0
    sc = SCN.make_scenario(seed, family)
    model = SC.build_scene(sc, True)
    data = mujoco.MjData(model)
    data.qpos[:5] = q0[:5]
    mujoco.mj_forward(model, data)
    fid = SCN.FAMILY_ID[family]
    err = C.draw_camera_error(np.random.default_rng(np.random.SeedSequence([seed, fid, SY.STREAM_CAMERA])), k)
    sigma = SY.draw_noise_sigma(np.random.default_rng(np.random.SeedSequence([seed, fid, SY.STREAM_SIGMA])), k)
    est, img = PC.perceive(model, data, np.random.default_rng(np.random.SeedSequence([seed, fid, SY.STREAM_NOISE])), sigma, err, return_image = True)
    cam_true, cam_est = C.Camera.overhead(), C.Camera.overhead().perturbed(err)
    cube_m, obst_m = PC.colour_masks(img)
    fig, ax = plt.subplots(1, 2, figsize = (11, 4.2), dpi = 150)
    ax[0].imshow(img)
    ax[0].set_title(f"Rendered image (noise sigma {sigma:.1f}), stow pose", fontsize = 9)
    mask = np.zeros(img.shape[:2] + (3,), np.uint8)
    mask[cube_m] = (230, 60, 60)
    mask[obst_m] = (60, 90, 230)
    ax[1].imshow(mask)
    ax[1].set_title("Colour masks, true (yellow) and estimated (cyan) outlines", fontsize = 9)

    def outline(poly, colour, lw):
        p = np.vstack([poly, poly[:1]])
        ax[1].plot(p[:, 0], p[:, 1], color = colour, lw = lw)
    outline(PC.cube_hull(cam_true, *sc.pick_xy, sc.yaw), "yellow", 2.6)
    outline(PC.cube_hull(cam_est, *est.cube_xy, est.cube_yaw), "cyan", 0.9)
    for o in sc.obstacles:
        outline(PC.cylinder_hull(cam_true, *o), "yellow", 2.6)
    for o in est.obstacles:
        outline(PC.cylinder_hull(cam_est, *o), "cyan", 0.9)
    u0, u1, v0, v1 = PC.roi_box(cam_true)
    for a in ax:
        a.set_xlim(u0, u1)
        a.set_ylim(v1, v0)
        a.axis("off")
    fig.suptitle(f"S2 seed {seed}, calibration residual {math.sqrt(sum(t * t for t in err.translation_mm)):.1f} mm and "
                 f"{math.degrees(math.sqrt(sum(t * t for t in err.rotation_vec_rad))):.2f} degrees", fontsize = 9)
    fig.tight_layout()
    path.parent.mkdir(parents = True, exist_ok = True)
    fig.savefig(path)
    plt.close(fig)

def report(path: Path, n: int, acc, syst, sens, rg):
    par = rg[0]
    cam = C.Camera.overhead()
    gap_open = 20.0 + 2.0 * par["finger_travel"]
    width_at_yaw = SCN.CUBE_SIDE * (math.cos(math.radians(YAW_ALLOWED_DEG)) + math.sin(math.radians(YAW_ALLOWED_DEG)))
    slack = (gap_open - width_at_yaw) / 2.0
    left = slack - SERVO_JAW_P95_MM
    px = 2.0 * SC.CAMERA_POS_MM[2] * math.tan(math.radians(SC.CAMERA_FOVY_DEG / 2.0)) / SC.CAMERA_SIZE[1]
    rows = []
    for (fam, k), rs in acc:
        jaw95 = float(np.percentile([abs(r.jaw_error_mm) for r in rs if r.jaw_error_mm == r.jaw_error_mm], 95))
        yaw_max = max(abs(r.yaw_error_deg) for r in rs if r.yaw_error_deg == r.yaw_error_deg)
        width = SCN.CUBE_SIDE * (math.cos(math.radians(yaw_max)) + math.sin(math.radians(yaw_max)))
        left_here = (gap_open - width) / 2.0 - SERVO_JAW_P95_MM
        rows.append(f"| {fam} | {k:g} | {jaw95:.2f} | {yaw_max:.2f} | {width:.1f} | {left_here:.1f} | {'within' if jaw95 <= left_here else 'over'} | "
                    f"{'within' if jaw95 <= left else 'over'} |")
    budget = "\n".join(["| Family | k | Perception error along the jaw axis, p95 (mm) | Largest yaw error (deg) | Cube width across the jaws at that yaw (mm) | "
                        "Left per side after the servo error (mm) | Verdict with the measured yaw error | Verdict with the F-04 budget of " + f"{left:.1f}" + " mm |",
                        "|---|---|---|---|---|---|---|---|"] + rows)
    txt = f"""# Perception and the whole system (generated)

*Generated by `scripts/run_perception.py`, do not edit by hand. Development seeds 0 to {n - 1} per cell (the sensitivity table uses seeds 0 to {SENS_SEEDS - 1}).
The held-out seeds are not used.*

**Sensor.** One overhead RGB camera on a fixed frame {SC.CAMERA_POS_MM[2]:g} mm above (x = {SC.CAMERA_POS_MM[0]:g}, y = {SC.CAMERA_POS_MM[1]:g}) mm, looking down, {SC.CAMERA_SIZE[0]} x {SC.CAMERA_SIZE[1]} pixels,
vertical field of view {SC.CAMERA_FOVY_DEG:g} degrees ({px:.2f} mm per pixel on the table). Image up is world +x (away from the base). The images are rendered by
MuJoCo with diffuse light. Gaussian noise of standard deviation sigma grey levels (A-10, nominal 2 of 255) is added to every channel.
The estimator projects with the camera it believes it has: the true camera moved by the calibration residual of A-09 (a translation of 0 to 3 k mm and a
rotation of 0 to 1 k degrees in random directions). Intrinsics are taken as exact. Ground truth is read only for the A2 rows and to compute errors.

**Estimator** (`src/robo_arm_mjcf/perception.py`). Colour classes (red cube, blue cylinders on a beige table), connected blobs inside the image of the work area, then a fit of
the known object models to each blob through the convex silhouette they would have in the image (cube: position and yaw, cylinder: position, two cylinders
when one explains the blob badly). The target centre is given to the system, not perceived.

**Episode.** The arm starts in the stow pose (folded over its base, outside the camera's view of the work area), the image is taken, the planner works on the
estimated scenario and the plan is executed and judged in the true scene, with the servo model and the criteria of `docs/PROTOCOL.md` section 5.

## Results

*Table 1. Accuracy of the estimate (rendered images). k scales the randomisation of A-09 and A-10, k = 0 is nominal. The jaw axis is the direction along which the
fingers close on the planned grasp.*

{accuracy_table(acc)}

*Figure 1. One S2 scenario at k = 1: the image, the colour masks and the true and estimated silhouettes.*

![Example of the estimate](figures/perception_example.png)

*Table 2. Whole system (stow start, rendered perception, collision-aware planner, servo model with nominal parameters, execution with contacts). A2 uses the true poses.*

{system_table(syst)}

*Table 3. Cube position error with one error source at a time (S1, perception only, {SENS_SEEDS} seeds).*

{sens}

## Error budget of F-04

The gripper opens to {gap_open:.1f} mm. F-04 sized the opening for a yaw error of {YAW_ALLOWED_DEG:g} degrees: a cube of {SCN.CUBE_SIDE:g} mm turned by that angle across the jaws is
{width_at_yaw:.1f} mm wide, which leaves {slack:.1f} mm each side. The servo model alone takes {SERVO_JAW_P95_MM:g} mm of that along the jaw axis (95th percentile, with the
feed-forward, `docs/TRAJECTORIES.md`), so {left:.1f} mm is left for the perception. The yaw error that the estimator makes is far smaller than {YAW_ALLOWED_DEG:g} degrees, so
the slack that is really there is larger and Table 4 gives both verdicts.

*Table 4. Position error along the jaw axis against the room left in the gripper.*

{budget}

## Limits of these numbers

* Development seeds only, nothing tuned on a held-out set. The held-out run is later.
* Simulated images only. The objects are marked with saturated colours, the light is diffuse and constant, there is no motion blur, no lens distortion, no
  specular highlight and no clutter. A real camera, a real table and a printed cube would need a measured noise level (A-10) and a measured calibration residual (A-09).
* The intrinsics are exact. The calibration residual is a rigid error of the camera pose, drawn once per episode.
* Only the cube and the obstacles are perceived. Whether the cube is in the gripper after the lift is not checked by the camera.
* The camera sees the arm in the stow pose only, no image is taken during the motion, so a cube moved by a collision is not re-detected.
"""
    path.write_text(txt)


def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type = int, default = 150)
    ap.add_argument("--out", default = str(REPO_ROOT / "docs" / "PERCEPTION.md"))
    ap.add_argument("--figure", default = str(FIGURE))
    a = ap.parse_args(argv)
    if a.seeds > 1000:
        raise SystemExit("development seeds are 0 to 999 only")
    rg = rig()
    seeds = range(a.seeds)
    acc, syst = [], []
    for fam in ("S1", "S2"):
        syst.append(((fam, "A2, true poses"), run_cell(rg, fam, seeds, "truth", 0.0)))
        for k in LEVELS:
            rs = run_cell(rg, fam, seeds, "rendered", k)
            acc.append(((fam, k), rs))
            syst.append(((fam, f"rendered, k = {k:g}"), rs))
        print(fam, "done", flush = True)
    sens = sensitivity(rg, range(min(a.seeds, SENS_SEEDS)))
    figure(rg, Path(a.figure))
    report(Path(a.out), a.seeds, acc, syst, sens, rg)
    print(f"wrote {a.out}")
    return 0

if __name__ == "__main__":
    sys.exit(main())