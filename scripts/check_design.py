"""
Check one candidate arm design against requirements F-02 and F-03 on a fresh random sample.

    python scripts/check_design.py --topology dual_shoulder --L1 140 --L2 140 --L3 100 --z0 60 --x-centre 150

The design is evaluated on --n uniformly sampled task points (default 10000, as F-02 specifies) drawn
with --seed (default 12345, different from the seed 0 used by the design sweep so the check is not run
on the sample the design was selected on). Use it again on Day 3/4 when CAD changes the dimensions.
Exit code 0 only if F-02 and F-03 both pass.
"""

import argparse
import sys
from pathlib import Path

# Scripts run as `python scripts/x.py` only see scripts/ on sys.path. The package lives in src/.
REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "src"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

from robo_arm_mjcf.kinematics import ik_planar, task_points  # noqa: E402
from robo_arm_mjcf.statics import SAFETY_FACTOR, TOPOLOGIES, ArmDesign  # noqa: E402
from robo_arm_mjcf.study import (HEIGHTS_MM, PHI_TOPDOWN, SPAN_LIMIT_DEG, YAW_SPAN_MARGIN_DEG,  # noqa: E402
                            evaluate_design, yaw_ok, yaw_span_deg)

F02_MIN_REACH_FRACTION = 0.95   # REQUIREMENTS F-02

def check(design: ArmDesign, x_centre: float, n: int, seed: int, derate: float = 0.6, volts: float = 6.0):
    xy = task_points(n, seed = seed, x_centre = x_centre)
    r = np.hypot(xy[:, 0], xy[:, 1])
    per_height = {}
    for h in HEIGHTS_MM:
        _, _, _, ok = ik_planar(r, np.full_like(r, h), PHI_TOPDOWN, design.L1, design.L2, design.L3, design.z0)
        per_height[h] = float(ok.mean())
    res = evaluate_design(design, xy, HEIGHTS_MM, volts = volts, derate = derate)
    return xy, per_height, res

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--topology", required = True, choices = TOPOLOGIES)
    for name in ("L1", "L2", "L3", "z0"):
        ap.add_argument(f"--{name}", type = float, required = True, help = f"{name} in mm")
    ap.add_argument("--x-centre", type = float, default = 150.0, help = "x of both area centres in mm")
    ap.add_argument("--n", type = int, default = 10000)
    ap.add_argument("--seed", type = int, default = 12345)
    ap.add_argument("--derate", type = float, default = 0.6)
    ap.add_argument("--volts", type = float, default = 6.0)
    a = ap.parse_args(argv)

    d = ArmDesign(a.L1, a.L2, a.L3, a.z0, a.topology)
    xy, per_h, res = check(d, a.x_centre, a.n, a.seed, a.derate, a.volts)
    f02 = min(per_h.values()) >= F02_MIN_REACH_FRACTION
    f03 = res.geometric_ok and res.torque_ok
    yaw = yaw_ok(xy)
    print(f"design: {a.topology} L1 = {a.L1:g} L2 = {a.L2:g} L3 = {a.L3:g} z0 = {a.z0:g}  x_centre = {a.x_centre:g}  "
          f"n = {a.n} seed = {a.seed}  derate = {a.derate} volts = {a.volts}")
    for h, f in per_h.items():
        print(f"  reach fraction at TCP height {h:g} mm: {f:.4f}")
    print(f"[{'PASS' if f02 else 'FAIL'}] F-02: reach >= {F02_MIN_REACH_FRACTION:.0%} at every height")
    print(f"  geometric_ok = {res.geometric_ok}  (spans deg: shoulder {res.span2_deg:.1f}, elbow {res.span3_deg:.1f}, "
          f"wrist {res.span4_deg:.1f}; fold {res.fold_max_deg:.1f}; reach ratio {res.reach_ratio_max:.3f}; "
          f"min elbow z {res.elbow_zmin_mm:.0f} mm)")
    print(f"  utilisation (incl. safety factor {SAFETY_FACTOR}): shoulder {res.util_shoulder:.3f}, "
          f"elbow {res.util_elbow:.3f}, wrist {res.util_wrist:.3f}")
    print(f"[{'PASS' if f03 else 'FAIL'}] F-03: all joints utilisation <= 1.0 (and geometry within limits)")
    print(f"[{'PASS' if yaw else 'FAIL'}] base-yaw range {yaw_span_deg(xy):.1f} deg <= "
          f"{SPAN_LIMIT_DEG - YAW_SPAN_MARGIN_DEG:g} deg (datasheet travel {SPAN_LIMIT_DEG:g} deg minus {YAW_SPAN_MARGIN_DEG:g} deg margin)")
    return 0 if (f02 and f03 and yaw) else 1

if __name__ == "__main__":
    sys.exit(main())