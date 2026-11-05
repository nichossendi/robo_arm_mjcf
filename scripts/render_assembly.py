"""
Render the reference assembly to PNG (matplotlib, no GPU needed).

    python scripts/render_assembly.py                       # writes docs/figures/assembly_*.png
    python scripts/render_assembly.py --pose far_low --yaw 0

The picture shows geometry only: purchased parts (servos, bearings) are drawn as outlines of their envelopes.
"""

import argparse
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "src"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

from robo_arm_mjcf import cad_parts as C  # noqa: E402

COLOURS = {"base": "#8a8f98", "turret": "#4c78a8", "upper_arm": "#f58518", "forearm": "#54a24b",
           "yaw_servo": "#222222", "bearing_lower": "#b279a2", "bearing_upper": "#b279a2", "shoulder_servo_L": "#222222", "shoulder_servo_R": "#222222",
           "elbow_servo": "#222222", "wrist_servo": "#222222", "roll_servo": "#222222", "gripper_servo": "#222222",
           "wrist_bracket": "#e45756", "gripper_body": "#72b7b2", "pinion": "#eeca3b", "finger_a": "#9d755d",
           "finger_b": "#9d755d"}
TOOL = ("forearm", "wrist_servo", "wrist_bracket", "roll_servo", "gripper_body", "gripper_servo", "pinion",
        "finger_a", "finger_b")

def triangles(wp):
    verts, tris = wp.val().tessellate(0.4)
    v = np.array([[p.x, p.y, p.z] for p in verts])
    return v[np.array(tris)]

def render(pose: str, yaw: float, path: Path, elev: float, azim: float, tool_only: bool = False, roll: float = 0.0):
    poses = C.check_poses()
    t2, t3 = poses[pose]
    shapes = dict(C.fixed_set())
    shapes.update(C.yaw_set(yaw, t2, t3, tool = True, roll_deg = roll))
    if tool_only:
        shapes = {k: v for k, v in shapes.items() if k in TOOL}
    fig = plt.figure(figsize = (9, 7), dpi = 170)
    ax = fig.add_subplot(111, projection = "3d")
    for name, wp in shapes.items():
        tri = triangles(wp)
        servo = "servo" in name or name.startswith("bearing")
        pc = Poly3DCollection(tri, facecolor = COLOURS[name], edgecolor = "none" if not servo else "#00000020",
                              alpha = 0.35 if servo else 0.95, linewidths = 0.2)
        ax.add_collection3d(pc)
    allv = np.vstack([triangles(w).reshape(-1, 3) for w in shapes.values()])
    mid = (allv.max(0) + allv.min(0)) / 2
    span = (allv.max(0) - allv.min(0)).max() / 2
    ax.set_xlim(mid[0] - span, mid[0] + span)
    ax.set_ylim(mid[1] - span, mid[1] + span)
    ax.set_zlim(mid[2] - span, mid[2] + span)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev = elev, azim = azim)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_zlabel("z (mm)")
    what = "Wrist and gripper" if tool_only else "Reference assembly"
    ax.set_title(f"{what}, pose {pose} (th2 {t2:.1f}, th3 {t3:.1f} deg), yaw {yaw:g} deg, roll {roll:g} deg")
    path.parent.mkdir(parents = True, exist_ok = True)
    fig.savefig(path, bbox_inches = "tight")
    plt.close(fig)

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pose", default = None)
    ap.add_argument("--yaw", type = float, default = 0.0)
    ap.add_argument("--out", default = str(REPO_ROOT / "docs" / "figures"))
    a = ap.parse_args(argv)
    out = Path(a.out)
    if a.pose:
        render(a.pose, a.yaw, out / f"assembly_{a.pose}.png", 22, -60)
    else:
        render("far_low", 0.0, out / "assembly_far_low.png", 22, -60)
        render("near_high", 0.0, out / "assembly_near_high.png", 22, -60)
        render("far_low", 0.0, out / "assembly_far_low_side.png", 0, -90)
        render("far_low", 0.0, out / "assembly_tool.png", 18, -35, tool_only = True, roll = 30.0)
    print("wrote figures in", out)
    return 0

if __name__ == "__main__":
    sys.exit(main())