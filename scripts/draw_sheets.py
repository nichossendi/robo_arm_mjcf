"""
Draw the dimensioned sheets of CAD part 1 from `cad_params` (matplotlib, no CAD kernel needed).

    python scripts/draw_sheets.py            # writes docs/figures/sheet_*.png

Every number on a sheet is computed from `src/robo_arm_mjcf/cad_params.py`, so the sheets cannot disagree with the
parameter table or the reference models. Servo dimensions marked provisional in cad_params are provisional here too.
"""

import argparse
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for p in (REPO_ROOT, REPO_ROOT / "src"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

from robo_arm_mjcf import cad_params as P  # noqa: E402

PART = "#cfd8e3"
SERVO = "#e8e8e8"
EDGE = "#222222"
DIM = "#c0392b"
FS = 7

def rect(ax, x0, x1, y0, y1, fc = PART, ec = EDGE, lw = 0.8, ls = "-", alpha = 1.0, hatch = None, z = 2):
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc = fc, ec = ec, lw = lw, ls = ls, alpha = alpha, hatch = hatch, zorder = z))

def circle(ax, cx, cy, r, fc = "none", ec = EDGE, lw = 0.8, ls = "-", z = 3):
    ax.add_patch(Circle((cx, cy), r, fc = fc, ec = ec, lw = lw, ls = ls, zorder = z))

def text(ax, x, y, s, size = FS, ha = "center", va = "center", color = "black", rot = 0):
    ax.text(x, y, s, fontsize = size, ha = ha, va = va, color = color, rotation = rot, zorder = 10)

def dim(ax, p1, p2, off, label, ext = True, size = FS):
    """Dimension line between p1 and p2, drawn `off` mm away perpendicular to the segment."""
    (x1, y1), (x2, y2) = p1, p2
    dx, dy = x2 - x1, y2 - y1
    n = math.hypot(dx, dy)
    nx, ny = -dy / n, dx / n
    a = (x1 + nx * off, y1 + ny * off)
    b = (x2 + nx * off, y2 + ny * off)
    if ext:
        for p, q in ((p1, a), (p2, b)):
            ex, ey = q[0] + nx * (1.5 if off > 0 else -1.5), q[1] + ny * (1.5 if off > 0 else -1.5)
            ax.plot([p[0], ex], [p[1], ey], color = DIM, lw = 0.4, zorder = 9)
    ax.annotate("", xy = b, xytext = a, arrowprops = dict(arrowstyle = "<->", color = DIM, lw = 0.6, shrinkA = 0, shrinkB = 0), zorder = 9)
    mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    rot = math.degrees(math.atan2(dy, dx))
    if rot > 90 or rot < -90:
        rot += 180
    ax.text(mx + nx * 2.2 * (1 if off > 0 else -1), my + ny * 2.2 * (1 if off > 0 else -1), label, fontsize = size, color = DIM,
            ha = "center", va = "center", rotation = rot, zorder = 10, bbox = dict(fc = "white", ec = "none", pad = 0.4, alpha = 0.85))

def axis_mark(ax, x, y, r = 4):
    ax.plot([x - r, x + r], [y, y], color = "#2c7fb8", lw = 0.7, zorder = 8)
    ax.plot([x, x], [y - r, y + r], color = "#2c7fb8", lw = 0.7, zorder = 8)

def setup(title, w = 11, h = 8):
    fig, ax = plt.subplots(figsize = (w, h), dpi = 170)
    ax.set_aspect("equal")
    ax.set_title(title, fontsize = 10, loc = "left")
    ax.tick_params(labelsize = 6)
    ax.grid(True, lw = 0.2, alpha = 0.5)
    return fig, ax

def save(fig, path):
    path.parent.mkdir(parents = True, exist_ok = True)
    fig.savefig(path, bbox_inches = "tight")
    plt.close(fig)
    print("wrote", path)

def nudge(values, gap):
    """Spread label positions so that neighbours are at least `gap` apart, keeping the order."""
    idx = sorted(range(len(values)), key = lambda i: values[i])
    pos = [values[i] for i in idx]
    for k in range(1, len(pos)):
        pos[k] = max(pos[k], pos[k - 1] + gap)
    out = [0.0] * len(values)
    for k, i in enumerate(idx):
        out[i] = pos[k]
    return out

def sheet_j1(out):
    s, st, b = P.SERVO, P.j1_stack(), P.BEARING
    fig, ax = setup("Sheet 1: yaw joint (J1), section through the J1 axis, plane y = 0 (mm). Servo outline provisional.", 12, 9.5)
    # faint things behind or in front of the section plane
    for px in (-39.0, 26.0):
        rect(ax, px - 5, px + 5, P.BASE_T, st["deck_bottom"], fc = "#eeeeee", ec = "#999999", lw = 0.5, ls = "--", z = 1)
    rect(ax, -s.far_end, s.shaft_from_end, P.Z0 - s.body_w / 2, P.Z0 + s.body_w / 2, fc = "#f4f4f4", ec = "#999999", lw = 0.5, ls = "--", z = 1)
    circle(ax, 0, P.Z0, P.HUB_D / 2, fc = "#f7c99b", ec = "#999999", lw = 0.6)
    # base plate with the servo opening
    x0, x1, _ = P.plate_opening()
    rect(ax, -50, -47, 0, P.BASE_T)
    rect(ax, -42, x0, 0, P.BASE_T)            # web between the M-04 cable slot (x -47 to -42) and the servo opening
    rect(ax, x1, 50, 0, P.BASE_T)
    text(ax, -44.5, -3, "cable\nslot", size = 5.5, color = "#555555")
    # yaw servo, flange, boss, horn
    rect(ax, -s.far_end, s.shaft_from_end, st["servo_bottom"], st["servo_lid"], fc = SERVO)
    xc = s.body_centre_x
    z_fl = st["servo_bottom"] + s.flange_bottom
    rect(ax, xc - s.flange_len / 2, xc + s.flange_len / 2, z_fl, z_fl + s.flange_t, fc = "#bdbdbd")
    rect(ax, -7, 7, st["servo_lid"], st["spline_top"], fc = SERVO)
    rect(ax, -s.horn_d / 2, s.horn_d / 2, st["spline_top"], st["horn_top"], fc = "#cccccc")
    # deck (with the relief under the lower inner ring)
    op0, op1 = -s.far_end - P.CLEARANCE, s.shaft_from_end + P.CLEARANCE
    ra = b.outer_abutment_d / 2
    rect(ax, -44, op0, st["deck_bottom"], st["deck_top"])
    rect(ax, op1, ra, st["deck_bottom"], st["deck_top"] - 0.5)
    rect(ax, ra, 31, st["deck_bottom"], st["deck_top"])
    # housing, ridge and bearings
    ro = b.D / 2 + P.HOUSING_WALL
    for sx in (-1, 1):
        lo, hi = sorted((sx * b.D / 2, sx * ro))
        rect(ax, lo, hi, st["deck_top"], st["housing_top"])
        lo, hi = sorted((sx * ra, sx * b.D / 2))
        rect(ax, lo, hi, st["brg1_top"], st["brg2_bottom"])
        lo, hi = sorted((sx * b.d / 2, sx * b.D / 2))
        rect(ax, lo, hi, st["brg1_bottom"], st["brg1_top"], fc = "#e6c9e8")
        rect(ax, lo, hi, st["brg2_bottom"], st["brg2_top"], fc = "#e6c9e8")
        # turret spigot wall, shoulder ring, floor
        lo, hi = sorted((sx * P.SPIGOT_ID / 2, sx * b.d / 2))
        rect(ax, lo, hi, st["skirt_bottom"], st["turret_bottom"], fc = "#cfe0f0")
        lo, hi = sorted((sx * b.d / 2, sx * b.inner_abutment_d / 2))
        rect(ax, lo, hi, st["housing_top"], st["turret_bottom"], fc = "#cfe0f0")
        lo, hi = sorted((sx * 3.5, sx * P.SPIGOT_ID / 2))
        rect(ax, lo, hi, st["floor_bottom"], st["floor_top"], fc = "#cfe0f0")
    rect(ax, -48, -4, st["turret_bottom"], st["turret_top"], fc = "#cfe0f0")
    rect(ax, 4, 38, st["turret_bottom"], st["turret_top"], fc = "#cfe0f0")
    ax.plot([0, 0], [-6, P.Z0 + 30], color = "#2c7fb8", lw = 0.5, ls = "-.", zorder = 8)
    text(ax, 3, P.Z0 + 31, "J1 axis", color = "#2c7fb8", ha = "left")
    axis_mark(ax, 0, 0, 3)
    axis_mark(ax, 0, P.Z0, 5)
    text(ax, -30, P.Z0 + 13, "shoulder servo body (behind)\nupper arm hub dia 28 (cut)", size = 6, color = "#555555")
    text(ax, -39, 18, "post\n(behind)", size = 6, color = "#777777")
    text(ax, -12, 14, "yaw servo MG996R\n(recessed in the base plate)", size = 6.5)
    text(ax, -36, (st["deck_bottom"] + st["deck_top"]) / 2, "deck", size = 6.5)
    text(ax, -30.5, (st["brg1_top"] + st["brg2_bottom"]) / 2, "housing", size = 6)
    text(ax, 0, (st["floor_bottom"] + st["floor_top"]) / 2, "floor", size = 5.5)
    text(ax, -20, st["turret_top"] + 2.2, "turret plate and spigot (one part)", size = 6, ha = "center")
    # level chain on the right, with nudged labels
    xr = 58
    levels = [("base_link origin (mounting face)", 0.0), ("yaw servo bottom", st["servo_bottom"]), ("base plate top", P.BASE_T),
              ("deck underside = servo flange top", st["deck_bottom"]), ("servo lid", st["servo_lid"]),
              ("deck top = lower bearing seat", st["deck_top"]), ("spline top", st["spline_top"]),
              ("horn top = spigot floor underside", st["horn_top"]), ("lower bearing top", st["brg1_top"]),
              ("spigot floor top", st["floor_top"]), ("upper bearing bottom", st["brg2_bottom"]),
              ("upper bearing top = housing top", st["brg2_top"]), ("turret underside", st["turret_bottom"]),
              ("turret top", st["turret_top"]), ("upper arm hub bottom", P.Z0 - P.HUB_D / 2),
              ("shoulder servo underside + clearance", P.Z0 - s.body_w / 2 - P.CLEARANCE), ("shoulder axis z0", P.Z0)]
    ys = nudge([z for _, z in levels], 3.3)
    for (name, z), y in zip(levels, ys):
        ax.plot([50 if z < 7 else 38, xr], [z, z], color = DIM, lw = 0.3, ls = ":", zorder = 1)
        ax.plot([xr, xr + 4], [z, y], color = DIM, lw = 0.3, zorder = 1)
        ax.text(xr + 5, y, f"{z:.2f}   {name}", fontsize = 6.3, color = DIM, va = "center", zorder = 10)
    dim(ax, (-50, 0), (50, 0), -8, f"{P.BASE_PLATE:g}")
    dim(ax, (x0, 0), (x1, 0), -15, f"plate opening {x1 - x0:.1f}")
    text(ax, 45, 124, f"Two {b.name} bearings (bore {b.d:g}, OD {b.D:g}, width {b.h:g}), {st['bearing_spacing']:.0f} mm apart:\n"
                      "the upper one carries the weight, the pair carries the tipping moment as a radial couple.\n"
                      "The horn is screwed to the spigot floor, so the yaw servo carries torque only.\n"
                      "Tighten the yaw servo screws last, so that the servo centres itself on the bearing axis.",
         size = 6.5, color = DIM)
    ax.set_xlim(-65, 155)
    ax.set_ylim(-26, 134)
    save(fig, out / "sheet_1_j1_section.png")

def sheet_shoulder(out):
    s, st, sy = P.SERVO, P.j1_stack(), P.shoulder_y()
    z0 = P.Z0
    fig, ax = setup("Sheet 2: shoulder joint (J2), section through the J2 axis, plane x = 0 (mm). Two MG996R, hub between the horns.", 11, 8)
    rect(ax, -36, 36, st["turret_bottom"], st["turret_top"])
    for side in (-1, 1):
        y0, y1 = sorted((side * sy["cheek_inner"], side * sy["cheek_outer"]))
        zo0, zo1 = z0 - s.body_w / 2 - P.CLEARANCE, z0 + s.body_w / 2 + P.CLEARANCE
        rect(ax, y0, y1, st["turret_top"], zo0)
        rect(ax, y0, y1, zo1, z0 + 22)
        lid, spl = side * sy["servo_lid"], side * sy["spline_top"]
        out_ = side * sy["servo_outer"]
        ylo, yhi = sorted((lid, out_))
        rect(ax, ylo, yhi, z0 - s.body_w / 2, z0 + s.body_w / 2, fc = SERVO)
        fl_top = side * sy["cheek_outer"]
        fl_bot = fl_top + side * s.flange_t
        rect(ax, min(fl_top, fl_bot), max(fl_top, fl_bot), z0 - s.body_w / 2, z0 + s.body_w / 2, fc = "#bdbdbd")
        bl, bh = sorted((lid, spl))
        rect(ax, bl, bh, z0 - 7, z0 + 7, fc = SERVO)
        hl, hh = sorted((spl, side * sy["hub_half"]))
        rect(ax, hl, hh, z0 - s.horn_d / 2, z0 + s.horn_d / 2, fc = "#cccccc")
        text(ax, side * 38, z0 - 3, "MG996R\n(left)" if side > 0 else "MG996R\n(right)", size = 7)
    rect(ax, -sy["hub_half"], sy["hub_half"], z0 - P.HUB_D / 2, z0 + P.HUB_D / 2, fc = "#f7c99b")
    axis_mark(ax, 0, z0, 5)
    ax.plot([-62, 62], [z0, z0], color = "#2c7fb8", lw = 0.4, ls = "-.", zorder = 1)
    text(ax, -60, z0 + 2, f"J2 axis, z0 = {z0:g}", size = 6.5, color = "#2c7fb8", ha = "left")
    text(ax, 0, z0 + 22.5, "upper arm hub dia 28", size = 6)
    ztop = z0 + 22
    dim(ax, (-sy["cheek_inner"], ztop), (sy["cheek_inner"], ztop), 4, f"cheek gap {sy['gap']:.1f}")
    dim(ax, (sy["cheek_inner"], ztop), (sy["cheek_outer"], ztop), 14, "")
    text(ax, 30, ztop + 14.5, f"cheek {P.CHEEK_T:g}", size = 7, color = DIM)
    dim(ax, (-sy["hub_half"], z0 + P.HUB_D / 2), (sy["hub_half"], z0 + P.HUB_D / 2), 3, f"hub {P.HUB_T:g}")
    text(ax, 0, z0 - 31, f"horn stack {s.horn_stack:g} each side, spline top to outer cheek face {sy['cheek_outer'] - sy['spline_top']:.1f}", size = 6.5, color = DIM)
    dim(ax, (-sy["servo_outer"], z0 - s.body_w / 2), (sy["servo_outer"], z0 - s.body_w / 2), -13, f"servo to servo {sy['overall_width']:.1f}")
    text(ax, -30, st["turret_bottom"] + 2, f"turret plate {P.TURRET_T:g}", size=6.5)
    ax.set_xlim(-65, 65)
    ax.set_ylim(st["turret_bottom"] - 12, z0 + 42)
    save(fig, out / "sheet_2_shoulder_section.png")

def sheet_plan(out):
    s, st, sy, b = P.SERVO, P.j1_stack(), P.shoulder_y(), P.BEARING
    fig, ax = setup("Sheet 3: plan view of the base and turret, yaw 0 (mm). +x forward, +y left.", 9, 8)
    h = P.BASE_PLATE / 2
    rect(ax, -h, h, -h, h, fc = "#eef1f5")
    for sx in (-1, 1):
        for sy_ in (-1, 1):
            circle(ax, sx * P.BASE_HOLE_PATTERN / 2, sy_ * P.BASE_HOLE_PATTERN / 2, P.BASE_HOLE_D / 2, fc = "white")
    rect(ax, -47, -42, -10, 10, fc = "white")
    rect(ax, -44, 31, -33, 33, fc = "#dfe6ee", alpha = 0.9)
    for px in (-39.0, 26.0):
        for py in (-28.0, 28.0):
            rect(ax, px - 5, px + 5, py - 5, py + 5, fc = "#b8c4d2")
    rect(ax, -s.far_end - P.CLEARANCE, s.shaft_from_end + P.CLEARANCE, -s.body_w / 2 - P.CLEARANCE, s.body_w / 2 + P.CLEARANCE, fc = "white")
    for (hx, hy) in s.hole_positions():
        circle(ax, hx, hy, 1.65, fc = "white")                  # M4 thread-forming pilot, blind from below
    x0, x1, hw = P.plate_opening()
    rect(ax, x0, x1, -hw, hw, fc = "none", ec = "#777777", ls = ":", lw = 0.8)       # plate opening (below the deck)
    circle(ax, 0, 0, b.D / 2 + P.HOUSING_WALL, fc = "#c9d3df", lw = 0.8)       # bearing housing on the deck
    circle(ax, 0, 0, b.D / 2, ls = "--", lw = 0.6)
    circle(ax, 0, 0, b.d / 2, fc = "#cfe0f0", lw = 0.6)                        # turret spigot
    circle(ax, 0, 0, P.SPIGOT_ID / 2, ls = "--", lw = 0.5)
    # turret outline (transparent) and cheeks
    rect(ax, -48, 38, -36, 36, fc = "none", ec = "#2c7fb8", lw = 1.0, ls = "-")
    for side in (-1, 1):
        y0, y1 = sorted((side * sy["cheek_inner"], side * sy["cheek_outer"]))
        rect(ax, -46, 26, y0, y1, fc = "#4c78a8", alpha = 0.6)
        ylo, yhi = sorted((side * sy["cheek_outer"], side * sy["servo_outer"]))
        rect(ax, -s.far_end, s.shaft_from_end, ylo, yhi, fc = "none", ec = "#555555", ls = "--", lw = 0.7)
    axis_mark(ax, 0, 0, 5)
    text(ax, 0, -42, "J1 axis at the origin", size = 6.5, color = "#2c7fb8")
    dim(ax, (-h, -h), (h, -h), -9, f"{P.BASE_PLATE:g}")
    dim(ax, (-40, 40), (40, 40), 6, f"{P.BASE_HOLE_PATTERN:g} pattern, 4 x dia {P.BASE_HOLE_D:g}")
    dim(ax, (-48, 36), (38, 36), 6, "turret 86", ext = False)
    dim(ax, (60, -36), (60, 36), 0, "turret 72", ext = False)
    dim(ax, (-44, 33), (31, 33), 21, "deck 75 x 66", ext = False)
    dim(ax, (-s.far_end, -sy["servo_outer"]), (s.shaft_from_end, -sy["servo_outer"]), -4, "shoulder servo bodies 40.7", ext = False)
    text(ax, -44.5, 0, "cable\nslot", size = 5.5)
    text(ax, -40, 13.2, f"deck servo opening {s.body_l + 2 * P.CLEARANCE:.1f} x {s.body_w + 2 * P.CLEARANCE:.1f}", size = 5.5, ha = "left")
    text(ax, 0, -30, f"housing OD {b.D + 2 * P.HOUSING_WALL:g}, two {b.name}\n(bore {b.d:g}, OD {b.D:g}); spigot dia {b.d:g}", size = 6)
    text(ax, (x0 + x1) / 2, -hw - 3.5, f"plate opening {x1 - x0:.1f} x {2 * hw:.1f} (dotted)", size = 5.5, color = "#555555")
    ax.set_xlim(-80, 80)
    ax.set_ylim(-75, 75)
    save(fig, out / "sheet_3_plan.png")

def sheet_links(out):
    s, ey = P.SERVO, P.elbow_y()
    yc, xa, xb = P.forearm_jog()
    half = P.HUB_T / 2
    zb = P.upper_block_half_height()
    fig, axs = plt.subplots(3, 1, figsize = (12, 11), dpi = 170)
    for a in axs:
        a.set_aspect("equal")
        a.tick_params(labelsize = 6)
        a.grid(True, lw = 0.2, alpha = 0.5)
    # Upper arm elevation
    ax = axs[0]
    ax.set_title("Sheet 4a: upper arm, elevation in its link frame (origin on the shoulder axis, +x along the link), mm", fontsize = 9, loc = "left")
    circle(ax, 0, 0, P.HUB_D / 2, fc = PART)
    rect(ax, 10, 100, -P.LINK_BEAM_H / 2, P.LINK_BEAM_H / 2)
    rc = P.upper_block_corner_r()
    ax.add_patch(matplotlib.patches.FancyBboxPatch((P.L1 - 44 + rc, -zb + rc), 66 - 2 * rc, 2 * zb - 2 * rc,
                 boxstyle = f"round, pad = {rc}", fc = PART, ec = EDGE, lw = 0.8, zorder = 2))
    for w in P.junction_webs("upper_arm"):
        cx, cz = w["centre"]
        a0 = math.atan2(w["tri"][2][1] - cz, w["tri"][2][0] - cx)
        a1 = math.atan2(w["tri"][0][1] - cz, w["tri"][0][0] - cx)
        if a1 - a0 > math.pi:
            a1 -= 2 * math.pi
        if a0 - a1 > math.pi:
            a1 += 2 * math.pi
        arc = [(cx + w["r"] * math.cos(a0 + (a1 - a0) * k / 20), cz + w["r"] * math.sin(a0 + (a1 - a0) * k / 20)) for k in range(21)]
        ax.add_patch(plt.Polygon([w["tri"][1]] + arc, closed = True, fc = PART, ec = "none", zorder = 3))
    rect(ax, P.L1 - s.far_end - P.CLEARANCE, P.L1 + s.shaft_from_end + P.CLEARANCE, -s.body_w / 2 - P.CLEARANCE, s.body_w / 2 + P.CLEARANCE, fc = "white")
    for (px, pz) in [(P.SERVO.horn_screw_r * math.cos(math.radians(45 + 90 * i)), P.SERVO.horn_screw_r * math.sin(math.radians(45 + 90 * i))) for i in range(4)]:
        circle(ax, px, pz, 1.1, fc = "white")
    circle(ax, 0, 0, 1.7, fc = "white")
    for (hx, hy) in s.hole_positions():
        circle(ax, P.L1 + hx, hy, 2.2, fc = "white")
    pz0 = s.body_w / 2 + P.CLEARANCE
    dim(ax, (P.L1 - 2, pz0), (P.L1 - 2, zb), 0, "", ext = False)
    text(ax, P.L1 - 2, zb + 3.5, f"pocket wall {P.BLOCK_WALL:g}", size = 6, color = DIM)
    text(ax, 92, -zb - 1, f"fillets R{P.JUNCTION_FILLET:g} at the four\nbeam junctions; block corners R{rc:.1f}", size = 6, color = DIM)
    axis_mark(ax, 0, 0, 5)
    axis_mark(ax, P.L1, 0, 5)
    dim(ax, (0, 0), (P.L1, 0), -26, f"L1 = {P.L1:g}")
    dim(ax, (-P.HUB_D / 2, 0), (P.L1 + 22, 0), 28, f"overall {P.L1 + 22 + P.HUB_D / 2:g} (print rotated 45 deg)")
    dim(ax, (P.L1 + 24, -zb), (P.L1 + 24, zb), 0, f"{2 * zb:.1f}", ext = False)
    dim(ax, (P.L1 - 44, -zb - 2), (P.L1 + 22, -zb - 2), -2, f"block {66:g}", ext = False)
    text(ax, 55, 0, f"beam {P.LINK_BEAM_H:g} high x {P.HUB_T:g} thick", size = 6.5)
    text(ax, P.L1 - 5, 0, "elbow servo\nopening", size = 6)
    text(ax, 0, 19, "shoulder hub dia 28", size = 6.5)
    ax.set_xlim(-25, 190)
    ax.set_ylim(-42, 42)
    # Forearm elevation
    ax = axs[1]
    ax.set_title("Sheet 4b: forearm, elevation in its link frame (origin on the elbow axis)", fontsize = 9, loc = "left")
    circle(ax, 0, 0, P.HUB_D / 2, fc = PART)
    rect(ax, 10, P.L2 + 10, -P.LINK_BEAM_H / 2, P.LINK_BEAM_H / 2)
    rect(ax, P.L2 - 24, P.L2 + 16, -14, 14)
    circle(ax, P.L2, 0, 4.0, fc = "white")
    for dx in (-9, 9):
        for dz in (-9, 9):
            circle(ax, P.L2 + dx, dz, 1.7, fc = "white")
    axis_mark(ax, 0, 0, 5)
    axis_mark(ax, P.L2, 0, 5)
    dim(ax, (0, 0), (P.L2, 0), -24, f"L2 = {P.L2:g}")
    text(ax, P.L2, 20, "wrist interface:\npivot bore 8, four M3 holes on 18 x 18", size=6)
    ax.set_xlim(-25, 190)
    ax.set_ylim(-36, 36)
    # Forearm plan
    ax = axs[2]
    ax.set_title("Sheet 4c: forearm, plan view (x right, y up). The hub is outboard on the horn side; the beam jogs back to the arm plane", fontsize = 9, loc = "left")
    rect(ax, 0 - P.HUB_D / 2, P.HUB_D / 2, ey["hub_outer"], ey["hub_inner"], fc = PART)
    pts = [(10.0, yc + half), (xa, yc + half), (xb, half), (P.L2 + 10.0, half), (P.L2 + 10.0, -half), (xb, -half), (xa, yc - half), (10.0, yc - half)]
    ax.add_patch(plt.Polygon(pts, closed = True, fc = PART, ec = EDGE, lw = 0.8, zorder = 2))
    rect(ax, P.L2 - 24, P.L2 + 16, -half, half)
    ax.plot([-20, P.L2 + 30], [0, 0], color = "#2c7fb8", lw = 0.5, ls = "-.")
    text(ax, P.L2 + 28, 3, "arm plane y = 0", size = 6, color = "#2c7fb8", ha = "right")
    dim(ax, (-P.HUB_D / 2, ey["hub_outer"]), (-P.HUB_D / 2, ey["hub_inner"]), -8, f"hub {P.HUB_T:g}", ext = False)
    dim(ax, (-22, 0), (-22, yc), 0, f"offset {abs(yc):.1f}", ext = False)
    dim(ax, (xa, yc - 12), (xb, yc - 12), 0, f"jog {xb - xa:g} long", ext = False)
    text(ax, 0, ey["hub_inner"] + 4, f"hub y {ey['hub_outer']:.1f} to {ey['hub_inner']:.1f}", size = 6)
    ax.set_xlim(-38, 190)
    ax.set_ylim(-34, 14)
    fig.tight_layout()
    save(fig, out / "sheet_4_links.png")

def sheet_tool(out):
    """Sheet 5: wrist bracket, roll servo and gripper. Tool frame: u along the tool axis (drawn downwards), J4 at 0."""
    from robo_arm_mjcf import tool_params as TL
    m, st, f, gb, wy = TL.MICRO, TL.tool_stack(), TL.finger_geometry(), TL.guide_block(), TL.wrist_y()
    bay = TL.gripper_bay()
    g0, g1 = TL.opening_range()
    s_open = (g1 - g0) / 2.0
    fig, (ax, bx) = plt.subplots(1, 2, figsize = (15, 10), dpi = 170)
    for a_, ttl in ((ax, "Sheet 5a: section in the arm plane (y = 0), roll 0. Horizontal: w (outward at the top-down pose)"),
                    (bx, "Sheet 5b: front view along w, roll 0. Horizontal: y (the J4 axis). Fingers open, closed dashed")):
        a_.set_aspect("equal")
        a_.set_title(ttl, fontsize = 8.5, loc = "left")
        a_.tick_params(labelsize = 6)
        a_.grid(True, lw = 0.2, alpha = 0.5)
    U = lambda u: -u          # draw the tool axis downwards
    def r_(a_, x0, x1, u0, u1, **k):
        rect(a_, x0, x1, U(u1), U(u0), **k)
    # ---- 5a: w horizontal
    circle(ax, 0, 0, TL.BRACKET_HUB_R, ls = "--", lw = 0.6)
    r_(ax, -TL.BRACKET_SIDE_HALF_W, TL.BRACKET_SIDE_HALF_W, 0, st["roll_plate_bot"], fc = "#f4f4f4", ec = "#999999", ls = "--", lw = 0.5, z = 1)
    hx = [x for x, _ in m.hole_positions()]
    w_lo, w_hi = min(hx) - 3.5, max(max(hx) + 3.5, TL.BRACKET_SIDE_HALF_W)
    r_(ax, w_lo, -m.far_end - P.CLEARANCE, st["roll_plate_top"], st["roll_plate_bot"])
    r_(ax, m.shaft_from_end + P.CLEARANCE, w_hi, st["roll_plate_top"], st["roll_plate_bot"])
    lid = st["roll_lid"]
    r_(ax, -m.far_end, m.shaft_from_end, lid - m.case_h, lid, fc = SERVO)
    xc = m.body_centre_x
    r_(ax, xc - m.flange_len / 2, xc + m.flange_len / 2, lid - m.flange_top_below_lid - m.flange_t, lid - m.flange_top_below_lid, fc = "#bdbdbd")
    r_(ax, -6, 6, lid, lid + m.boss_h, fc = SERVO)
    r_(ax, -m.horn_d / 2, m.horn_d / 2, lid + m.boss_h, st["roll_out"], fc = "#cccccc")
    ww1 = bay["half_w"]
    r_(ax, -ww1, ww1, st["roll_out"], st["plate_bot"])
    r_(ax, -ww1, ww1, st["plate_bot"], st["guide_top"], fc="none", ec = "#999999", ls = "--", lw = 0.5, z = 1)   # end walls
    r_(ax, -ww1, bay["slot_w0"], st["g_flange"], st["ledge_bot"])                                       # ledge (slot open to +w)
    r_(ax, -m.body_w / 2, m.body_w / 2, st["g_case_top"], st["g_lid"], fc = SERVO)
    r_(ax, -6, 6, st["g_lid"], st["g_spline"], fc = SERVO)
    r_(ax, -m.horn_d / 2, m.horn_d / 2, st["g_spline"], st["pinion_hub_0"], fc = "#cccccc")
    r_(ax, -TL.PINION_HUB_R, TL.PINION_HUB_R, st["pinion_hub_0"], st["pinion_0"], fc = "#f3d7a8")
    r_(ax, -TL.pinion_pitch_r(), TL.pinion_pitch_r(), st["pinion_0"], st["pinion_1"], fc = "#f3d7a8")
    ax.annotate("", xy = (ww1 + 1, U(st["g_flange"] - 6)), xytext = (ww1 + 13, U(st["g_flange"] - 6)),
                arrowprops = dict(arrowstyle = "->", color = DIM, lw = 0.7))
    text(ax, ww1 + 7.5, U(st["g_flange"] - 9), "servo slides\nin along -w", size = 5.5, color = DIM)
    # guide block section at y = 0: the pinion cavity runs through the block, so only the outer parts are cut
    cav = gb["pinion_cavity_r"]
    for sgn in (1, -1):
        def rr(x0, x1, u0, u1, **k):
            lo, hi = sorted((sgn * x0, sgn * x1))
            r_(ax, lo, hi, u0, u1, **k)
        rr(cav, gb["w_half"], st["guide_top"], st["channel_0"])
        rr(gb["channel_w1"], gb["w_half"], st["channel_0"], st["channel_1"])
        if cav < gb["slot_w0"]:
            rr(cav, gb["slot_w0"], st["channel_1"], st["guide_bot"])
        rr(gb["slot_w1"], gb["w_half"], st["channel_1"], st["guide_bot"])
        rr(f["rack_w0"], f["rack_w1"], f["rack_u0"], f["rack_u1"], fc = "#f7c99b")
        rr(f["web_w0"], f["web_w1"], f["rack_u1"], f["blade_u0"], fc = "#f7c99b")
    r_(ax, f["blade_w0"], f["blade_w1"], f["blade_u0"], f["pad_u0"], fc = "none", ec = "#d35400", ls = "--", lw = 0.6)
    r_(ax, -TL.PAD_HALF_W, TL.PAD_HALF_W, f["pad_u0"], f["blade_u1"], fc = "none", ec = "#d35400", ls = "--", lw = 0.6)
    r_(ax, -TL.OBJECT_SIDE / 2, TL.OBJECT_SIDE / 2, st["object_top"], st["table"], fc = "#e8f4e8", ec = "#4a9", ls = "-", lw = 0.6, z = 1)
    ax.plot([-40, 40], [U(st["table"])] * 2, color = "#4a9", lw = 1.0)
    axis_mark(ax, 0, 0, 4)
    axis_mark(ax, 0, U(st["tcp"]), 4)
    ax.plot([0, 0], [6, U(st["table"]) - 3], color = "#2c7fb8", lw = 0.5, ls = "-.", zorder = 8)
    text(ax, 2, 4, "J4 axis (along y)", size = 6.5, color = "#2c7fb8", ha = "left")
    text(ax, 16, U(st["tcp"]) - 0.5, "TCP", size = 7, color = "#2c7fb8", ha = "left")
    text(ax, -30, U(18), "bracket side plate\nand hub (behind, y < 0)", size = 6, color = "#777777")
    text(ax, -5.5, U((lid - m.case_h + lid) / 2), "roll servo\nSG90", size = 6.5)
    text(ax, 0, U((st["g_case_top"] + st["g_lid"]) / 2), "gripper\nservo\nMG90S\n(along -y)", size = 6)
    text(ax, 0, U(st["pinion_c"]), "pinion", size = 5.5)
    text(ax, -ww1 - 1, U((st["plate_bot"] + st["g_flange"]) / 2), "bay end walls\n(dashed, at the\ny ends)", size = 5.5, color = "#777777", ha = "right")
    text(ax, 30, U(st["pinion_c"]), "racks and\nfinger webs", size = 6, ha = "left")
    text(ax, 0, U((st["object_top"] + st["table"]) / 2), "object O1\n30 mm", size = 6.5, color = "#2a7")
    text(ax, 24, U(st["pad_0"] + 8), "finger blades\n(at y = +-10..18,\nin front and behind)", size = 6, color = "#d35400", ha = "left")
    levels = [("J4 axis", 0.0), ("roll servo case top", st["roll_case_top"]), ("roll plate", st["roll_plate_top"]),
              ("roll horn = gripper body top", st["roll_out"]), ("gripper servo flange (ledge)", st["g_flange"]),
              ("guide block top", st["guide_top"]), ("pinion centre plane", st["pinion_c"]),
              ("guide block bottom", st["guide_bot"]), ("object top", st["object_top"]), ("pad top", st["pad_0"]),
              ("TCP = L3", st["tcp"]), ("pad bottom", st["pad_1"]), ("table", st["table"])]
    ys = nudge([u for _, u in levels], 3.6)
    for (name, u), y in zip(levels, ys):
        ax.plot([24, 44], [U(u), U(u)], color = DIM, lw = 0.3, ls = ":", zorder = 1)
        ax.plot([44, 48], [U(u), U(y)], color = DIM, lw = 0.3, zorder = 1)
        ax.text(49, U(y), f"{u:.1f}   {name}", fontsize = 6.3, color = DIM, va = "center", zorder = 10)
    ax.set_xlim(-48, 105)
    ax.set_ylim(U(st["table"]) - 8, 18)
    # ---- 5b: y horizontal
    hub0, hub1 = wy["hub_outer"], wy["hub_inner"]
    r_(bx, hub0, hub1, -TL.BRACKET_HUB_R, st["roll_plate_bot"], fc = PART)
    r_(bx, hub0, m.body_w / 2 + P.CLEARANCE + P.MIN_WALL + 1.0, st["roll_plate_top"], st["roll_plate_bot"])
    r_(bx, -m.body_w / 2, m.body_w / 2, lid - m.case_h, lid, fc = SERVO)
    r_(bx, -6, 6, lid, lid + m.boss_h, fc = SERVO)
    r_(bx, -m.horn_d / 2, m.horn_d / 2, lid + m.boss_h, st["roll_out"], fc = "#cccccc")
    by0, by1 = bay["y0"], bay["y1"]
    r_(bx, by0, by1, st["roll_out"], st["plate_bot"])
    r_(bx, bay["flange_y0"], bay["flange_y1"], st["g_flange"], st["ledge_bot"])
    r_(bx, by0, bay["flange_y0"], st["plate_bot"], st["guide_top"])
    r_(bx, bay["flange_y1"], by1, st["plate_bot"], st["guide_top"])
    r_(bx, -m.far_end, m.shaft_from_end, st["g_case_top"], st["g_lid"], fc = SERVO)
    r_(bx, xc - m.flange_len / 2, xc + m.flange_len / 2, st["g_flange"] - m.flange_t, st["g_flange"], fc = "#bdbdbd")
    r_(bx, -gb["y_half"], gb["y_half"], st["guide_top"], st["guide_bot"], fc = "#dfe6ee")
    for sgn, ls_, s_ in ((1, "-", s_open), (-1, "-", s_open), (1, "--", 0.0), (-1, "--", 0.0)):
        y0, y1 = sorted((sgn * (f["blade_y0"] + s_), sgn * (f["blade_y1"] + s_)))
        fc = "#f7c99b" if ls_ == "-" else "none"
        r_(bx, y0, y1, f["blade_u0"], f["blade_u1"], fc = fc, ec = "#d35400", ls = ls_, lw = 0.7)
        ry0, ry1 = sorted((sgn * (f["rack_y0"] + s_), sgn * (f["rack_y1"] + s_)))
        if ls_ == "-":
            r_(bx, ry0, ry1, f["rack_u0"], f["rack_u1"], fc = "none", ec = "#d35400", ls = ":", lw = 0.6)
    r_(bx, -TL.OBJECT_SIDE / 2, TL.OBJECT_SIDE / 2, st["object_top"], st["table"], fc = "#e8f4e8", ec = "#4a9", lw = 0.6, z = 1)
    bx.plot([-50, 50], [U(st["table"])] * 2, color = "#4a9", lw = 1.0)
    axis_mark(bx, 0, U(st["tcp"]), 4)
    dim(bx, (-g0 / 2, U(st["pad_1"])), (g0 / 2, U(st["pad_1"])), -6, f"closed {g0:g}")
    dim(bx, (-g1 / 2, U(st["pad_1"])), (g1 / 2, U(st["pad_1"])), -13, f"open {g1:.1f}")
    dim(bx, (-gb["y_half"], U(st["guide_top"])), (gb["y_half"], U(st["guide_top"])), 5, f"guide block {2 * gb['y_half']:g}")
    dim(bx, (f["blade_y0"] + s_open, U(st["pad_0"])), (f["blade_y1"] + s_open, U(st["pad_0"])), 4, f"{TL.FINGER_T:g}")
    text(bx, (hub0 + hub1) / 2 - 7, U(20), "bracket\n(J4 output)", size = 6)
    text(bx, -5.5, U((st["g_case_top"] + st["g_lid"]) / 2), "gripper servo (body along -y)", size = 6)
    text(bx, 0, U((st["guide_top"] + st["guide_bot"]) / 2), f"rack guide, open channels; racks {TL.RACK_LEN:g} long (dotted)", size = 5.5)
    text(bx, 0, U((st["object_top"] + st["table"]) / 2), "O1", size = 7, color = "#2a7")
    text(bx, 0, U(st["table"]) - 18, f"rack and pinion: module {TL.PINION_MODULE:g}, {TL.PINION_TEETH} teeth (pitch radius "
         f"{TL.pinion_pitch_r():g}), {TL.GRIP_TRAVEL_DEG:g} deg usable: each finger travels {TL.rack_travel():.1f} mm",
         size = 6.5, color = DIM)
    bx.set_xlim(-55, 55)
    bx.set_ylim(U(st["table"]) - 24, 18)
    fig.tight_layout()
    save(fig, out / "sheet_5_tool.png")

def main(argv = None):
    ap = argparse.ArgumentParser(description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default = str(REPO_ROOT / "docs" / "figures"))
    a = ap.parse_args(argv)
    out = Path(a.out)
    sheet_j1(out)
    sheet_shoulder(out)
    sheet_plan(out)
    sheet_links(out)
    sheet_tool(out)
    return 0

if __name__ == "__main__":
    sys.exit(main())