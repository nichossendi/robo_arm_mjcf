"""
Reference models of the CAD part 1 parts, built with CadQuery from `cad_params`.

CadQuery is an optional dependency (`requirements-cad.txt`); the rest of the package does not import this file.

These models fix the design intent and let the dimensions be checked by script (bounding boxes, interference over
the working range, mass estimate). They are not the project's CAD master: that is built in Fusion 360 from
`docs/CAD_SPEC.md` and `docs/FUSION_GUIDE.md` and checked against this model by `scripts/build_cad.py --compare`.

Frames: see `cad_params`. The base and the turret are built directly in base_link at yaw 0. The links are built in
their own link frames (origin on the proximal joint axis, +x towards the distal joint) and placed by `place_link`.
"""

from __future__ import annotations

import math
from typing import Dict, Iterable, List, Tuple

import cadquery as cq

from . import cad_params as P
from .cad_params import SERVO, BEARING, CLEARANCE

NUT_AF = 7.0           # M4 nut across flats
NUT_T = 3.2            # M4 nut thickness
NUT_CLR = 0.3          # pocket clearance on the across-flats size
NUT_POCKET_CHEEK = 1.8 # nut pocket depth in the 4 mm cheeks: leaves a 2.2 mm floor, the nut stands 1.4 mm proud
PILOT_M4 = 3.3         # pilot hole for an M4 thread-forming screw in the deck
M4_HOLE = 4.4
HORN_PILOT = 2.2       # pilot hole for the servo's own self-tapping horn screws, driven from the horn side (provisional)
CENTRE_SCREW_HOLE = 3.4
CENTRE_ACCESS = 8.0    # access hole for the horn centre screw and its driver through the turret plate
FLOOR_CENTRE_HOLE = 7.0  # the horn centre screw head seats on the horn through this hole in the spigot floor
BOSS_D = 14.0          # output spline boss diameter (envelope only, provisional)


# --------------------------------------------------------------------------------------------------------------
# Helpers
# --------------------------------------------------------------------------------------------------------------

def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> cq.Workplane:
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def cyl(centre: Tuple[float, float, float], axis: Tuple[float, float, float], r: float, h: float) -> cq.Workplane:
    """Cylinder of radius r and length h starting at `centre` and extending along `axis`."""
    return cq.Workplane(obj = cq.Solid.makeCylinder(r, h, cq.Vector(*centre), cq.Vector(*axis)))

def cyl_y(cx: float, cz: float, r: float, y0: float, y1: float) -> cq.Workplane:
    return cyl((cx, y0, cz), (0, 1, 0), r, y1 - y0)

def cyl_z(cx: float, cy: float, r: float, z0: float, z1: float) -> cq.Workplane:
    return cyl((cx, cy, z0), (0, 0, 1), r, z1 - z0)

def hex_pocket(origin: Tuple[float, float, float], normal: Tuple[float, float, float], depth: float = NUT_T) -> cq.Workplane:
    """Hexagonal prism for an M4 nut, extending from `origin` along `normal`, flats facing +/-x."""
    af = NUT_AF + NUT_CLR
    circ = af / math.cos(math.radians(30))
    n = cq.Vector(*normal).normalized()
    ref = cq.Vector(1, 0, 0) if abs(n.x) < 0.9 else cq.Vector(0, 0, 1)
    xdir = ref - n * ref.dot(n)                       # global x (or z) projected into the plane
    # Rotate by 30 degrees about the normal so that flats, not vertices, face the in-plane x direction.
    xdir = xdir.normalized()
    ydir = n.cross(xdir)
    xdir = xdir * math.cos(math.radians(30)) + ydir * math.sin(math.radians(30))
    plane = cq.Plane(origin = cq.Vector(*origin), xDir = xdir, normal = n)
    return cq.Workplane(plane).polygon(6, circ).extrude(depth)

def union_all(parts: Iterable[cq.Workplane]) -> cq.Workplane:
    it = iter(parts)
    out = next(it)
    for p in it:
        out = out.union(p)
    return out

def cut_all(base: cq.Workplane, cutters: Iterable[cq.Workplane]) -> cq.Workplane:
    for c in cutters:
        base = base.cut(c)
    return base

def fillet_webs(part: str, y0: float, y1: float) -> List[cq.Workplane]:
    """Junction fillets of a link (`cad_params.junction_webs`) as solids spanning y0..y1."""
    out = []
    for w in P.junction_webs(part):
        pts = [cq.Vector(x, y0, z) for x, z in w["tri"]]
        face = cq.Face.makeFromWires(cq.Wire.makePolygon(pts, close = True))
        web = cq.Workplane(obj = cq.Solid.extrudeLinear(face, cq.Vector(0, y1 - y0, 0)))
        web = web.cut(cyl_y(w["centre"][0], w["centre"][1], w["r"], y0 - 1, y1 + 1))
        out.append(web)
    return out

def circle_pts(r: float, n: int = 4, start_deg: float = 45.0) -> List[Tuple[float, float]]:
    return [(r * math.cos(math.radians(start_deg + 360.0 * i / n)), r * math.sin(math.radians(start_deg + 360.0 * i / n)))
            for i in range(n)]

# --------------------------------------------------------------------------------------------------------------
# Envelopes of purchased parts
# --------------------------------------------------------------------------------------------------------------

def servo_envelope(plane: cq.Plane, with_horn: bool = False, s: P.ServoMech = SERVO, boss_d: float = BOSS_D) -> cq.Workplane:
    """Outline of a servo in its servo frame (shaft +z, lid at z = 0, body towards -x), moved to `plane`."""
    xc = s.body_centre_x
    body = box(-s.far_end, s.shaft_from_end, -s.body_w / 2, s.body_w / 2, -s.case_h, 0.0)
    z_fl = -s.case_h + s.flange_bottom
    flange = box(xc - s.flange_len / 2, xc + s.flange_len / 2, -s.body_w / 2, s.body_w / 2, z_fl, z_fl + s.flange_t)
    boss = cyl_z(0, 0, boss_d / 2, 0.0, s.boss_h)
    env = union_all([body, flange, boss])
    if with_horn:
        env = env.union(cyl_z(0, 0, s.horn_d / 2, s.boss_h, s.boss_h + s.horn_stack))
    return cq.Workplane(obj = env.val().moved(cq.Location(plane)))

def servo_plane(origin: Tuple[float, float, float], shaft_dir: Tuple[float, float, float]) -> cq.Plane:
    """Servo frame placed at `origin` with its shaft along `shaft_dir`. The long axis is global +x (or +y if shaft is x)."""
    n = cq.Vector(*shaft_dir).normalized()
    ref = cq.Vector(1, 0, 0)
    xdir = ref - n * ref.dot(n)
    return cq.Plane(origin = cq.Vector(*origin), xDir = xdir.normalized(), normal = n)

def bearing_envelope(b: P.Bearing = BEARING, z0: float = 0.0) -> cq.Workplane:
    """Solid ring from bore to outside diameter, height b.h, starting at z0."""
    ring = cyl_z(0, 0, b.D / 2, z0, z0 + b.h).cut(cyl_z(0, 0, b.d / 2, z0 - 1, z0 + b.h + 1))
    return ring

# --------------------------------------------------------------------------------------------------------------
# Part 1: base
# --------------------------------------------------------------------------------------------------------------

def base_part() -> cq.Workplane:
    s, st, b = SERVO, P.j1_stack(), BEARING
    half = P.BASE_PLATE / 2
    plate = box(-half, half, -half, half, 0, P.BASE_T).edges("|Z").fillet(6.0)
    cutters = [cyl_z(sx * P.BASE_HOLE_PATTERN / 2, sy * P.BASE_HOLE_PATTERN / 2, P.BASE_HOLE_D / 2, -1, P.BASE_T + 1)
               for sx in (-1, 1) for sy in (-1, 1)]
    cutters.append(box(-47.0, -42.0, -10.0, 10.0, -1, P.BASE_T + 1))            # M-04 cable slot
    x0, x1, hw = P.plate_opening()
    cutters.append(box(x0, x1, -hw, hw, -1, P.BASE_T + 1))                     # yaw servo and flange-screw access
    plate = cut_all(plate, cutters)

    posts = [box(px - 5, px + 5, py - 5, py + 5, P.BASE_T - 0.5, st["deck_bottom"] + 0.5)
             for px in (-39.0, 26.0) for py in (-28.0, 28.0)]
    deck = box(-44.0, 31.0, -33.0, 33.0, st["deck_bottom"], st["deck_top"]).edges("|Z").fillet(5.0)
    r_out = b.D / 2 + P.HOUSING_WALL
    housing = cyl_z(0, 0, r_out, st["deck_top"] - 0.01, st["housing_top"])
    body = union_all([plate] + posts + [deck, housing])

    cut = [box(-s.far_end - CLEARANCE, s.shaft_from_end + CLEARANCE, -s.body_w / 2 - CLEARANCE, s.body_w / 2 + CLEARANCE,
               st["deck_bottom"] - 1, st["deck_top"] + 1)]
    for (hx, hy) in s.hole_positions():                  # blind pilot holes from below, MIN_WALL (2.0 mm) of material left on top
        cut.append(cyl_z(hx, hy, PILOT_M4 / 2, st["deck_bottom"] - 1, st["deck_top"] - P.MIN_WALL))
    # housing bores for the two outer rings, the ridge between them and a relief under the lower inner ring
    cut.append(cyl_z(0, 0, b.D / 2, st["brg1_bottom"], st["brg1_top"]))
    cut.append(cyl_z(0, 0, b.outer_abutment_d / 2, st["brg1_top"] - 0.01, st["brg2_bottom"] + 0.01))
    cut.append(cyl_z(0, 0, b.D / 2, st["brg2_bottom"], st["housing_top"] + 1))
    cut.append(cyl_z(0, 0, b.outer_abutment_d / 2, st["deck_top"] - 0.5, st["deck_top"] + 0.01))
    return cut_all(body, cut)

# --------------------------------------------------------------------------------------------------------------
# Part 2: turret with the two cheeks
# --------------------------------------------------------------------------------------------------------------

def turret_part() -> cq.Workplane:
    s, st, sy, b = SERVO, P.j1_stack(), P.shoulder_y(), BEARING
    z0 = P.Z0
    tb, tt = st["turret_bottom"], st["turret_top"]
    plate = box(-48.0, 38.0, -36.0, 36.0, tb, tt).edges("|Z").fillet(8.0)
    spigot = cyl_z(0, 0, b.d / 2, st["skirt_bottom"], tb + 0.01)                      # runs in the two inner rings
    shoulder = cyl_z(0, 0, b.inner_abutment_d / 2, st["housing_top"], tb + 0.01)       # bears on the upper inner ring
    pieces = [plate, spigot, shoulder]
    z_top = z0 + 22.0
    for side in (-1, 1):
        y0, y1 = sorted((side * sy["cheek_inner"], side * sy["cheek_outer"]))
        ch = box(-46.0, 26.0, y0, y1, tt - 0.5, z_top).edges("|Y and >Z").fillet(12.0)
        pieces.append(ch)
    t = union_all(pieces)

    cut = [cyl_z(0, 0, P.SPIGOT_ID / 2, st["skirt_bottom"] - 1, st["floor_bottom"]),      # skirt around boss and horn
           cyl_z(0, 0, P.SPIGOT_ID / 2, st["floor_top"], tb)]                             # hollow above the floor
    for (px, py) in circle_pts(s.horn_screw_r):
        cut.append(cyl_z(px, py, HORN_PILOT / 2, st["floor_bottom"] - 1, st["floor_top"] - 0.5))
    cut.append(cyl_z(0, 0, FLOOR_CENTRE_HOLE / 2, st["floor_bottom"] - 1, st["floor_top"] + 1))
    cut.append(cyl_z(0, 0, CENTRE_ACCESS / 2, tb - 1, tt + 1))
    cut.append(cyl_z(-40.0, 0, 6.0, tb - 1, tt + 1))                                   # wire pass-through
    for side in (-1, 1):
        y_in = side * sy["cheek_inner"]
        y_out = side * sy["cheek_outer"]
        ylo, yhi = sorted((y_in, y_out))
        cut.append(box(-s.far_end - CLEARANCE, s.shaft_from_end + CLEARANCE, ylo - 1, yhi + 1,
                       z0 - s.body_w / 2 - CLEARANCE, z0 + s.body_w / 2 + CLEARANCE))
        for (hx, hy) in s.hole_positions():
            cut.append(cyl((hx, ylo - 1, z0 + hy), (0, 1, 0), M4_HOLE / 2, yhi - ylo + 2))
            cut.append(hex_pocket((hx, y_in, z0 + hy), (0, side, 0), NUT_POCKET_CHEEK))
    return cut_all(t, cut)

# --------------------------------------------------------------------------------------------------------------
# Part 3: upper arm (link frame: shoulder axis at the origin)
# --------------------------------------------------------------------------------------------------------------

def upper_arm_part() -> cq.Workplane:
    s = SERVO
    half = P.HUB_T / 2
    hub = cyl_y(0, 0, P.HUB_D / 2, -half, half)
    beam = box(10.0, 100.0, -half, half, -P.LINK_BEAM_H / 2, P.LINK_BEAM_H / 2)
    zb = P.upper_block_half_height()
    block = box(P.L1 - 44.0, P.L1 + 22.0, -half, half, -zb, zb)
    rc = P.upper_block_corner_r()
    if rc > 0:
        block = block.edges("|Y").fillet(rc)
    arm = union_all([hub, beam, block] + fillet_webs("upper_arm", -half, half))

    cut = []
    for (px, pz) in circle_pts(s.horn_screw_r):
        cut.append(cyl_y(px, pz, HORN_PILOT / 2, -half - 1, half + 1))          # pilots, screws from each horn side
    cut.append(cyl_y(0, 0, CENTRE_SCREW_HOLE / 2, -half - 1, half + 1))
    cut.append(box(P.L1 - s.far_end - CLEARANCE, P.L1 + s.shaft_from_end + CLEARANCE, -half - 1, half + 1,
                   -s.body_w / 2 - CLEARANCE, s.body_w / 2 + CLEARANCE))
    for (hx, hy) in s.hole_positions():
        cut.append(cyl_y(P.L1 + hx, hy, M4_HOLE / 2, -half - 1, half + 1))
        cut.append(hex_pocket((P.L1 + hx, -half, hy), (0, 1, 0)))                       # nut on the -y face
    return cut_all(arm, cut)

# --------------------------------------------------------------------------------------------------------------
# Part 4: forearm (link frame: elbow axis at the origin)
# --------------------------------------------------------------------------------------------------------------

def forearm_part() -> cq.Workplane:
    s, ey = SERVO, P.elbow_y()
    yc, x_a, x_b = P.forearm_jog()
    h = P.HUB_T / 2
    hub = cyl_y(0, 0, P.HUB_D / 2, ey["hub_outer"], ey["hub_inner"])
    pts = [(10.0, yc + h), (x_a, yc + h), (x_b, h), (P.L2 + 10.0, h), (P.L2 + 10.0, -h), (x_b, -h), (x_a, yc - h), (10.0, yc - h)]
    beam = cq.Workplane("XY").polyline(pts).close().extrude(P.LINK_BEAM_H).translate((0, 0, -P.LINK_BEAM_H / 2))
    wrist = box(P.L2 - 24.0, P.L2 + 16.0, -h, h, -14.0, 14.0).edges("|Y").fillet(6.0)
    arm = union_all([hub, beam, wrist] + fillet_webs("forearm", ey["hub_outer"], ey["hub_inner"]))
    cut = []
    for (px, pz) in circle_pts(s.horn_screw_r):
        cut.append(cyl_y(px, pz, HORN_PILOT / 2, ey["hub_outer"] - 1, ey["hub_inner"] + 1))
    cut.append(cyl_y(0, 0, CENTRE_SCREW_HOLE / 2, ey["hub_outer"] - 1, ey["hub_inner"] + 1))
    # Wrist pitch servo (J4, MG90S): pocket through the wrist block, flange on the +y face, M2 pilots.
    from .tool_params import MICRO, MICRO_PILOT
    m = MICRO
    cut.append(box(P.L2 - m.far_end - CLEARANCE, P.L2 + m.shaft_from_end + CLEARANCE, -h - 1, h + 1,
                   -m.body_w / 2 - CLEARANCE, m.body_w / 2 + CLEARANCE))
    for (hx, _) in m.hole_positions():
        cut.append(cyl_y(P.L2 + hx, 0.0, MICRO_PILOT / 2, -h - 1, h + 1))
    return cut_all(arm, cut)

PARTS = {"base": base_part, "turret": turret_part, "upper_arm": upper_arm_part, "forearm": forearm_part}

# --------------------------------------------------------------------------------------------------------------
# Assembly
# --------------------------------------------------------------------------------------------------------------

def place_link(wp: cq.Workplane, origin: Tuple[float, float, float], elevation_deg: float, yaw_deg: float = 0.0) -> cq.Workplane:
    """Place a link-frame solid: elevation about +y (positive raises +x towards +z), then yaw about +z."""
    shape = wp.val().rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), -elevation_deg)
    shape = shape.translate(cq.Vector(*origin))
    shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), yaw_deg)
    return cq.Workplane(obj = shape)

def fixed_set() -> Dict[str, cq.Workplane]:
    """Things that do not move: base, yaw servo envelope, bearing envelope."""
    st = P.j1_stack()
    yaw_servo = servo_envelope(servo_plane((0, 0, st["servo_lid"]), (0, 0, 1)))
    return {"base": base_part(), "yaw_servo": yaw_servo,
            "bearing_lower": bearing_envelope(z0 = st["brg1_bottom"]), "bearing_upper": bearing_envelope(z0 = st["brg2_bottom"])}

def yaw_set(yaw_deg: float, th2_deg: float, th3_deg: float, tool: bool = False, roll_deg: float = 0.0,
            gap: float = None, phi_deg: float = -90.0) -> Dict[str, cq.Workplane]:
    """
    Everything above the bearing, at a yaw angle and arm configuration.

    With tool = True the wrist servo, wrist bracket, roll servo and gripper are added (CAD part 2), with the tool axis
    at absolute angle phi_deg (-90 = pointing down), wrist roll roll_deg and pad gap `gap` (default fully open).
    """
    sy = P.shoulder_y()
    z0 = P.Z0
    out: Dict[str, cq.Workplane] = {}
    rz = lambda wp: cq.Workplane(obj = wp.val().rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), yaw_deg))
    out["turret"] = rz(turret_part())
    for side, name in ((1, "shoulder_servo_L"), (-1, "shoulder_servo_R")):
        pl = servo_plane((0.0, side * sy["servo_lid"], z0), (0, -side, 0))
        out[name] = rz(servo_envelope(pl))
    out["upper_arm"] = place_link(upper_arm_part(), (0, 0, z0), th2_deg, yaw_deg)
    elbow = (P.L1 * math.cos(math.radians(th2_deg)), 0.0, z0 + P.L1 * math.sin(math.radians(th2_deg)))
    # Elbow servo: on the +y face of the upper arm end block, shaft pointing to -y, body behind the axis.
    pl_local = servo_plane((P.L1, P.HUB_T / 2 - SERVO.flange_top_below_lid, 0.0), (0, -1, 0))
    out["elbow_servo"] = place_link(servo_envelope(pl_local), (0, 0, z0), th2_deg, yaw_deg)
    out["forearm"] = place_link(forearm_part(), (elbow[0], elbow[1], elbow[2]), th2_deg + th3_deg, yaw_deg)
    if tool:
        from . import cad_tool
        psi = th2_deg + th3_deg
        wrist = (elbow[0] + P.L2 * math.cos(math.radians(psi)), 0.0, elbow[2] + P.L2 * math.sin(math.radians(psi)))
        out["wrist_servo"] = place_link(cad_tool.wrist_servo_envelope(), elbow, psi, yaw_deg)
        for name, wp in cad_tool.tool_set(roll_deg, gap).items():
            out[name] = place_link(wp, wrist, phi_deg, yaw_deg)
    return out

def volume_mm3(wp: cq.Workplane) -> float:
    return float(wp.val().Volume())

def bbox(wp: cq.Workplane) -> Tuple[float, float, float, float, float, float]:
    b = wp.val().BoundingBox()
    return (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)

def common_volume(a: cq.Workplane, b: cq.Workplane) -> float:
    try:
        c = a.val().intersect(b.val())
        return float(c.Volume())
    except Exception:   # an empty intersection can raise in some OCC builds
        return 0.0

def mass_g(wp: cq.Workplane, fill: float = P.ASSUMED_EFFECTIVE_FILL) -> float:
    """Mass at a uniform effective fill (fill = 1.0 gives the solid upper bound)."""
    return volume_mm3(wp) / 1000.0 * P.PRINT_MATERIAL_DENSITY * fill

def printed_mass_g(wp: cq.Workplane, wall: float = P.PRINT_WALL_MM, infill: float = P.PRINT_INFILL) -> float:
    """
    Printed mass from a shell model: a skin of thickness `wall` over the whole surface, `infill` inside.

    The skin volume is approximated by surface area x wall, capped at the solid volume (thin features print solid).
    Both print settings are assumptions until the print service is chosen.
    """
    v = volume_mm3(wp)
    skin = min(v, float(wp.val().Area()) * wall)
    return (skin + infill * (v - skin)) / 1000.0 * P.PRINT_MATERIAL_DENSITY

# --------------------------------------------------------------------------------------------------------------
# Checks
# --------------------------------------------------------------------------------------------------------------

def _bbox_overlap(a: cq.Workplane, b: cq.Workplane, tol: float = 1e-6) -> bool:
    ba, bb = bbox(a), bbox(b)
    return all(ba[2 * i] < bb[2 * i + 1] - tol and bb[2 * i] < ba[2 * i + 1] - tol for i in range(3))

def interference(yaw_deg: float, th2_deg: float, th3_deg: float, **tool) -> List[Tuple[str, str, float]]:
    """Overlap volume (mm3) of every pair of bodies at one configuration. Contact without penetration gives ~0."""
    fixed = fixed_set()
    moving = yaw_set(yaw_deg, th2_deg, th3_deg, **tool)
    rows: List[Tuple[str, str, float]] = []
    for fn, fw in fixed.items():
        for mn, mw in moving.items():
            rows.append((fn, mn, common_volume(fw, mw) if _bbox_overlap(fw, mw) else 0.0))
    fnames = list(fixed)
    for i in range(len(fnames)):
        for j in range(i + 1, len(fnames)):
            a, b = fixed[fnames[i]], fixed[fnames[j]]
            rows.append((fnames[i], fnames[j], common_volume(a, b) if _bbox_overlap(a, b) else 0.0))
    names = list(moving)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = moving[names[i]], moving[names[j]]
            rows.append((names[i], names[j], common_volume(a, b) if _bbox_overlap(a, b) else 0.0))
    return rows

def lowest_point(yaw_deg: float, th2_deg: float, th3_deg: float, **tool) -> Tuple[str, float]:
    """Name and height of the lowest point of the moving links, servos and (with tool = True) the tool."""
    moving = yaw_set(yaw_deg, th2_deg, th3_deg, **tool)
    skip = ("turret", "shoulder_servo_L", "shoulder_servo_R")
    best = min(((n, bbox(w)[4]) for n, w in moving.items() if n not in skip), key = lambda t: t[1])
    return best

def print_footprint(wp: cq.Workplane, up: str = "Z", step_deg: float = 0.5) -> Dict[str, float]:
    """
    Smallest square footprint (mm) the part fits in when it is rotated about the vertical print axis `up`.

    Uses a tessellation of the surface, so it is exact for the flat-sided parts here. Returns the footprint side, the
    rotation that gives it, the part height along `up` and the plain axis-aligned extents.
    """
    import numpy as np
    verts, _ = wp.val().tessellate(0.1)
    pts = np.array([[v.x, v.y, v.z] for v in verts])
    idx = {"X": 0, "Y": 1, "Z": 2}[up]
    a, b = [i for i in range(3) if i != idx]
    uv = pts[:, [a, b]]
    best = (1e9, 0.0)
    for ang in np.arange(0.0, 90.0, step_deg):
        c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        u = uv[:, 0] * c - uv[:, 1] * s
        v = uv[:, 0] * s + uv[:, 1] * c
        side = max(u.max() - u.min(), v.max() - v.min())
        if side < best[0]:
            best = (side, float(ang))
    return {"footprint_mm": float(best[0]), "angle_deg": best[1], "height_mm": float(pts[:, idx].max() - pts[:, idx].min()),
            "axis_aligned_a_mm": float(uv[:, 0].max() - uv[:, 0].min()), "axis_aligned_b_mm": float(uv[:, 1].max() - uv[:, 1].min())}

PRINT_UP_AXIS = {"base": "Z", "turret": "Z", "upper_arm": "Y", "forearm": "Y"}

def check_poses() -> Dict[str, Tuple[float, float]]:
    """Joint angles (th2, th3 in degrees) of the extreme task poses of the chosen design."""
    import numpy as np
    from .kinematics import ik_planar
    from .study import PHI_TOPDOWN
    d = P.CHOSEN
    targets = {"near_low": (120.8, 15.0), "near_high": (120.8, 75.0), "far_low": (230.2, 15.0),
               "far_high": (230.2, 75.0), "lift_far": (205.0, 125.0)}
    out = {}
    for name, (r, z) in targets.items():
        th2, th3, _, ok = ik_planar(np.array([r]), np.array([z]), PHI_TOPDOWN, d.L1, d.L2, d.L3, d.z0)
        if not bool(ok[0]):
            raise ValueError(f"pose {name} is unreachable for the chosen design")
        out[name] = (math.degrees(float(th2[0])), math.degrees(float(th3[0])))
    return out

def task_poses() -> Dict[str, Tuple[float, float, float]]:
    """
    (yaw, th2, th3) in degrees at the centre and the four corners of both task areas, at both grasp heights.

    The areas are the REQUIREMENTS section 3 squares (80 x 80 mm centred at x = 150, y = -90 and +90).
    """
    import numpy as np
    from .kinematics import PICK_CENTRE, PLACE_CENTRE, ik_planar
    from .study import PHI_TOPDOWN
    d = P.CHOSEN
    out: Dict[str, Tuple[float, float, float]] = {}
    for area, (cx, cy) in (("pick", PICK_CENTRE), ("place", PLACE_CENTRE)):
        for tag, (dx, dy) in (("centre", (0, 0)), ("near_inner", (-40, -40 if cy > 0 else 40)),
                              ("near_outer", (-40, 40 if cy > 0 else -40)), ("far_inner", (40, -40 if cy > 0 else 40)),
                              ("far_outer", (40, 40 if cy > 0 else -40))):
            x, y = cx + dx, cy + dy
            r = math.hypot(x, y)
            for h in (15.0, 75.0):
                th2, th3, _, ok = ik_planar(np.array([r]), np.array([h]), PHI_TOPDOWN, d.L1, d.L2, d.L3, d.z0)
                if not bool(ok[0]):
                    raise ValueError(f"{area} {tag} at {h} mm is unreachable for the chosen design")
                out[f"{area}_{tag}_z{h:g}"] = (math.degrees(math.atan2(y, x)), math.degrees(float(th2[0])),
                                                math.degrees(float(th3[0])))
    return out