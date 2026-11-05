"""
The three plate parts of CAD part 1 as plane-stress problems: upper arm, forearm and turret cheek.

Geometry comes from `cad_params` (the same numbers as `cad_parts`), loads from the point-mass model
(`statics.mass_points`) at the five extreme poses of the design study (`cad_parts.check_poses` without CadQuery).
Each profile is rastered on a grid in its own frame:

* upper arm and forearm: link frame, x along the link, z in the arm plane, extruded 10 mm in y.
* cheek: base_link x-z plane at yaw 0, extruded 4 mm in y. Each cheek carries one shoulder servo, so it takes half
  of the arm load plus that servo's weight.

Non-design regions (kept solid): the horn hubs, the servo blocks and frames around the servo openings and screw holes,
and the cheek root. Everything else inside the envelope of the part may be removed or added by the optimiser.
"""

from __future__ import annotations

import math
from typing import Dict, List, Tuple

import numpy as np

from . import cad_params as P
from . import topopt as T
from .kinematics import ik_planar
from .statics import mass_points
from .study import PHI_TOPDOWN

G = 9.80665e-3          # N per g
HORN_CLAMP_R = 11.0     # supports: the horn disc clamps the hub out to this radius
SCREW_R = 2.2           # M4 clearance hole radius
RING = 1.0              # load ring width around a screw hole

def extreme_poses() -> Dict[str, Tuple[float, float]]:
    """(th2, th3) in radians at the five extreme task poses (same targets as cad_parts.check_poses)."""
    d = P.CHOSEN
    targets = {"near_low": (120.8, 15.0), "near_high": (120.8, 75.0), "far_low": (230.2, 15.0),
               "far_high": (230.2, 75.0), "lift_far": (205.0, 125.0)}
    out = {}
    for name, (r, z) in targets.items():
        th2, th3, _, ok = ik_planar(np.array([r]), np.array([z]), PHI_TOPDOWN, d.L1, d.L2, d.L3, d.z0)
        out[name] = (float(th2[0]), float(th3[0]))
    return out

def _global_points(th2: float, th3: float):
    """Mass (g), link and global (x, z) relative to the shoulder axis of every point mass, payload included."""
    d = P.CHOSEN
    psi = th2 + th3
    out = []
    for m in mass_points(d):
        if m.link == 0:
            x, z = 0.0, 0.0
        elif m.link == 1:
            x, z = m.s_mm * math.cos(th2), m.s_mm * math.sin(th2)
        elif m.link == 2:
            x = d.L1 * math.cos(th2) + m.s_mm * math.cos(psi)
            z = d.L1 * math.sin(th2) + m.s_mm * math.sin(psi)
        else:
            x = d.L1 * math.cos(th2) + d.L2 * math.cos(psi) + m.s_mm * math.cos(PHI_TOPDOWN)
            z = d.L1 * math.sin(th2) + d.L2 * math.sin(psi) + m.s_mm * math.sin(PHI_TOPDOWN)
        out.append((m.mass_kg * 1000.0, m.link, m.label, x, z))
    return out

def joint_wrench(th2: float, th3: float, which: str) -> Tuple[float, float, float, float]:
    """
    Static load (fx, fz, my in the part frame, N and N.mm) that the masses carried by a part put on it and the mass (g).

    upper_arm: everything beyond the elbow plus the elbow servo body, about the elbow axis, in the upper arm frame.
    forearm: everything beyond the wrist plus the wrist servo body, about the wrist axis, in the forearm frame.
    cheek: half of everything beyond the shoulder plus one shoulder servo, about the shoulder axis, base frame.
    """
    d = P.CHOSEN
    psi = th2 + th3
    pts = _global_points(th2, th3)
    if which == "upper_arm":
        sel = [p for p in pts if p[1] >= 2 or p[2] == "elbow servo"]
        cx, cz, ang, share = d.L1 * math.cos(th2), d.L1 * math.sin(th2), th2, 1.0
    elif which == "forearm":
        sel = [p for p in pts if p[1] >= 3 or p[2] == "wrist pitch servo"]
        cx = d.L1 * math.cos(th2) + d.L2 * math.cos(psi)
        cz = d.L1 * math.sin(th2) + d.L2 * math.sin(psi)
        ang, share = psi, 1.0
    elif which == "cheek":
        sel = [p for p in pts if p[1] >= 1]
        cx, cz, ang, share = 0.0, 0.0, 0.0, 0.5
    else:
        raise ValueError(which)
    m = sum(p[0] for p in sel) * share
    fz = -m * G
    my = sum(-(p[3] - cx) * p[0] * G for p in sel) * share
    if which == "cheek":
        servo = next(p for p in pts if p[2].startswith("shoulder servo"))
        m += servo[0]
        fz -= servo[0] * G
    # rotate the force into the part frame (the part frame is the global frame turned by `ang`)
    c, s = math.cos(ang), math.sin(ang)
    fx_l = c * 0.0 + s * fz
    fz_l = -s * 0.0 + c * fz
    return fx_l, fz_l, my, m

def _disk(g: T.Grid, cx: float, cz: float, r: float) -> np.ndarray:
    return np.hypot(g.xc - cx, g.zc - cz) <= r

def _box(g: T.Grid, x0: float, x1: float, z0: float, z1: float, r: float = 0.0) -> np.ndarray:
    """Axis-aligned box on the element centres, with corners rounded to radius r."""
    x, z = g.xc, g.zc
    inside = (x >= x0) & (x <= x1) & (z >= z0) & (z <= z1)
    if r > 0:
        for cx, cz in ((x0 + r, z0 + r), (x1 - r, z0 + r), (x1 - r, z1 - r), (x0 + r, z1 - r)):
            corner = (np.abs(x - cx) <= r) & (np.abs(z - cz) <= r) & ((x - cx) * np.sign(cx - (x0 + x1) / 2) > 0) \
                & ((z - cz) * np.sign(cz - (z0 + z1) / 2) > 0)
            inside &= ~(corner & (np.hypot(x - cx, z - cz) > r))
    return inside

def _webs(g: T.Grid, part: str, fillet: float) -> np.ndarray:
    """Raster of the junction fillets (`cad_params.junction_webs`)."""
    out = np.zeros((g.nx, g.nz), bool)
    x, z = g.xc, g.zc
    for w in P.junction_webs(part, fillet):
        (ax, az), (bx, bz), (cx, cz) = w["tri"]
        d = (bz - cz) * (ax - cx) + (cx - bx) * (az - cz)
        l1 = ((bz - cz) * (x - cx) + (cx - bx) * (z - cz)) / d
        l2 = ((cz - az) * (x - cx) + (ax - cx) * (z - cz)) / d
        tri = (l1 >= 0) & (l2 >= 0) & (1 - l1 - l2 >= 0)
        out |= tri & (np.hypot(x - w["centre"][0], z - w["centre"][1]) > w["r"])
    return out

def _supports_hub(g: T.Grid, cx: float, cz: float, r_hole: float) -> np.ndarray:
    x, z = g.node_xz
    d = np.hypot(x - cx, z - cz)
    nodes = g.node(*np.nonzero((d <= HORN_CLAMP_R) & (d >= r_hole)))
    return np.concatenate([2 * nodes, 2 * nodes + 1])

def _load_cases(g: T.Grid, which: str, holes: List[Tuple[float, float]], centre: Tuple[float, float],
                r_in: float) -> Tuple[np.ndarray, List[str], float]:
    cases, names, mass = [], [], 0.0
    for name, (th2, th3) in extreme_poses().items():
        fx, fz, my, m = joint_wrench(th2, th3, which)
        f = np.zeros(2 * g.n_nodes)
        T.add_wrench(f, g, holes, r_in, r_in + RING, centre, fx, fz, my)
        cases.append(f)
        names.append(name)
        mass = m
    return np.stack(cases, axis = 1), names, mass

def upper_arm(h: float = 0.5, block_wall: float = None, pocket_relief: float = None,
              junction_fillet: float = None) -> Tuple[T.Problem, np.ndarray]:
    """
    Problem and the current design mask (`cad_parts.upper_arm_part`).

    block_wall: wall above and below the elbow servo pocket (default `cad_params.BLOCK_WALL`).
    pocket_relief: radius of circular reliefs at the four pocket corners (default `cad_params.POCKET_RELIEF`, 0 = sharp).
    junction_fillet: fillet radius where the beam meets the hub and the block (default `cad_params.JUNCTION_FILLET`).
    """
    s = P.SERVO
    block_wall = P.BLOCK_WALL if block_wall is None else block_wall
    pocket_relief = P.POCKET_RELIEF if pocket_relief is None else pocket_relief
    zb = s.body_w / 2 + P.CLEARANCE + block_wall
    zmax = max(14.5, math.ceil((zb + 0.01) / 0.5) * 0.5)          # multiple of 0.5 so that grids of 0.5 and 0.25 align
    g = T.make_grid(-14.0, P.L1 + 22.0, -zmax, zmax, h)
    hub = _disk(g, 0, 0, P.HUB_D / 2)
    jf = P.JUNCTION_FILLET if junction_fillet is None else junction_fillet
    block = _box(g, P.L1 - 44.0, P.L1 + 22.0, -zb, zb, P.upper_block_corner_r(block_wall, jf))
    beam = _box(g, 10.0, 100.0, -P.LINK_BEAM_H / 2, P.LINK_BEAM_H / 2)
    holes = [(P.L1 + hx, hz) for hx, hz in s.hole_positions()]
    void = _disk(g, 0, 0, 1.7) | _box(g, P.L1 - s.far_end - P.CLEARANCE, P.L1 + s.shaft_from_end + P.CLEARANCE,
                                      -s.body_w / 2 - P.CLEARANCE, s.body_w / 2 + P.CLEARANCE)
    for hx, hz in holes:
        void |= _disk(g, hx, hz, SCREW_R)
    if pocket_relief > 0:
        for cx in (P.L1 - s.far_end - P.CLEARANCE, P.L1 + s.shaft_from_end + P.CLEARANCE):
            for cz in (-s.body_w / 2 - P.CLEARANCE, s.body_w / 2 + P.CLEARANCE):
                void |= _disk(g, cx, cz, pocket_relief)
    solid = (hub | block) & ~void
    design = ~solid & ~void & (g.xc <= P.L1 - 44.0)           # between the hub and the end block only
    current = (hub | block | beam | _webs(g, "upper_arm", jf)) & ~void
    loads, names, mass = _load_cases(g, "upper_arm", holes, (P.L1, 0.0), SCREW_R)
    zone = _disk(g, 0, 0, HORN_CLAMP_R + T.EXCLUDE_MM)
    for hx, hz in holes:
        zone |= _disk(g, hx, hz, SCREW_R + RING + T.EXCLUDE_MM)
    ring_nodes = np.concatenate([T.ring_nodes(g, hx, hz, SCREW_R, SCREW_R + RING) for hx, hz in holes])
    p = T.Problem("upper_arm", g, P.HUB_T, solid, void, design, _supports_hub(g, 0, 0, 1.7), loads, zone,
                  [(ring_nodes, mass)])
    p.case_names = names
    return p, current

def forearm(h: float = 0.5, junction_fillet: float = None) -> Tuple[T.Problem, np.ndarray]:
    g = T.make_grid(-14.0, P.L2 + 16.0, -14.0, 14.0, h)
    hub = _disk(g, 0, 0, P.HUB_D / 2)
    wrist = _box(g, P.L2 - 24.0, P.L2 + 16.0, -14.0, 14.0, 6.0)
    beam = _box(g, 10.0, P.L2 + 10.0, -P.LINK_BEAM_H / 2, P.LINK_BEAM_H / 2)
    m3 = [(P.L2 + dx, dz) for dx in (-9.0, 9.0) for dz in (-9.0, 9.0)]
    void = _disk(g, 0, 0, 1.7) | _disk(g, P.L2, 0, 4.0)
    for hx, hz in m3:
        void |= _disk(g, hx, hz, 1.7)
    solid = (hub | wrist) & ~void
    design = ~solid & ~void & (g.xc <= P.L2 - 24.0)           # between the hub and the wrist block only
    jf = P.FOREARM_JUNCTION_FILLET if junction_fillet is None else junction_fillet
    current = (hub | wrist | beam | _webs(g, "forearm", jf)) & ~void
    loads, names, mass = _load_cases(g, "forearm", m3, (P.L2, 0.0), 1.7)
    zone = _disk(g, 0, 0, HORN_CLAMP_R + T.EXCLUDE_MM)
    for hx, hz in m3:
        zone |= _disk(g, hx, hz, 1.7 + RING + T.EXCLUDE_MM)
    ring_nodes = np.concatenate([T.ring_nodes(g, hx, hz, 1.7, 1.7 + RING) for hx, hz in m3])
    p = T.Problem("forearm", g, P.HUB_T, solid, void, design, _supports_hub(g, 0, 0, 1.7), loads, zone,
                  [(ring_nodes, mass)])
    p.case_names = names
    return p, current

def cheek(h: float = 0.5, **_) -> Tuple[T.Problem, np.ndarray]:
    s, st = P.SERVO, P.j1_stack()
    z_root, z_top = st["turret_top"], P.Z0 + 22.0
    g = T.make_grid(-46.0, 26.0, z_root, z_top, h)
    current = _box(g, -46.0, 26.0, z_root, z_top, 12.0) | _box(g, -46.0, 26.0, z_root, z_root + 13.0)   # top corners R12
    opening = _box(g, -s.far_end - P.CLEARANCE, s.shaft_from_end + P.CLEARANCE,
                   P.Z0 - s.body_w / 2 - P.CLEARANCE, P.Z0 + s.body_w / 2 + P.CLEARANCE)
    holes = [(hx, P.Z0 + hz) for hx, hz in s.hole_positions()]
    void = opening.copy()
    for hx, hz in holes:
        void |= _disk(g, hx, hz, SCREW_R)
    frame = _box(g, -s.far_end - P.CLEARANCE - 4.0, s.shaft_from_end + P.CLEARANCE + 4.0,
                 P.Z0 - s.body_w / 2 - P.CLEARANCE - 4.0, P.Z0 + s.body_w / 2 + P.CLEARANCE + 4.0)
    bosses = np.zeros_like(frame)
    for hx, hz in holes:
        bosses |= _disk(g, hx, hz, SCREW_R + 4.0)
    root = g.zc <= z_root + 2.0
    solid = (frame | bosses | root) & current & ~void
    current &= ~void
    design = current & ~solid                      # the cheek may only lose material inside its current outline
    x, z = g.node_xz
    fixed_nodes = g.node(*np.nonzero(z <= z_root + 1e-9))
    fixed = np.concatenate([2 * fixed_nodes, 2 * fixed_nodes + 1])
    loads, names, mass = _load_cases(g, "cheek", holes, (0.0, P.Z0), SCREW_R)
    zone = root | (g.zc <= z_root + T.EXCLUDE_MM)
    for hx, hz in holes:
        zone |= _disk(g, hx, hz, SCREW_R + RING + T.EXCLUDE_MM)
    ring_nodes = np.concatenate([T.ring_nodes(g, hx, hz, SCREW_R, SCREW_R + RING) for hx, hz in holes])
    p = T.Problem("cheek", g, P.CHEEK_T, solid, void, design, fixed, loads, zone, [(ring_nodes, mass)])
    p.case_names = names
    return p, current

def beam_variant(p: T.Problem, height: float, x0: float, x1: float) -> np.ndarray:
    """The current design with the link beam changed to `height` (a sizing alternative, no new features)."""
    beam = _box(p.grid, x0, x1, -height / 2, height / 2)
    return (p.solid | beam) & ~p.void

PROBLEMS = {"upper_arm": upper_arm, "forearm": forearm, "cheek": cheek}
# The default design, the baseline of the topology study: 4 mm pocket wall, sharp junctions.
D3 = {"upper_arm": dict(block_wall = 4.0, pocket_relief = 0.0, junction_fillet = 0.0),
        "forearm": dict(junction_fillet = 0.0), "cheek": {}}
BEAM_SPAN = {"upper_arm": (10.0, 100.0), "forearm": (10.0, P.L2 + 10.0)}

# ----------------------------------------------------------------------------------------------------------------
# CAD part 2: the finger blade
# ----------------------------------------------------------------------------------------------------------------

def finger(h: float = 0.5, thickness: float = None) -> Tuple[T.Problem, np.ndarray]:
    """
    Finger blade of finger A in its bending plane: grid x = u (along the tool axis), grid z = y (grip direction).

    The blade hangs from the rack web at the guide block floor and carries the grip force on its pad face. Plate
    thickness (w) = the pad width. The design region lies outside the object (y >= the closed pad face) and below
    the guide block. Load: the fatigue grip force (usable servo torque at full gear efficiency) on the pad face, plus
    half the payload weight at twice gravity along +u. it already is the peak of each grasp, so the dynamic factor
    is 1. The rack and web above the guide floor are not modelled (the root is fixed there). The root is placed at
    the guide block floor moved outward to a whole millimetre of blade length, so that the 0.5 and 0.25 mm grids
    nest (a slightly longer lever, conservative).
    """
    from . import tool_params as TL
    st, f = TL.tool_stack(), TL.finger_geometry()
    t_now = TL.FINGER_T if thickness is None else thickness
    y_in = f["blade_y0"]
    u_root = st["pad_1"] - math.ceil(st["pad_1"] - st["guide_bot"] - 1e-9)
    g = T.make_grid(u_root, st["pad_1"], y_in, y_in + 16.0, h)
    x, z = g.xc, g.zc
    current = (z <= y_in + t_now)
    pad_face = (x >= st["pad_0"]) & (z <= y_in + 1.5)
    root = (x <= u_root + 2.0) & (z <= f["blade_y1"])
    solid = pad_face | root
    void = np.zeros_like(solid)
    design = ~solid
    nx_, nz_ = g.node_xz
    fixed_nodes = g.node(*np.nonzero((nx_ <= u_root + 1e-9) & (nz_ <= f["blade_y1"] + 1e-9)))
    fixed = np.concatenate([2 * fixed_nodes, 2 * fixed_nodes + 1])
    load_nodes = g.node(*np.nonzero((np.abs(nz_ - y_in) < 1e-9) & (nx_ >= st["pad_0"] - 1e-9)))
    F = TL.finger_load_cases()["fatigue"]
    fl = np.zeros((2 * g.n_nodes, 1))
    T.add_force(fl[:, 0], load_nodes, 2 * 0.025 * 9.80665 / 2, F)          # (u, y): half the payload x 2 g, grip
    zone = (x <= u_root + T.EXCLUDE_MM) | ((x >= st["pad_0"] - T.EXCLUDE_MM) & (z <= y_in + T.EXCLUDE_MM))
    p = T.Problem("finger", g, 2 * TL.PAD_HALF_W, solid, void, design, fixed, fl, zone,
                  [(load_nodes, 25.0)], dynamic_factor = 1.0)
    p.case_names = ["grasp"]
    return p, current | solid

def finger_variant(p: T.Problem, thickness: float) -> np.ndarray:
    """The finger blade at another thickness (a sizing alternative)."""
    from . import tool_params as TL
    return (p.grid.zc <= TL.finger_geometry()["blade_y0"] + thickness) | p.solid

PROBLEMS["finger"] = finger
D3["finger"] = {}