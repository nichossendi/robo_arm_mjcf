"""
Reference models of CAD part 2: wrist bracket, gripper body, finger (two of them) and pinion.

Built with CadQuery in the tool frame of `tool_params` (x = u along the tool axis from J4 towards the TCP, y along
the J4 axis, z = w), which is the link frame of the tool: `cad_parts.place_link` puts it on the arm with the tool
angle phi. Gear teeth are not modelled: the pinion is its pitch cylinder and the racks start at the pitch line, so
meshing parts touch without overlap. The Fusion 360 master adds the teeth (module 1, 17 teeth, 20 degree pressure
angle) with a gear add-in.
"""


from __future__ import annotations

from typing import Dict, Tuple

import cadquery as cq

from . import cad_params as P
from . import tool_params as TL
from .cad_parts import box, cut_all, cyl, cyl_y, servo_envelope, union_all
from .tool_params import MICRO, MICRO_BOSS_D, MICRO_PILOT

CLR = P.CLEARANCE
HORN_CLEAR = 2.4      # clearance hole for M2 screws into the horn arm
U, Y, W = (1, 0, 0), (0, 1, 0), (0, 0, 1)

def _plane(origin: Tuple[float, float, float], xdir: Tuple[float, float, float], normal: Tuple[float, float, float]) -> cq.Plane:
    return cq.Plane(origin = cq.Vector(*origin), xDir = cq.Vector(*xdir), normal = cq.Vector(*normal))

def cyl_u(cy: float, cw: float, r: float, u0: float, u1: float) -> cq.Workplane:
    return cyl((u0, cy, cw), U, r, u1 - u0)

def micro_envelope(plane: cq.Plane, with_horn: bool = False) -> cq.Workplane:
    return servo_envelope(plane, with_horn, s = MICRO, boss_d = MICRO_BOSS_D)

# --------------------------------------------------------------------------------------------------------------
# Servo envelopes
# --------------------------------------------------------------------------------------------------------------

def wrist_servo_envelope() -> cq.Workplane:
    """J4 MG90S in the forearm frame: flange on the wrist block's +y face, shaft towards -y, body towards -x."""
    return micro_envelope(_plane((P.L2, TL.WRIST_BLOCK_HALF - MICRO.flange_top_below_lid, 0.0), (1, 0, 0), (0, -1, 0)))

def roll_servo_envelope() -> cq.Workplane:
    """J5 SG90 in the tool frame: shaft along +u on the tool axis, body towards -w."""
    st = TL.tool_stack()
    return micro_envelope(_plane((st["roll_lid"], 0.0, 0.0), W, U))

def gripper_servo_envelope() -> cq.Workplane:
    """Gripper MG90S in the tool frame: shaft along +u on the tool axis, body towards -y."""
    st = TL.tool_stack()
    return micro_envelope(_plane((st["g_lid"], 0.0, 0.0), Y, U))

# --------------------------------------------------------------------------------------------------------------
# Part 5: wrist bracket (J4 output, carries the roll servo)
# --------------------------------------------------------------------------------------------------------------

def wrist_bracket_part() -> cq.Workplane:
    st, wy, m = TL.tool_stack(), TL.wrist_y(), MICRO
    y0, y1 = wy["hub_outer"], wy["hub_inner"]
    hub = cyl_y(0.0, 0.0, TL.BRACKET_HUB_R, y0, y1)
    side = box(0.0, st["roll_plate_bot"], y0, y1, -TL.BRACKET_SIDE_HALF_W, TL.BRACKET_SIDE_HALF_W)
    holes = [hx for hx, _ in m.hole_positions()]                     # roll servo flange holes along w
    w_lo = min(holes) - 3.5
    w_hi = max(max(holes) + 3.5, TL.BRACKET_SIDE_HALF_W)
    y_hi = m.body_w / 2 + CLR + P.MIN_WALL + 1.0
    plate = box(st["roll_plate_top"], st["roll_plate_bot"], y0, y_hi, w_lo, w_hi)
    part = union_all([hub, side, plate])
    cut = [box(st["roll_plate_top"] - 7, st["roll_plate_bot"] + 1, -m.body_w / 2 - CLR, m.body_w / 2 + CLR,
               -m.far_end - CLR, m.shaft_from_end + CLR)]
    for hx in holes:
        cut.append(cyl_u(0.0, hx, MICRO_PILOT / 2, st["roll_plate_top"] - 1, st["roll_plate_bot"] + 1))
    # horn interface on the hub: centre hole and two pilots along the horn arm (horn screws from the horn side)
    cut.append(cyl_y(0.0, 0.0, 1.3, y0 - 1, y1 + 1))
    for d in (-m.horn_screw_r, m.horn_screw_r):
        cut.append(cyl_y(0.0, d, 0.8, y0 - 1, y1 + 1))
    return cut_all(part, cut)

# --------------------------------------------------------------------------------------------------------------
# Part 6: gripper body (J5 output, carries the gripper servo and guides the racks)
# --------------------------------------------------------------------------------------------------------------

def gripper_body_part() -> cq.Workplane:
    """
    Top plate (on the roll horn), servo bay, ledge and rack guide block in one part.

    Assembly path: the gripper servo slides into the bay along -w (the bay is open on both w sides, closed by end
    walls at the two y ends), its lid end passing through a slot in the ledge that is open towards +w, until the
    lid meets the slot end. The flange then sits under the ledge and is screwed to it. The pinion, screwed to the
    horn, is pressed onto the spline from below through the pinion cavity, which runs through the whole block.
    """
    st, gb, m = TL.tool_stack(), TL.guide_block(), MICRO
    yh, wh = gb["y_half"], gb["w_half"]
    hole_y = [hx for hx, _ in m.hole_positions()]                     # servo x maps to +y (body towards -y)
    bay = TL.gripper_bay()
    fl0, fl1, bay_y0, bay_y1 = bay["flange_y0"], bay["flange_y1"], bay["y0"], bay["y1"]
    wall_w = bay["half_w"]                                            # half width of the top plate and the ledge
    top = box(st["roll_out"], st["plate_bot"], bay_y0, bay_y1, -wall_w, wall_w)
    walls = [box(st["plate_bot"] - 0.01, st["guide_top"] + 0.01, y0, y1, -wall_w, wall_w)
             for y0, y1 in ((bay_y0, fl0), (fl1, bay_y1))]
    ledge = box(st["g_flange"], st["ledge_bot"], fl0 - 0.01, fl1 + 0.01, -wall_w, wall_w)
    guide = box(st["guide_top"], st["guide_bot"], -yh, yh, -wh, wh)
    part = union_all([top, ledge, guide] + walls)
    cut = [box(st["g_flange"] - 1, st["ledge_bot"] + 1, -m.far_end - CLR, m.shaft_from_end + CLR,
               bay["slot_w0"], wall_w + 1)]                                  # slot for the servo body, open to +w
    for hy in hole_y:
        cut.append(cyl_u(hy, 0.0, MICRO_PILOT / 2, st["g_flange"] - 1, st["ledge_bot"] + 1))
    # roll horn interface: centre hole for the horn screw head, two pilots for screws driven from the horn side
    cut.append(cyl_u(0.0, 0.0, 3.0, st["roll_out"] - 1, st["plate_bot"] + 1))
    for d in (-m.horn_screw_r, m.horn_screw_r):
        cut.append(cyl_u(d, 0.0, MICRO_PILOT / 2, st["roll_out"] - 1, st["plate_bot"] + 1))
    # pinion cavity through the whole block (pinion, hub and horn are pressed on from below)
    cut.append(cyl_u(0.0, 0.0, gb["pinion_cavity_r"], st["guide_top"] - 1, st["guide_bot"] + 1))
    # rack channels (A on +w, B on -w), floor slots for the finger webs, both open at the block ends
    for s in (1, -1):
        w0, w1 = sorted((s * gb["channel_w0"], s * gb["channel_w1"]))
        cut.append(box(st["channel_0"], st["channel_1"], -yh - 1, yh + 1, w0, w1))
        sw0, sw1 = sorted((s * gb["slot_w0"], s * gb["slot_w1"]))
        cut.append(box(st["channel_1"] - 0.01, st["guide_bot"] + 1, -yh - 1, yh + 1, sw0, sw1))
    # open centre between the channels (lightening)
    cut.append(box(st["guide_top"] - 1, st["guide_bot"] + 1, -yh + TL.GUIDE_WALL, yh - TL.GUIDE_WALL,
                   -gb["centre_w"], gb["centre_w"]))
    return cut_all(part, cut)

def gripper_servo_insertion_path(steps: int = 8, start_w: float = 30.0):
    """Gripper servo envelope at points along its assembly path (slid along -w into the bay)."""
    env = gripper_servo_envelope()
    return [cq.Workplane(obj = env.val().translate(cq.Vector(0, 0, start_w * (1 - k / steps)))) for k in range(steps + 1)]

def pinion_insertion_path(steps: int = 8, start_du: float = 20.0):
    """Pinion at points along its assembly path (pressed along -u from below the block onto the spline)."""
    p = pinion_part()
    return [cq.Workplane(obj = p.val().translate(cq.Vector(start_du * (1 - k / steps), 0, 0))) for k in range(steps + 1)]

# --------------------------------------------------------------------------------------------------------------
# Part 7: finger (two identical parts, finger B is finger A turned 180 degrees about the tool axis)
# --------------------------------------------------------------------------------------------------------------

def finger_part() -> cq.Workplane:
    f, st = TL.finger_geometry(), TL.tool_stack()
    rack = box(f["rack_u0"], f["rack_u1"], f["rack_y0"], f["rack_y1"], f["rack_w0"], f["rack_w1"])
    web = box(f["rack_u1"] - 0.01, f["blade_u0"] + 0.01, f["web_y0"], f["web_y1"], f["web_w0"], f["web_w1"])
    blade = box(f["blade_u0"], f["pad_u0"], f["blade_y0"], f["blade_y1"], f["blade_w0"], f["blade_w1"])
    pad = box(f["pad_u0"] - 0.01, f["blade_u1"], f["blade_y0"], f["blade_y1"], -TL.PAD_HALF_W, TL.PAD_HALF_W)
    return union_all([rack, web, blade, pad])

# --------------------------------------------------------------------------------------------------------------
# Part 8: pinion (pitch cylinder, teeth added in Fusion 360)
# --------------------------------------------------------------------------------------------------------------

def pinion_part() -> cq.Workplane:
    """Gear (pitch cylinder) with a hub on the horn side; the horn screws go through both."""
    st = TL.tool_stack()
    p = cyl_u(0.0, 0.0, TL.pinion_pitch_r(), st["pinion_0"], st["pinion_1"])
    p = p.union(cyl_u(0.0, 0.0, TL.PINION_HUB_R, st["pinion_hub_0"], st["pinion_0"] + 0.01))
    p = p.cut(cyl_u(0.0, 0.0, 1.3, st["pinion_hub_0"] - 1, st["pinion_1"] + 1))
    for d in (-MICRO.horn_screw_r, MICRO.horn_screw_r):
        p = p.cut(cyl_u(d, 0.0, MICRO_PILOT / 2, st["pinion_hub_0"] - 1, st["pinion_1"] + 1))
    return p

PARTS = {"wrist_bracket": wrist_bracket_part, "gripper_body": gripper_body_part, "finger": finger_part,
         "pinion": pinion_part}
PRINT_UP_AXIS = {"wrist_bracket": "Y", "gripper_body": "X", "finger": "Y", "pinion": "X"}

# --------------------------------------------------------------------------------------------------------------
# Assembly of the tool in its frame
# --------------------------------------------------------------------------------------------------------------

def _roll(wp: cq.Workplane, roll_deg: float) -> cq.Workplane:
    return cq.Workplane(obj = wp.val().rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), roll_deg))

def _shift_y(wp: cq.Workplane, dy: float) -> cq.Workplane:
    return cq.Workplane(obj = wp.val().translate(cq.Vector(0, dy, 0)))

def tool_set(roll_deg: float = 0.0, gap: float = None) -> Dict[str, cq.Workplane]:
    """Every tool body in the tool frame at a roll angle and pad gap (default fully open)."""
    g0, g1 = TL.opening_range()
    gap = g1 if gap is None else gap
    if not g0 - 1e-9 <= gap <= g1 + 1e-9:
        raise ValueError(f"gap {gap} outside {g0}..{g1}")
    s = (gap - g0) / 2.0
    fa = _shift_y(finger_part(), s)
    fb = cq.Workplane(obj = fa.val().rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180.0))
    below_roll = {"gripper_body": gripper_body_part(), "gripper_servo": gripper_servo_envelope(),
                  "pinion": pinion_part(), "finger_a": fa, "finger_b": fb}
    out = {"wrist_bracket": wrist_bracket_part(), "roll_servo": roll_servo_envelope()}
    out.update({k: _roll(v, roll_deg) for k, v in below_roll.items()})
    return out

# --------------------------------------------------------------------------------------------------------------
# Mass properties of the tool (everything carried by the wrist bracket) and the wrist pitch torque
# --------------------------------------------------------------------------------------------------------------

def tool_mass_points(roll_deg: float = 0.0, payload_g: float = 50.0) -> Dict[str, Tuple[float, Tuple[float, float, float]]]:
    """
    (mass g, centre (u, y, w)) of each tool body in the tool frame.

    Printed parts use the shell-model printed mass at their solid centroid (an approximation). Servos use the listed
    mass at the centroid of their envelope. The payload sits at the TCP. Fingers at the fully open position.
    """
    from .cad_parts import printed_mass_g
    from .servos import CATALOGUE
    ts = tool_set(roll_deg, None)
    servo_mass = {"roll_servo": CATALOGUE["SG90"].mass_g, "gripper_servo": CATALOGUE["MG90S"].mass_g}
    out = {}
    for name, wp in ts.items():
        c = wp.val().Center()
        m = servo_mass.get(name, None)
        out[name] = (m if m is not None else printed_mass_g(wp), (c.x, c.y, c.z))
    out["payload"] = (payload_g, (P.L3, 0.0, 0.0))
    return out

def wrist_torque_nm(roll_deg: float = 0.0, payload_g: float = 50.0) -> float:
    """Static torque about J4 (N.m) at the top-down pose: gravity along +u, lever along w."""
    g = 9.80665e-3
    return abs(sum(m * g * c[2] for m, c in tool_mass_points(roll_deg, payload_g).values())) / 1000.0