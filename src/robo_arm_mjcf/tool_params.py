"""
CAD part 2 parameters: wrist pitch (J4), wrist roll (J5) and the rack-and-pinion parallel gripper.

Tool frame (all part 2 geometry is built in it). Origin on the J4 axis in the arm plane. +u (the link x axis of the
tool) points along the tool axis from J4 towards the tool centre point (TCP), +y is the J4 axis direction, the same
as the arm's +y, +w = u x y. At the top-down pose (tool angle phi = -90 degrees) +u points down and +w points
radially outward from the base. The TCP is at u = L3 = 130 mm, midway between the finger pads. Joint J5 (roll)
turns everything below the roll servo about +u, the gripper fingers move along +-y at zero roll.

The micro servos (MG90S for wrist pitch and gripper, SG90 for roll) share one outline. Text sources give only part of
it: body 23 x 12 x 26 mm with 32 mm height to the shaft top and 32 mm across the mounting ears (ProtoSupplies SG90
listing); the Neriko listing gives 22.8 x 12.2 x 28.5 mm, and metal-gear versions are reported taller. The design
uses the taller 32 mm. Every other value is a typical value marked PROVISIONAL and must be measured
(`cad/micro_servo_measurements.csv`) before anything is printed.
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Dict, List, Tuple

from . import cad_params as P
from .cad_params import ServoMech
from .servos import CATALOGUE

MICRO = replace(ServoMech(), name = "micro (SG90 / MG90S)",
                body_l = 23.0, body_w = 12.2, overall_h = 32.0,            # text sources (see module docstring)
                boss_h = 6.0, shaft_from_end = 6.0, flange_bottom = 16.0, flange_t = 2.5, flange_len = 32.0,
                hole_spacing_long = 27.5, hole_pair_spacing = 0.0, hole_d = 2.0,
                horn_stack = 2.0, horn_d = 20.0, horn_screw_r = 6.0)      # flange_len from text, the rest PROVISIONAL
MICRO_TEXT_SOURCED = ("body_l", "body_w", "overall_h", "flange_len")
MICRO_BOSS_D = 12.0          # envelope of the gear dome and spline (provisional)
MICRO_PILOT = 1.6            # pilot for the M2 self-tapping screws supplied with micro servos

# Wrist pitch (J4): MG90S in the forearm wrist block, flange on the block's +y face, spline towards -y.
WRIST_BLOCK_HALF = P.HUB_T / 2.0
BRACKET_T = 4.0              # wrist bracket hub and side plate thickness (y)
BRACKET_HUB_R = 11.0         # bracket hub radius around J4 (covers the horn arm envelope)
BRACKET_SIDE_HALF_W = 10.0   # side plate half width (w)

# Wrist roll (J5): SG90 on the bracket's bottom plate, shaft along +u on the tool axis, body along -w.
ROLL_PLATE_U = 44.0          # roll plate's -u face (the roll servo flange seats on it), set by the clearance sweep
ROLL_PLATE_T = 3.0

# Gripper: MG90S on the tool axis, shaft along +u, body along -y, pinion on its horn, two racks along y.
GRIPPER_PLATE_T = 4.0        # top plate screwed to the roll horn
SERVO_CASE_GAP = 1.0         # gripper servo case end below the top plate
LEDGE_T = 3.0                # plate under the gripper servo flange
GRIPPER_WALL_T = 3.0         # end walls of the servo bay (at the two y ends, the bay is open along w)
PINION_MODULE = 1.0
PINION_TEETH = 17
PINION_FACE = 6.0
PINION_SPACER = 1.5          # hub on the pinion between horn and gear: lifts the guide block top wall clear of the
                             # gripper servo spline, so the servo can slide into its bay sideways (along +w)
PINION_HUB_R = 8.0           # hub radius: around the horn screws at 6, clear of the rack bars (which start at u = pinion_0)
ASSEMBLY_CLR_MIN = 0.5       # clearance on an assembly path (servo slid in, pinion passed through the block)
RACK_DEPTH = 10.0            # rack bar size in w, from the pitch line outward
RACK_LEN = 42.0              # rack bar length in y (covers the pinion over the whole travel)
CHANNEL_CLR = 0.3
GUIDE_WALL = 2.5             # top wall, floor and outer walls of the rack guide block (P-02 asks for 2.0)
GUIDE_HALF_LEN = 25.0        # half length of the guide block in y, the channels are open at both ends
RACK_GUIDED_MIN = 30.0       # length of each rack that stays inside the guide block at either end of its travel
WEB_T = 5.0                  # finger web through the floor slot (w)
WEB_LEN = 16.0               # web length along y
FINGER_T = 8.0               # finger blade thickness (y), sized by the finger check below
PAD_HALF_W = 7.0             # pad half width (w), the pad faces are centred on w = 0
PAD_H = 20.0                 # pad height along u, centred on the TCP
GRIP_CLOSED = 20.0           # pad gap when fully closed
GRIP_TRAVEL_DEG = 110.0      # usable pinion rotation: assumed 120 degree travel minus a 10 degree margin (as F-05)

# Requirements on the tool
FINGERTIP_CLEARANCE_MIN = 3.0    # F-07: fingertips above the table at the 15 mm grasp height
BODY_TO_OBJECT_MIN = 5.0         # F-07: gripper body above the object top at the grasp height
OBJECT_SIDE = 30.0               # O1 cube
GRASP_HEIGHT = 15.0              # TCP height above the table at the grasp (object centre)
ROLL_RANGE_NEEDED_DEG = 90.0     # a square object needs at most +-45 degrees of roll to align the fingers

def pinion_pitch_r() -> float:
    return PINION_MODULE * PINION_TEETH / 2.0

def rack_travel() -> float:
    """Travel of each rack (mm) over the usable pinion rotation."""
    return pinion_pitch_r() * math.radians(GRIP_TRAVEL_DEG)

def opening_range() -> Tuple[float, float]:
    return GRIP_CLOSED, GRIP_CLOSED + 2.0 * rack_travel()

def wrist_y(s: ServoMech = None) -> Dict[str, float]:
    """y positions at J4: wrist servo flange on the forearm block's +y face, bracket hub on the horn at -y."""
    s = MICRO if s is None else s  # looked up at call time, so a measured outline (--micro-csv) takes effect
    spline = WRIST_BLOCK_HALF - s.protrusion
    hub_in = spline - s.horn_stack
    return {"spline_top": spline, "hub_inner": hub_in, "hub_outer": hub_in - BRACKET_T,
            "servo_outer": WRIST_BLOCK_HALF + s.below_flange}

def tool_stack(s: ServoMech = None) -> Dict[str, float]:
    """u levels along the tool axis (from J4 towards the TCP)."""
    s = MICRO if s is None else s  # looked up at call time, so a measured outline (--micro-csv) takes effect
    up = ROLL_PLATE_U
    roll_lid = up + s.flange_top_below_lid
    roll_out = roll_lid + s.boss_h + s.horn_stack                  # roll horn face = gripper body top
    plate_bot = roll_out + GRIPPER_PLATE_T
    g_case_top = plate_bot + SERVO_CASE_GAP
    g_lid = g_case_top + s.case_h
    g_flange = g_lid - s.flange_top_below_lid                       # flange's lid-side face seats on the ledge
    g_spline = g_lid + s.boss_h
    pin_hub = g_spline + s.horn_stack                               # pinion hub screwed to the horn
    pin0 = pin_hub + PINION_SPACER
    pin1 = pin0 + PINION_FACE
    ch0, ch1 = pin0 - CHANNEL_CLR, pin1 + CHANNEL_CLR
    guide_top = ch0 - GUIDE_WALL
    guide_bot = ch1 + GUIDE_WALL
    tcp = P.L3
    return {"roll_case_top": up - (s.case_h - s.flange_top_below_lid), "roll_plate_top": up,
            "roll_plate_bot": up + ROLL_PLATE_T, "roll_lid": roll_lid, "roll_out": roll_out,
            "plate_bot": plate_bot, "g_case_top": g_case_top, "g_flange": g_flange, "ledge_bot": g_flange + LEDGE_T,
            "g_lid": g_lid, "g_spline": g_spline, "pinion_hub_0": pin_hub, "pinion_0": pin0, "pinion_1": pin1,
            "pinion_c": (pin0 + pin1) / 2.0, "channel_0": ch0, "channel_1": ch1,
            "guide_top": guide_top, "guide_bot": guide_bot, "pad_0": tcp - PAD_H / 2.0, "tcp": tcp,
            "pad_1": tcp + PAD_H / 2.0, "table": tcp + GRASP_HEIGHT,
            "object_top": tcp - (OBJECT_SIDE - GRASP_HEIGHT)}

def finger_geometry() -> Dict[str, float]:
    """Finger A (pad on the +y side) at the fully closed position, tool frame."""
    r = pinion_pitch_r()
    st = tool_stack()
    y_in = GRIP_CLOSED / 2.0
    y_out = y_in + FINGER_T
    web_w0 = r + (RACK_DEPTH - WEB_T) / 2.0
    return {"rack_w0": r, "rack_w1": r + RACK_DEPTH, "rack_y0": y_out - RACK_LEN, "rack_y1": y_out,
            "rack_u0": st["pinion_0"], "rack_u1": st["pinion_1"],
            "web_w0": web_w0, "web_w1": web_w0 + WEB_T, "web_y0": y_out - WEB_LEN, "web_y1": y_out,
            "blade_y0": y_in, "blade_y1": y_out, "blade_u0": st["guide_bot"], "blade_u1": st["pad_1"],
            "blade_w0": -PAD_HALF_W, "blade_w1": web_w0 + WEB_T, "pad_u0": st["pad_0"]}

def guide_block() -> Dict[str, float]:
    """
    Envelope of the rack guide block and its channels (tool frame, roll 0).

    The channels and the floor slots run through the whole block (open ends): the racks may stand out of the block
    at the ends of their travel as long as RACK_GUIDED_MIN of each stays guided. Between the two channels the block
    is open from top to bottom, keeping an inner wall at each channel and the pinion cavity runs through the whole
    block, so the pinion on its horn is pressed onto the spline from below after the gripper servo is in.
    """
    f = finger_geometry()
    s = rack_travel()
    ch_w0 = f["rack_w0"] - CHANNEL_CLR
    return {"y_half": GUIDE_HALF_LEN, "w_half": f["rack_w1"] + CHANNEL_CLR + GUIDE_WALL,
            "channel_w0": ch_w0, "channel_w1": f["rack_w1"] + CHANNEL_CLR,
            "slot_w0": f["web_w0"] - CHANNEL_CLR, "slot_w1": f["web_w1"] + CHANNEL_CLR,
            "centre_w": ch_w0 - GUIDE_WALL,
            "pinion_cavity_r": max(PINION_MODULE * (PINION_TEETH / 2.0 + 1.0), MICRO.horn_d / 2.0) + ASSEMBLY_CLR_MIN,
            "guided_closed": min(f["rack_y1"], GUIDE_HALF_LEN) - max(f["rack_y0"], -GUIDE_HALF_LEN),
            "guided_open": min(f["rack_y1"] + s, GUIDE_HALF_LEN) - max(f["rack_y0"] + s, -GUIDE_HALF_LEN)}

def gripper_bay() -> Dict[str, float]:
    """
    Servo bay of the gripper body (tool frame, y): flange ends with clearance, end walls, half width in w.

    The bay is closed by end walls at the two y ends and open on both w sides, the gripper servo slides in along -w.
    """
    m = MICRO
    fl0 = -m.far_end + (m.body_l - m.flange_len) / 2.0 - P.CLEARANCE
    fl1 = fl0 + m.flange_len + 2.0 * P.CLEARANCE
    return {"flange_y0": fl0, "flange_y1": fl1, "y0": fl0 - GRIPPER_WALL_T, "y1": fl1 + GRIPPER_WALL_T,
            "half_w": m.body_w / 2.0 + P.CLEARANCE + 3.0, "slot_w0": -(m.body_w / 2.0 + P.CLEARANCE)}

def grip_force_n(efficiency: float = 0.6, derate: float = 0.6, volts: float = 6.0, servo: str = "MG90S") -> float:
    """Normal force per finger: the pinion torque splits between the two racks, F = eff * tau / (2 r)."""
    tau = CATALOGUE[servo].usable_torque_nm(volts, derate)
    return efficiency * tau / (2.0 * pinion_pitch_r() / 1000.0)

def finger_load_cases() -> Dict[str, float]:
    """
    Pad force per finger (N) for the strength checks.

    fatigue: usable torque (derate 0.6) at full gear efficiency, the force each grasp can reach if the servo is
    commanded past contact. static: listed stall torque at full efficiency, the worst the servo can do.
    """
    return {"grip_nominal": grip_force_n(), "fatigue": grip_force_n(1.0, 0.6),
            "static_stall": grip_force_n(1.0, 1.0)}

def finger_stress_mpa() -> Dict[str, float]:
    """
    Bending stress (beam theory) at the blade root and in the web, at the fatigue load.

    Blade: bends about w over its thickness FINGER_T, width = blade width, lever from the guide block floor to the
    pad centre. Web: an in-plane plate of thickness WEB_T and depth WEB_LEN, lever from the rack centre to the pad
    centre. The plane-stress study (`scripts/topology_study.py`) checks the same with stress concentrations.
    """
    f, st = finger_geometry(), tool_stack()
    F = finger_load_cases()["fatigue"]
    b_blade = f["blade_w1"] - f["blade_w0"]
    m_blade = F * (st["tcp"] - st["guide_bot"])
    m_web = F * (st["tcp"] - st["pinion_c"])
    return {"blade_root": 6 * m_blade / (b_blade * FINGER_T ** 2), "web": 6 * m_web / (WEB_T * WEB_LEN ** 2),
            "blade_lever_mm": st["tcp"] - st["guide_bot"], "web_lever_mm": st["tcp"] - st["pinion_c"]}

def tool_checks() -> List[Tuple[str, bool, str]]:
    """Dimensional rules of CAD part 2 that do not need a CAD kernel."""
    out: List[Tuple[str, bool, str]] = []
    st, f, gb = tool_stack(), finger_geometry(), guide_block()
    g0, g1 = opening_range()
    out.append(("F-04: gripper opens to at least 50 mm", g1 >= 50.0,
                f"pad gap {g0:g} closed to {g1:.1f} open (pinion pitch radius {pinion_pitch_r():g} mm, "
                f"{GRIP_TRAVEL_DEG:g} degrees usable rotation, rack travel {rack_travel():.1f} mm each)"))
    out.append(("F-04: closed gap below the object size", g0 < OBJECT_SIDE,
                f"closed gap {g0:g} mm, object {OBJECT_SIDE:g} mm"))
    fn, need = grip_force_n(), _required_grip()
    out.append(("grip force margin at least 2", fn / need >= 2.0,
                f"{fn:.2f} N per finger available (efficiency 0.6, derate 0.6, 6 V) against {need:.2f} N needed: "
                f"margin {fn / need:.1f}"))
    clr = st["table"] - st["pad_1"]
    out.append(("F-07: fingertips above the table at the grasp height", clr >= FINGERTIP_CLEARANCE_MIN - 1e-9,
                f"{clr:.2f} mm (minimum {FINGERTIP_CLEARANCE_MIN:g})"))
    gap = st["object_top"] - st["guide_bot"]
    out.append(("F-07: gripper body above the object top at the grasp height", gap >= BODY_TO_OBJECT_MIN - 1e-9,
                f"{gap:.2f} mm (minimum {BODY_TO_OBJECT_MIN:g})"))
    out.append(("TCP is L3 from the wrist axis", math.isclose(st["tcp"], P.L3),
                f"pad centre at u = {st['tcp']:g} = L3"))
    ok_rack = f["rack_y1"] - RACK_LEN <= -PINION_MODULE * 6 and f["rack_y1"] + rack_travel() - RACK_LEN <= -PINION_MODULE * 6
    out.append(("racks stay engaged over the whole travel", ok_rack,
                f"rack {RACK_LEN:g} mm long covers the pinion contact (y = 0 +- {6 * PINION_MODULE:g}) closed and open"))
    out.append(("racks stay guided over at least RACK_GUIDED_MIN", min(gb["guided_closed"], gb["guided_open"]) >= RACK_GUIDED_MIN,
                f"guided length {gb['guided_closed']:.1f} mm closed, {gb['guided_open']:.1f} mm open "
                f"(block {2 * GUIDE_HALF_LEN:g} mm long, open channels)"))
    walls = min(GUIDE_WALL, gb["slot_w0"] - gb["channel_w0"], gb["channel_w1"] - gb["slot_w1"], ROLL_PLATE_T + 0.0,
                BRACKET_T, GRIPPER_PLATE_T, LEDGE_T, GRIPPER_WALL_T)
    out.append(("tool walls and rack lips at least P-02", walls >= P.MIN_WALL - 1e-9, f"thinnest {walls:.2f} mm"))
    slide = st["guide_top"] - st["g_spline"]
    out.append(("assembly: gripper servo slides into its bay under the guide block", slide >= ASSEMBLY_CLR_MIN - 1e-9,
                f"spline top {slide:.2f} mm below the guide block top wall (minimum {ASSEMBLY_CLR_MIN:g})"))
    tip_r = max(PINION_MODULE * (PINION_TEETH / 2.0 + 1.0), MICRO.horn_d / 2.0)
    out.append(("assembly: pinion and horn pass through the guide block", gb["pinion_cavity_r"] - tip_r >= ASSEMBLY_CLR_MIN - 1e-9,
                f"cavity radius {gb['pinion_cavity_r']:.1f} mm, pinion tip radius "
                f"{PINION_MODULE * (PINION_TEETH / 2.0 + 1.0):.1f} mm, horn radius {MICRO.horn_d / 2.0:.1f} mm"))
    roll_span = 120.0 - 10.0
    out.append(("roll range covers a square object", roll_span >= ROLL_RANGE_NEEDED_DEG,
                f"{ROLL_RANGE_NEEDED_DEG:g} degrees needed (+-45), {roll_span:g} available (120 assumed minus 10)"))
    fs = finger_stress_mpa()
    allow = 3.0
    worst = max(fs["blade_root"], fs["web"])
    out.append(("P-06: finger fatigue margin at least 1.5 (beam estimate)", allow / worst >= 1.5,
                f"blade root {fs['blade_root']:.2f} MPa, web {fs['web']:.2f} MPa at "
                f"{finger_load_cases()['fatigue']:.1f} N per pad; margin {allow / worst:.2f}"))
    return out

def _required_grip() -> float:
    from .gripper import required_normal_force_n
    return required_normal_force_n(mu = 0.3)

def fusion_parameters() -> List[Tuple[str, str, str]]:
    st = tool_stack()
    rows = [
        ("micro_l", f"{MICRO.body_l:g} mm", "micro servo body length (text source)"),
        ("micro_w", f"{MICRO.body_w:g} mm", "micro servo body width (text source)"),
        ("micro_h", f"{MICRO.overall_h:g} mm", "micro servo height to the shaft top (text source, larger of two)"),
        ("micro_boss_h", f"{MICRO.boss_h:g} mm", "PROVISIONAL, measure"),
        ("micro_shaft_from_end", f"{MICRO.shaft_from_end:g} mm", "PROVISIONAL, measure"),
        ("micro_flange_bottom", f"{MICRO.flange_bottom:g} mm", "PROVISIONAL, measure"),
        ("micro_flange_t", f"{MICRO.flange_t:g} mm", "PROVISIONAL, measure"),
        ("micro_hole_dx", f"{MICRO.hole_spacing_long:g} mm", "PROVISIONAL, measure"),
        ("bracket_t", f"{BRACKET_T:g} mm", "wrist bracket hub and side plate thickness"),
        ("roll_plate_u", f"{ROLL_PLATE_U:g} mm", "J4 axis to the roll plate face, along the tool axis"),
        ("pinion_m", f"{PINION_MODULE:g} mm", "pinion module"),
        ("pinion_z", f"{PINION_TEETH:d}", "pinion teeth"),
        ("pinion_face", f"{PINION_FACE:g} mm", "pinion and rack face width"),
        ("pinion_spacer", f"{PINION_SPACER:g} mm", "pinion hub between the horn and the gear"),
        ("rack_len", f"{RACK_LEN:g} mm", "rack bar length"),
        ("finger_t", f"{FINGER_T:g} mm", "finger blade thickness"),
        ("grip_closed", f"{GRIP_CLOSED:g} mm", "pad gap when fully closed"),
        ("guide_bot", f"{st['guide_bot']:.1f} mm", "derived: gripper body bottom along the tool axis"),
    ]
    return rows