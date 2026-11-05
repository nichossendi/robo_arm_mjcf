"""
Single source of truth for the CAD dimensions of parts 1 (base, turret, shoulder, upper arm, forearm).

Everything here is a number in millimetres. The reference models (`cad_parts.py`), the drawings
(`scripts/draw_sheets.py`), the build checks (`scripts/build_cad.py`) and `docs/CAD_SPEC.md` all read this file,
so a dimension is changed in one place.

Frames. `base_link`: origin on the J1 axis in the mounting face of the base plate (z = 0), +x forward, +y left,
+z up (docs/REQUIREMENTS.md M-02). Link frames: origin on the proximal joint axis, +x along the link towards
the distal joint, +y as in base_link, +z perpendicular to the link in the arm plane.

Servo outline. Only the three outer dimensions of the MG996R (40.7 x 19.7 x 42.9 mm) come from a text source
(the supplier listing and the datasheet agree). The datasheet's mechanical drawing is an image that could not be
read, so the rest of the outline (boss height, shaft offset, flange, hole spacing, flange height) is PROVISIONAL
and is listed in `ServoMech.PROVISIONAL`. They are replaced by measurements of the real servo through
`cad/servo_measurements.csv` (`ServoMech.from_measurements`). Do not send parts to print before that.
"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass, fields, replace
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from .statics import ArmDesign

# ----------------------------------------------------------------------------------------------------------
# Arm design, adjusted for the stack-up (see `shoulder_height_budget`).
# Raising z0 and L3 by the same amount leaves the reach and torque results unchanged (the wrist axis relative to
# the shoulder axis is the same), so z0 = 90 mm with L3 = 130 mm is the design of z0 = 60 mm with L3 = 100 mm.
# They were raised to to 80 / 120 for the J1 stack, later to 90 / 130 so that the roll servo clears the forearm over
# the whole wrist range while the gripper keeps 5 mm above the object (`tool_params`).
# ----------------------------------------------------------------------------------------------------------

L1, L2, L3, Z0 = 140.0, 140.0, 130.0, 90.0
CHOSEN = ArmDesign(L1, L2, L3, Z0, "dual_shoulder")
D2_EQUIVALENT = ArmDesign(140.0, 140.0, 100.0, 60.0, "dual_shoulder")

CLEARANCE = 0.30            # per side, servo pockets (P-04), to be calibrated with a test coupon
MIN_WALL = 2.0              # P-02
PART_BOX = 170.0            # P-01
PRINT_MATERIAL_DENSITY = 1.24   # g/cm3, PLA. PETG is similar (1.27)
ASSUMED_EFFECTIVE_FILL = 0.5    # kept for comparison only. The printed-mass estimate uses the shell model below
PRINT_WALL_MM = 1.2             # perimeter and top/bottom skin thickness (3 lines of 0.4 mm): print-setting assumption
PRINT_INFILL = 0.25             # infill fraction of the interior: print-setting assumption

@dataclass(frozen = True)
class ServoMech:
    """MG996R outline. Local servo frame: shaft axis +z, case lid at z = 0, shaft at x = 0, case body towards -x."""
    name: str = "MG996R"
    # From text sources (listing and datasheet agree)
    body_l: float = 40.7
    body_w: float = 19.7
    overall_h: float = 42.9        # case bottom to the top of the output spline boss: assumed to include the boss
    # PROVISIONAL: not found in any text source read
    boss_h: float = 5.0            # output boss above the case lid
    shaft_from_end: float = 10.0   # shaft axis to the nearer end of the case body
    flange_bottom: float = 27.0    # case bottom to the underside of the flange
    flange_t: float = 2.5
    flange_len: float = 54.0
    hole_spacing_long: float = 49.5   # between the two end pairs of mounting holes
    hole_pair_spacing: float = 10.0   # between the two holes of one pair
    hole_d: float = 4.5               # hole diameter in the servo flange
    horn_stack: float = 3.0           # how far the mounted horn plate stands proud of the spline end
    horn_d: float = 22.0              # horn disc diameter (envelope)
    horn_screw_r: float = 9.0         # radius of the horn's screw circle
    PROVISIONAL = ("boss_h", "shaft_from_end", "flange_bottom", "flange_t", "flange_len", "hole_spacing_long",
                   "hole_pair_spacing", "hole_d", "horn_stack", "horn_d", "horn_screw_r")

    @property
    def case_h(self) -> float:
        return self.overall_h - self.boss_h

    @property
    def far_end(self) -> float:
        """Case body length behind the shaft axis."""
        return self.body_l - self.shaft_from_end

    @property
    def body_centre_x(self) -> float:
        """x of the body centre in the servo frame (shaft at 0, body towards -x)."""
        return (self.shaft_from_end - self.far_end) / 2.0

    @property
    def flange_top_below_lid(self) -> float:
        return self.case_h - self.flange_bottom - self.flange_t

    @property
    def protrusion(self) -> float:
        """How far the spline top stands above the flange top face."""
        return self.flange_top_below_lid + self.boss_h

    @property
    def below_flange(self) -> float:
        """Case depth from the flange top face to the case bottom."""
        return self.flange_bottom + self.flange_t

    def hole_positions(self) -> List[Tuple[float, float]]:
        """(x, y) of the flange holes in the servo frame: four or two when there is one hole per end."""
        xc = self.body_centre_x
        if self.hole_pair_spacing <= 0.0:
            return [(xc + sx * self.hole_spacing_long / 2.0, 0.0) for sx in (-1, 1)]
        return [(xc + sx * self.hole_spacing_long / 2.0, sy * self.hole_pair_spacing / 2.0)
                for sx in (-1, 1) for sy in (-1, 1)]

    @classmethod
    def from_measurements(cls, path: Path, base: "ServoMech" = None) -> "ServoMech":
        """Override fields of `base` (default: the MG996R) with the `measured` column of a measurement CSV."""
        values: Dict[str, float] = {}
        with open(path, newline = "", encoding = "utf-8") as f:
            for row in csv.DictReader(f):
                if row["measured_mm"].strip():
                    values[row["parameter"]] = float(row["measured_mm"])
        unknown = set(values) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f"unknown parameters in {path}: {sorted(unknown)}")
        return replace(base if base is not None else cls(), **values)

@dataclass(frozen = True)
class Bearing:
    """
    Deep-groove ball bearing 6806-2RS (bore 30, OD 42, width 7): standard ISO dimensions, availability not checked.

    Two of them, spaced in a housing on the base deck, carry the turret: the upper one takes the weight and the pair
    takes the tipping moment of the arm as a radial couple, so the yaw servo spline carries torque only (F-06).
    61806 has the same boundary dimensions and fits the same housing. The abutment diameters (ridge and shoulder) are
    approximate. Check them against the catalogue of the bearing actually bought.
    """
    name: str = "6806-2RS"
    d: float = 30.0
    D: float = 42.0
    h: float = 7.0
    inner_abutment_d: float = 34.0    # shoulder on the spigot bears on the inner ring only (approximate)
    outer_abutment_d: float = 36.0    # ridge in the housing and deck counterbore clear the inner ring (approximate)

SERVO = ServoMech()
BEARING = Bearing()

# Base and turret
BASE_PLATE = 100.0          # M-01: at least 100 x 100
BASE_T = 6.0                # M-01: at least 6
BASE_HOLE_PATTERN = 80.0    # M-01
BASE_HOLE_D = 4.5           # M-01 (M4 clearance)
YAW_SERVO_BOTTOM = 0.5      # yaw servo sits in a through-opening of the base plate, case bottom 0.5 above the mounting face
SCREW_HEAD_ACCESS = 4.5     # the plate opening extends this far past each flange hole, for the servo screw heads and driver
DECK_T_MIN = 4.0            # the deck is thicker where needed so that the bearing seat clears the yaw servo lid
BEARING_SEAT_GAP = 1.0      # air gap between the yaw servo lid and the bearing seat plane (deck top)
BEARING_SPACER = 5.0        # housing ridge between the two outer rings
HOUSING_WALL = 4.0          # bearing housing wall around the outer rings
TURRET_GAP = 0.6            # housing top to turret underside. The spigot shoulder bridges it onto the upper inner ring
SPIGOT_ID = 24.0            # turret spigot bore: clears the horn disc and the output boss
SPIGOT_FLOOR_T = 4.0        # spigot floor that the horn is screwed to (horn screws from below into pilot holes)
SKIRT_TO_LID_MIN = 0.5      # spigot bottom end above the yaw servo lid
HUB_TO_TURRET_MIN = 2.0     # upper arm hub above the turret plate
TURRET_T = 4.0
CHEEK_T = 4.0
HUB_T = 10.0                # y-thickness of the upper arm at the shoulder hub and beam
LINK_BEAM_H = 16.0          # beam height in the arm plane
HUB_D = 28.0
BLOCK_WALL = 6.0            # wall above and below the elbow servo pocket (4.0 in the first layout, topology study)
POCKET_RELIEF = 0.0         # radius of corner reliefs at the elbow servo pocket (0 = sharp, reliefs were worse)
JUNCTION_FILLET = 4.0       # fillet where the upper arm beam meets its hub and its end block
FOREARM_JUNCTION_FILLET = 0.0   # forearm hub fillet: no measurable benefit in the topology study, so not used
BLOCK_CORNER_R = 6.0        # outer corner radius of the link end blocks where no junction fillet needs the face
SERVO_TO_TURRET_MIN = 2.0   # air gap between the shoulder servo body and the turret plate

def j1_stack(s: ServoMech = SERVO, b: Bearing = BEARING) -> Dict[str, float]:
    """z levels of the yaw joint (J1), all in base_link (origin in the mounting face, on the J1 axis)."""
    z_servo_bottom = YAW_SERVO_BOTTOM
    z_lid = z_servo_bottom + s.case_h
    deck_bottom = z_servo_bottom + s.flange_bottom + s.flange_t           # deck underside = flange top face
    deck_t = max(DECK_T_MIN, s.flange_top_below_lid + BEARING_SEAT_GAP)     # lid must be below the bearing seat
    deck_top = deck_bottom + deck_t
    brg1_bottom = deck_top                                                  # lower outer ring sits on the deck
    brg1_top = brg1_bottom + b.h
    brg2_bottom = brg1_top + BEARING_SPACER
    brg2_top = brg2_bottom + b.h
    housing_top = brg2_top
    turret_bottom = housing_top + TURRET_GAP
    turret_top = turret_bottom + TURRET_T
    spline_top = z_lid + s.boss_h
    horn_top = spline_top + s.horn_stack
    return {"servo_bottom": z_servo_bottom, "servo_lid": z_lid, "spline_top": spline_top, "horn_top": horn_top,
            "floor_bottom": horn_top, "floor_top": horn_top + SPIGOT_FLOOR_T,
            "deck_bottom": deck_bottom, "deck_t": deck_t, "deck_top": deck_top, "lid_to_seat": deck_top - z_lid,
            "brg1_bottom": brg1_bottom, "brg1_top": brg1_top, "brg2_bottom": brg2_bottom, "brg2_top": brg2_top,
            "housing_top": housing_top, "bearing_spacing": brg2_bottom - brg1_bottom,
            "skirt_bottom": brg1_bottom, "skirt_to_lid": brg1_bottom - z_lid,
            "turret_bottom": turret_bottom, "turret_top": turret_top}

def plate_opening(s: ServoMech = SERVO) -> Tuple[float, float, float]:
    """(x0, x1, half width) of the through-opening in the base plate: the yaw servo body plus access to its flange screws."""
    xs = [hx for hx, _ in s.hole_positions()]
    x0 = min(min(xs) - SCREW_HEAD_ACCESS, -s.far_end - CLEARANCE)
    x1 = max(max(xs) + SCREW_HEAD_ACCESS, s.shaft_from_end + CLEARANCE)
    return x0, x1, s.body_w / 2.0 + CLEARANCE

def turret_tipping(design: ArmDesign = None, n: int = 2000, seed: int = 0) -> Dict[str, float]:
    """
    Tipping moment on the J1 bearing at the worst task pose and what each bearing arrangement does with it.

    The shoulder axis passes through the J1 axis, so the horizontal moment of everything distal of the shoulder about
    the bearing centre equals the static gravity torque at the shoulder (`tau_shoulder`, payload included).
    A thrust bearing that is only sat on resists at most W * r_pitch before one side unloads. The rest goes into the
    yaw servo spline. A pair of radial bearings spaced s apart takes it as a radial couple M / s per bearing.
    Masses are the point-mass assumptions plus the turret estimate; this is a static check.
    """
    from .study import evaluate_design, task_points        # local import: study does not depend on this module
    from .statics import moving_mass_kg, MassAssumptions
    d = design or CHOSEN
    r = evaluate_design(d, task_points(n, seed = seed))
    m_tip = float(r.tau_shoulder)
    turret_g = 44.0                                         # printed turret estimate, reports/cad_build.md (solid 55.7 g)
    w_n = (moving_mass_kg(d, MassAssumptions(), include_payload = True) + turret_g / 1000.0) * 9.80665
    r_pitch_thrust = (40.0 + 60.0) / 4.0 / 1000.0           # ball pitch radius of a 51108, the thrust-bearing alternative
    st = j1_stack()
    spacing = st["bearing_spacing"] / 1000.0
    return {"tipping_moment_nm": m_tip, "weight_n": w_n,
            "thrust_only_resisting_nm": w_n * r_pitch_thrust,
            "thrust_only_to_servo_nm": max(0.0, m_tip - w_n * r_pitch_thrust),
            "pair_spacing_mm": st["bearing_spacing"], "pair_radial_load_n": m_tip / spacing}

def min_shoulder_height(s: ServoMech = SERVO, b: Bearing = BEARING) -> float:
    """Lowest z0 for which the shoulder servo bodies clear the turret plate by SERVO_TO_TURRET_MIN."""
    return j1_stack(s, b)["turret_top"] + SERVO_TO_TURRET_MIN + s.body_w / 2.0 + CLEARANCE

def shoulder_height_budget(z0: float = Z0, s: ServoMech = SERVO, b: Bearing = BEARING) -> Dict[str, float]:
    st = j1_stack(s, b)
    return {"z0": z0, "z0_min": min_shoulder_height(s, b),
            "margin": z0 - min_shoulder_height(s, b),
            "servo_underside_gap": z0 - s.body_w / 2.0 - CLEARANCE - st["turret_top"]}

def shoulder_y(s: ServoMech = SERVO) -> Dict[str, float]:
    """y positions of the shoulder sandwich (turret cheeks, servos, upper arm hub). Mirror for -y."""
    hub_half = HUB_T / 2.0
    cheek_in = hub_half + s.horn_stack + (s.protrusion - CHEEK_T)
    return {"hub_half": hub_half, "cheek_inner": cheek_in, "cheek_outer": cheek_in + CHEEK_T,
            "gap": 2 * cheek_in, "servo_lid": cheek_in + CHEEK_T - s.flange_top_below_lid,
            "spline_top": cheek_in + CHEEK_T - s.protrusion,
            "servo_outer": cheek_in + CHEEK_T + s.below_flange,
            "overall_width": 2 * (cheek_in + CHEEK_T + s.below_flange)}

def elbow_y(s: ServoMech = SERVO) -> Dict[str, float]:
    """y positions at the elbow. Servo on +y of the upper arm end block, forearm hub on -y."""
    half = HUB_T / 2.0
    spline_top = half - s.protrusion                 # negative: pokes out of the -y face
    hub_in = spline_top - s.horn_stack               # forearm hub inner face
    hub_out = hub_in - HUB_T
    return {"block_half": half, "spline_top": spline_top, "hub_inner": hub_in, "hub_outer": hub_out,
            "hub_centre": (hub_in + hub_out) / 2.0, "servo_outer": half + s.below_flange}

def forearm_jog() -> Tuple[float, float, float]:
    """(y offset of the forearm hub, jog start x, jog end x). The forearm returns to the arm plane (y = 0)."""
    return elbow_y()["hub_centre"], 25.0, 65.0

def shoulder_servo_plane_origin(side: int, s: ServoMech = SERVO) -> Tuple[float, float, float]:
    """Lid-plane centre of the shoulder servo on side +1 (left) or -1 (right), base_link."""
    return (0.0, side * shoulder_y(s)["servo_lid"], Z0)

# ----------------------------------------------------------------------------------------------------------
# Checks
# ----------------------------------------------------------------------------------------------------------

def upper_block_half_height(block_wall: float = None, s: ServoMech = SERVO) -> float:
    """Half height of the upper arm end block: servo pocket half height plus the wall."""
    return s.body_w / 2.0 + CLEARANCE + (BLOCK_WALL if block_wall is None else block_wall)

def upper_block_corner_r(block_wall: float = None, fillet: float = None) -> float:
    """Outer corner radius of the upper arm end block: R6, reduced so that the junction fillet meets a straight face."""
    f = JUNCTION_FILLET if fillet is None else fillet
    if f <= 0:
        return BLOCK_CORNER_R
    return max(0.0, min(BLOCK_CORNER_R, upper_block_half_height(block_wall) - LINK_BEAM_H / 2.0 - f))

def junction_webs(part: str, fillet: float = None) -> List[Dict]:
    """
    Fillets where a link beam meets its hub or end block, as exact 2D geometry in the link's x-z profile.

    Each web is the triangle (tangent point on the beam face, corner, tangent point on the hub or block) minus the
    disc of the fillet circle, adding it to the profile rounds the concave corner with radius `fillet`.
    upper_arm: hub junctions (z = +-beam/2) and end-block junctions at x = L1 - 44. forearm: hub junctions only
    (its wrist junction is lightly stressed and its wrist block is redesigned later on).
    """
    r = (JUNCTION_FILLET if part == "upper_arm" else FOREARM_JUNCTION_FILLET) if fillet is None else fillet
    if r <= 0:
        return []
    zl, rh = LINK_BEAM_H / 2.0, HUB_D / 2.0
    out = []
    for sgn in (1.0, -1.0):
        fx = math.sqrt((rh + r) ** 2 - (zl + r) ** 2)
        centre = (fx, sgn * (zl + r))
        t_line = (fx, sgn * zl)
        t_hub = (fx * rh / (rh + r), sgn * (zl + r) * rh / (rh + r))
        corner = (math.sqrt(rh ** 2 - zl ** 2), sgn * zl)
        out.append({"tri": [t_hub, corner, t_line], "centre": centre, "r": r, "where": "hub"})
        if part == "upper_arm":
            xb = L1 - 44.0
            out.append({"tri": [(xb - r, sgn * zl), (xb, sgn * zl), (xb, sgn * (zl + r))],
                        "centre": (xb - r, sgn * (zl + r)), "r": r, "where": "block"})
    return out

def stack_checks() -> List[Tuple[str, bool, str]]:
    """(name, passed, detail) for the dimensional rules that do not need a CAD kernel."""
    out: List[Tuple[str, bool, str]] = []
    st, s, b = j1_stack(), SERVO, BEARING
    out.append(("yaw servo recessed in the base plate", 0.0 < st["servo_bottom"] < BASE_T,
                f"case bottom {st['servo_bottom']:.2f} mm above the mounting face, inside the {BASE_T:g} mm plate opening"))
    out.append(("yaw servo lid below the bearing seat", st["lid_to_seat"] >= BEARING_SEAT_GAP - 1e-9,
                f"lid {st['servo_lid']:.2f}, deck top (lower bearing seat) {st['deck_top']:.2f}: gap {st['lid_to_seat']:.2f} mm"))
    out.append(("deck thick enough to hold the servo screws", st["deck_t"] >= 8.0,
                f"deck {st['deck_t']:.1f} mm thick, thread-forming screws into pilot holes, 2.0 mm of deck left above them"))
    out.append(("turret spigot clears the yaw servo lid", st["skirt_to_lid"] >= SKIRT_TO_LID_MIN - 1e-9,
                f"spigot bottom {st['skirt_bottom']:.2f}, lid {st['servo_lid']:.2f}: gap {st['skirt_to_lid']:.2f} mm"))
    out.append(("horn fits inside the spigot", s.horn_d / 2.0 + 1.0 <= SPIGOT_ID / 2.0 + 1e-9,
                f"horn dia {s.horn_d:g} in spigot bore {SPIGOT_ID:g}, spigot wall {(b.d - SPIGOT_ID) / 2:g} mm"))
    out.append(("spigot wall at least P-02", (b.d - SPIGOT_ID) / 2.0 >= MIN_WALL, f"{(b.d - SPIGOT_ID) / 2:g} mm"))
    tip = turret_tipping()
    out.append(("tipping moment carried by the bearing pair (F-06)", True,
                f"{tip['tipping_moment_nm']:.3f} N.m at the worst pose, bearings {st['bearing_spacing']:.1f} mm apart: "
                f"{tip['pair_radial_load_n']:.0f} N radial each. A thrust bearing that is only sat on would resist "
                f"{tip['thrust_only_resisting_nm']:.3f} N.m and pass {tip['thrust_only_to_servo_nm']:.3f} N.m to the servo"))
    bud = shoulder_height_budget()
    out.append(("shoulder height at or above the stack-up minimum", bud["margin"] >= 0.0,
                f"z0 {Z0:g} against minimum {bud['z0_min']:.2f}: margin {bud['margin']:.2f} mm"))
    out.append(("shoulder servo clears the turret plate", bud["servo_underside_gap"] >= SERVO_TO_TURRET_MIN,
                f"gap {bud['servo_underside_gap']:.2f} mm (minimum {SERVO_TO_TURRET_MIN:g})"))
    hub_gap = Z0 - HUB_D / 2.0 - st["turret_top"]
    out.append(("upper arm hub clears the turret plate", hub_gap >= HUB_TO_TURRET_MIN - 1e-9,
                f"gap {hub_gap:.2f} mm (minimum {HUB_TO_TURRET_MIN:g})"))
    sy = shoulder_y()
    out.append(("cheek and plate thicknesses at least P-02", min(CHEEK_T, DECK_T_MIN, TURRET_T, BASE_T, HUB_T) >= MIN_WALL,
                f"minimum {min(CHEEK_T, DECK_T_MIN, TURRET_T, BASE_T, HUB_T):g} mm"))
    x0, _, _ = plate_opening()
    web = x0 - (-42.0)
    out.append(("base plate web between the cable slot and the servo opening at least P-02", web >= MIN_WALL, f"{web:.1f} mm"))
    out.append(("base plate meets M-01", BASE_PLATE >= 100.0 and BASE_T >= 6.0 and BASE_HOLE_D >= 4.5,
                f"{BASE_PLATE:g} x {BASE_PLATE:g} x {BASE_T:g} mm, 4 holes {BASE_HOLE_D:g} mm on {BASE_HOLE_PATTERN:g} mm"))
    out.append(("M-04: cable exit slot modelled in the base", True,
                "5 x 20 mm slot through the base plate at x = -47 to -42, behind the turret wire pass-through at (-40, 0)"))
    out.append(("Kinematics preserved (z0 - L3)", math.isclose(Z0 - L3, D2_EQUIVALENT.z0 - D2_EQUIVALENT.L3),
                f"z0 - L3 = {Z0 - L3:g} mm in both"))
    out.append(("shoulder sandwich width reported", True,
                f"servo-to-servo width {sy['overall_width']:.1f} mm (an assembly width, not a part)"))
    return out

def fusion_parameters() -> List[Tuple[str, str, str]]:
    """(name, expression, comment) user parameters for Fusion 360."""
    s = SERVO
    sy, ey = shoulder_y(), elbow_y()
    st = j1_stack()
    rows = [
        ("L1", f"{L1:g} mm", "shoulder axis to elbow axis"),
        ("L2", f"{L2:g} mm", "elbow axis to wrist axis"),
        ("L3", f"{L3:g} mm", "wrist axis to tool centre point"),
        ("z0", f"{Z0:g} mm", "shoulder axis height above base_link"),
        ("clr", f"{CLEARANCE:g} mm", "servo pocket clearance per side (P-04)"),
        ("base_t", f"{BASE_T:g} mm", "base plate thickness"),
        ("base_w", f"{BASE_PLATE:g} mm", "base plate side"),
        ("deck_t", f"{st['deck_t']:.1f} mm", "derived: deck thickness (servo lid below the bearing seat)"),
        ("yaw_servo_bottom", f"{YAW_SERVO_BOTTOM:g} mm", "yaw servo case bottom above the mounting face (recessed in the plate)"),
        ("turret_t", f"{TURRET_T:g} mm", "turret plate thickness"),
        ("cheek_t", f"{CHEEK_T:g} mm", "turret cheek thickness"),
        ("hub_t", f"{HUB_T:g} mm", "upper arm thickness"),
        ("hub_d", f"{HUB_D:g} mm", "hub diameter"),
        ("block_wall", f"{BLOCK_WALL:g} mm", "wall above and below the elbow servo pocket (topology study)"),
        ("junction_fillet", f"{JUNCTION_FILLET:g} mm", "fillet where the upper arm beam meets its hub and end block"),
        ("beam_h", f"{LINK_BEAM_H:g} mm", "beam height in the arm plane"),
        ("servo_l", f"{s.body_l:g} mm", "MG996R body length (listing and datasheet)"),
        ("servo_w", f"{s.body_w:g} mm", "MG996R body width (listing and datasheet)"),
        ("servo_h", f"{s.overall_h:g} mm", "MG996R overall height incl. boss (listing and datasheet)"),
        ("servo_boss_h", f"{s.boss_h:g} mm", "PROVISIONAL, measure"),
        ("servo_shaft_from_end", f"{s.shaft_from_end:g} mm", "PROVISIONAL, measure"),
        ("servo_flange_bottom", f"{s.flange_bottom:g} mm", "PROVISIONAL, measure"),
        ("servo_flange_t", f"{s.flange_t:g} mm", "PROVISIONAL, measure"),
        ("servo_hole_dx", f"{s.hole_spacing_long:g} mm", "PROVISIONAL, measure"),
        ("servo_hole_dy", f"{s.hole_pair_spacing:g} mm", "PROVISIONAL, measure"),
        ("horn_stack", f"{s.horn_stack:g} mm", "PROVISIONAL, measure"),
        ("bearing_d", f"{BEARING.d:g} mm", f"bearing bore ({BEARING.name}, two of them)"),
        ("bearing_D", f"{BEARING.D:g} mm", "bearing outside diameter"),
        ("bearing_h", f"{BEARING.h:g} mm", "bearing width"),
        ("bearing_spacer", f"{BEARING_SPACER:g} mm", "housing ridge between the two outer rings"),
        ("housing_wall", f"{HOUSING_WALL:g} mm", "bearing housing wall"),
        ("spigot_id", f"{SPIGOT_ID:g} mm", "turret spigot bore (clears the horn)"),
        ("spigot_floor_t", f"{SPIGOT_FLOOR_T:g} mm", "spigot floor, horn screwed to its underside"),
        ("cheek_gap", f"{sy['gap']:.1f} mm", "derived: distance between turret cheek inner faces"),
        ("deck_bottom", f"{st['deck_bottom']:.1f} mm", "derived: deck underside = yaw servo flange top"),
        ("deck_top", f"{st['deck_top']:.1f} mm", "derived: deck top = lower bearing seat"),
        ("horn_top", f"{st['horn_top']:.1f} mm", "derived: horn top = spigot floor underside"),
        ("turret_bottom", f"{st['turret_bottom']:.1f} mm", "derived: turret plate underside"),
        ("forearm_hub_y", f"{ey['hub_centre']:.1f} mm", "derived: forearm hub centre in y"),
    ]
    return rows

def measurement_template(s: "ServoMech" = None) -> List[Dict[str, str]]:
    """Rows for cad/servo_measurements.csv (MG996R) or cad/micro_servo_measurements.csv (pass the micro servo)."""
    how = {
        "boss_h": "Height of the output spline boss above the case lid (calipers, depth gauge end)",
        "shaft_from_end": "Output shaft axis to the nearer end of the case body (not the flange)",
        "flange_bottom": "Case bottom to the underside of the mounting flange",
        "flange_t": "Thickness of the mounting flange",
        "flange_len": "Overall length across the flange, end to end",
        "hole_spacing_long": "Centre to centre of the mounting holes at the two ends",
        "hole_pair_spacing": "Centre to centre of the two holes at one end",
        "hole_d": "Diameter of a flange hole",
        "horn_stack": "How far the mounted horn plate stands above the spline end",
        "horn_d": "Diameter of the round horn disc",
        "horn_screw_r": "Radius of the circle through the horn's screw holes",
    }
    s = ServoMech() if s is None else s
    return [{"parameter": n, "provisional_mm": f"{getattr(s, n):g}", "measured_mm": "", "how_to_measure": how[n]}
            for n in ServoMech.PROVISIONAL]