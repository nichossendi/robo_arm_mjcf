"""
The parameter table of the CAD-to-MuJoCo pipeline (`cad/arm_parameters.csv`).

It plays the part of the Fusion 360 user-parameter export: link lengths, joint axes' heights, the pad and finger
geometry, joint ranges and the servo limits that the placeholder actuators use. `mjcf_build.py` reads only the CSV.

Joint ranges. Each servo's usable window is its travel minus a 10 degree margin (the rule of requirement F-05), 110
degrees for the assumed 120 degree travel, centred on the middle of the range the pick-and-place task uses (the horn is
assumed to be mounted so that this is so). The used range is computed here over the task areas at both heights with the tool pointing down.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Dict, List

import numpy as np

from . import cad_params as P
from . import kinematics as K
from . import tool_params as TL
from .servos import CATALOGUE
from .study import HEIGHTS_MM

WINDOW_DEG = 110.0
SAT_ERROR_DEG = 7.5          # servo position-loop saturation error (a judgement, `docs/DESIGN.md` section 9)
A11_EFFICIENCY = 0.8         # load sharing of the two shoulder servos (assumption A-11, nominal)
PAD_FRICTION = 0.6           # A-07 nominal
DERATE = 0.6                 # A-01 nominal
VOLTS = 6.0
GRIP_EFFICIENCY = 0.6        # rack-and-pinion efficiency (as in tool_params.grip_force_n)
SPEED_FACTOR = 1.0           # A-02 nominal: fraction of the listed no-load speed
QUANT_DEG = 0.5              # A-03 nominal: command quantisation
DEADBAND_DEG = 0.5           # A-04 nominal
BACKLASH_DEG = 0.5           # A-05 nominal
LATENCY_MS = 20.0            # A-06 nominal (mean command-to-motion latency, frame wait included)
FRAME_MS = 20.0              # S-04: servo command frame, 50 Hz
ARMATURE = 0.0005            # A-13: inertia of the servo seen at its output shaft, kg.m2 (a judgement)
FRICTION = 0.1               # A-14: viscous friction as a fraction of the usable torque at the no-load speed (judgement)
COLUMNS = ["name", "value", "unit", "note"]

def used_ranges(n: int = 3000, seed: int = 0) -> Dict[str, tuple]:
    """(min, max) in degrees of the joint angles over the task areas at both heights, tool down."""
    xy = K.task_points(n = n, seed = seed)
    yaw = np.degrees(np.arctan2(xy[:, 1], xy[:, 0]))
    r = np.hypot(xy[:, 0], xy[:, 1])
    lo = {"j1": [yaw.min()], "j2": [], "j3": [], "j4": []}
    hi = {"j1": [yaw.max()], "j2": [], "j3": [], "j4": []}
    for h in HEIGHTS_MM:
        th2, th3, th4, ok = K.ik_planar(r, np.full_like(r, h), -math.pi / 2, P.L1, P.L2, P.L3, P.Z0)
        if not ok.all():
            raise ValueError(f"unreachable targets at height {h}")
        for key, v in (("j2", th2), ("j3", th3), ("j4", th4)):
            lo[key].append(np.degrees(v).min())
            hi[key].append(np.degrees(v).max())
    out = {k: (float(min(lo[k])), float(max(hi[k]))) for k in lo}
    out["j5"] = (-TL.ROLL_RANGE_NEEDED_DEG / 2.0, TL.ROLL_RANGE_NEEDED_DEG / 2.0)
    return out

def parameter_rows() -> List[Dict[str, str]]:
    rows: List[Dict[str, str]] = []

    def add(name, value, unit, note = ""):
        rows.append({"name": name, "value": f"{value:.6g}" if isinstance(value, float) else str(value), "unit": unit, "note": note})

    for n, v in (("L1", P.L1), ("L2", P.L2), ("L3", P.L3), ("z0", P.Z0)):
        add(n, float(v), "mm", "kinematic length (docs/DESIGN.md, docs/CAD_SPEC.md section 1)")
    for j, (lo, hi) in used_ranges().items():
        mid = (lo + hi) / 2.0
        if hi - lo > WINDOW_DEG:
            raise ValueError(f"{j}: used range {hi - lo:.1f} degrees exceeds the {WINDOW_DEG} degree window")
        add(f"{j}_used_min", float(lo), "deg", "task range, tool down")
        add(f"{j}_used_max", float(hi), "deg", "task range, tool down")
        add(f"{j}_range_min", mid - WINDOW_DEG / 2.0, "deg", "usable window (travel 120 minus margin 10), centred on the used range")
        add(f"{j}_range_max", mid + WINDOW_DEG / 2.0, "deg", "")
    g0, g1 = TL.opening_range()
    f = TL.finger_geometry()
    add("finger_travel", TL.rack_travel(), "mm", "each finger, closed to open")
    add("gap_closed", float(g0), "mm")
    add("gap_open", float(g1), "mm")
    add("pad_u0", f["pad_u0"], "mm", "pad start along the tool axis")
    add("pad_u1", f["blade_u1"], "mm", "pad end along the tool axis (finger tip)")
    add("pad_y_inner", f["blade_y0"], "mm", "pad face at the closed gap")
    add("pad_y_outer", f["blade_y1"], "mm")
    add("pad_half_width", TL.PAD_HALF_W, "mm")
    add("pinion_pitch_r", TL.pinion_pitch_r(), "mm")
    add("pad_friction", PAD_FRICTION, "", "A-07 nominal")
    add("servo_sat_error", SAT_ERROR_DEG, "deg", "position-loop saturation error (judgement)")
    add("a11_efficiency", A11_EFFICIENCY, "", "A-11 nominal")
    tau = lambda name: CATALOGUE[name].usable_torque_nm(VOLTS, DERATE)
    add("torque_j1", tau("MG996R"), "N.m", "usable torque, 6 V, derate 0.6")
    add("torque_j2", 2.0 * A11_EFFICIENCY * tau("MG996R"), "N.m", "two servos x load-sharing efficiency")
    add("torque_j3", tau("MG996R"), "N.m")
    add("torque_j4", tau("MG90S"), "N.m")
    add("torque_j5", tau("SG90"), "N.m")
    sp = lambda name: CATALOGUE[name].speed_deg_s(VOLTS) * SPEED_FACTOR
    for j, name in (("j1", "MG996R"), ("j2", "MG996R"), ("j3", "MG996R"), ("j4", "MG90S"), ("j5", "SG90"), ("grip", "MG90S")):
        add(f"speed_{j}", sp(name), "deg/s", f"no-load speed at 6 V times A-02 ({SPEED_FACTOR:g}), the servo output shaft, for the gripper the pinion")
    add("servo_quant", QUANT_DEG, "deg", "A-03 command quantisation (servo shaft angle)")
    add("servo_deadband", DEADBAND_DEG, "deg", "A-04 deadband (servo shaft angle)")
    add("servo_backlash", BACKLASH_DEG, "deg", "A-05 backlash (servo shaft angle)")
    add("servo_latency", LATENCY_MS, "ms", "A-06 mean command-to-motion latency, including half a frame of waiting")
    add("servo_frame", FRAME_MS, "ms", "S-04 command frame: the command is read once per frame")
    add("servo_armature", ARMATURE, "kg.m2", "A-13 inertia of a servo at its output shaft (the gripper racks share the pinion's)")
    add("servo_friction", FRICTION, "", "A-14 viscous friction: fraction of the usable torque reached at the no-load speed")
    add("grip_force_max", GRIP_EFFICIENCY * tau("MG90S") / (TL.pinion_pitch_r() / 1000.0), "N",
        "total rack force from the gripper servo (both racks together) at efficiency 0.6")
    return rows

def write(path: Path) -> Path:
    path.parent.mkdir(parents = True, exist_ok = True)
    with open(path, "w", newline = "", encoding = "utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames = COLUMNS)
        w.writeheader()
        w.writerows(parameter_rows())
    return path

def read(path: Path) -> Dict[str, float]:
    with open(path, newline = "", encoding = "utf-8") as fh:
        return {r["name"]: float(r["value"]) for r in csv.DictReader(fh)}