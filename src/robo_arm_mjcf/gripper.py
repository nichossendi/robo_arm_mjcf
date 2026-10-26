"""
Gripper sizing checks: jaw opening and grip force for the test cube.

All inputs are design assumptions (see docs/DESIGN.md). Distances in mm, forces
in N, torques in N.m.
"""

from __future__ import annotations

import math

from .servos import CATALOGUE, V_HIGH

G = 9.81

def required_opening_mm(cube_mm: float = 30.0, yaw_err_deg: float = 20.0, pos_err_mm: float = 4.0) -> float:
    """
    Jaw opening needed to close on a cube whose yaw relative to the fingers is off by yaw_err_deg.

    A square of side s rotated by e spans s*(|cos e| + |sin e|) across parallel fingers.
    pos_err_mm is a lateral positioning error allowed on each side.
    """
    e = math.radians(yaw_err_deg)
    return cube_mm * (abs(math.cos(e)) + abs(math.sin(e))) + 2.0 * pos_err_mm

def required_normal_force_n(mass_kg: float = 0.020, accel_ms2: float = 2.0, mu: float = 0.3, safety: float = 2.0) -> float:
    """Normal force per finger so two friction contacts hold the object: 2*mu*N >= m*(g + a)*safety."""
    return mass_kg * (G + accel_ms2) * safety / (2.0 * mu)

def available_normal_force_n(servo: str = "MG90S", volts: float = V_HIGH, derate: float = 0.6,
                             pinion_radius_mm: float = 12.0, efficiency: float = 0.6) -> float:
    """
    Normal force per finger from one servo driving two fingers symmetrically through a pinion.

    The pinion's tangential force splits equally between the two fingers:
    F = efficiency * torque / (2 * radius).
    """
    tau = CATALOGUE[servo].usable_torque_nm(volts, derate)
    return efficiency * tau / (2.0 * pinion_radius_mm / 1000.0)