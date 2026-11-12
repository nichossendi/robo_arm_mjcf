"""
Inverse kinematics of the whole arm: tool position, tool pointing down, gripper aligned with a cube.

`kinematics.ik_planar` solves the vertical plane. This module adds the yaw joint (J1), the roll joint (J5), the joint
windows of the generated model (`cad/arm_parameters.csv`, a 110 degree window per joint) and the reasons a target fails.

Conventions, checked against `sim/robo_arm.xml` by the tests:

  * J1 yaw is atan2(y, x) of the tool point.
  * J2, J3, J4 are the elbow-up planar solution for the tool pitch `phi` (-90 degrees is straight down).
  * With the tool down the jaw axis (from finger B to finger A) points along +y rotated by `yaw - roll`, so a positive
    roll turns the jaws clockwise seen from above. A cube of side 30 mm has faces every 90 degrees, so the jaw axis
    is aligned with a face when `yaw - roll = object_yaw (mod 90 degrees)` and the roll is the representative of
    that class nearest zero, at most 45 degrees (`tool_params.ROLL_RANGE_NEEDED_DEG`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Optional, Tuple

import numpy as np

from . import arm_parameters as AP
from . import kinematics as K

PHI_DOWN = -math.pi / 2.0
JOINT_NAMES = ("J1 yaw", "J2 shoulder", "J3 elbow", "J4 wrist pitch", "J5 wrist roll")

@dataclass(frozen = True)
class IKSolution:
    q: np.ndarray           # (5,) rad, NaN where the target is out of reach
    ok: bool
    reason: str             # "" when ok

class ArmKinematics:
    """Analytic IK and FK of the arm with the joint windows of the generated model."""

    def __init__(self, par: Dict[str, float]):
        self.L1, self.L2, self.L3, self.z0 = (par[k] for k in ("L1", "L2", "L3", "z0"))
        keys = ("j1", "j2", "j3", "j4", "j5")
        self.lo = np.radians([par[f"{k}_range_min"] for k in keys])
        self.hi = np.radians([par[f"{k}_range_max"] for k in keys])

    @classmethod
    def from_csv(cls, path: Path) -> "ArmKinematics":
        return cls(AP.read(path))

    # ------------------------------------------------------------------ roll
    @staticmethod
    def roll_for(yaw: np.ndarray, object_yaw: np.ndarray) -> np.ndarray:
        """Roll (rad) that puts the jaw axis on a face normal of the cube, in [-45, 45] degrees."""
        quarter = math.pi / 2.0
        x = np.asarray(yaw, float) - np.asarray(object_yaw, float)
        return (x + quarter / 2.0) % quarter - quarter / 2.0

    # ------------------------------------------------------------------ solve
    def solve_many(self, xyz: np.ndarray, object_yaw = 0.0, phi: float = PHI_DOWN, tol: float = 1e-9):
        """Vectorised IK. `xyz` is (N, 3) in mm. Returns (q (N, 5) rad, reach_ok (N,), within_limits (N,))."""
        xyz = np.atleast_2d(np.asarray(xyz, float))
        yaw = np.arctan2(xyz[:, 1], xyz[:, 0])
        r = np.hypot(xyz[:, 0], xyz[:, 1])
        th2, th3, th4, reach = K.ik_planar(r, xyz[:, 2], phi, self.L1, self.L2, self.L3, self.z0)
        roll = self.roll_for(yaw, np.broadcast_to(np.asarray(object_yaw, float), yaw.shape))
        q = np.stack([yaw, th2, th3, th4, roll], axis = -1)
        within = reach & np.all((q >= self.lo - tol) & (q <= self.hi + tol), axis = -1)
        return q, reach, within

    def solve(self, xyz, object_yaw: float = 0.0, phi: float = PHI_DOWN) -> IKSolution:
        q, reach, within = self.solve_many(np.asarray(xyz, float)[None, :], object_yaw, phi)
        q = q[0]
        if not reach[0]:
            return IKSolution(q, False, "out of reach")
        if not within[0]:
            bad = [JOINT_NAMES[i] for i in range(5) if not (self.lo[i] - 1e-9 <= q[i] <= self.hi[i] + 1e-9)]
            return IKSolution(q, False, "outside the window of " + ", ".join(bad))
        return IKSolution(q, True, "")

    # ------------------------------------------------------------------ forward
    def fk(self, q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """(tool point mm (3,), tool axis unit vector (3,)) for q = (yaw, th2, th3, th4[, roll])."""
        yaw, th2, th3, th4 = (float(v) for v in q[:4])
        f = K.fk_planar(th2, th3, th4, self.L1, self.L2, self.L3, self.z0)
        r, z = f["tcp"]
        phi = float(f["phi"])
        return (np.array([r * math.cos(yaw), r * math.sin(yaw), z]),
                np.array([math.cos(phi) * math.cos(yaw), math.cos(phi) * math.sin(yaw), math.sin(phi)]))

    def jaw_axis_yaw(self, q: np.ndarray) -> float:
        """World angle (rad) of the jaw axis for a tool-down pose: yaw + 90 degrees - roll."""
        return float(q[0] + math.pi / 2.0 - q[4])