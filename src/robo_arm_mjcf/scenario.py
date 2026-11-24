"""
Scenarios of the evaluation protocol (`docs/PROTOCOL.md` section 2) as a pure function of (seed, family).

The generator is `numpy.random.default_rng(SeedSequence([seed, family_id]))`. The protocol does not number the families.
This module fixes S0 = 0, S1 = 1, S2 = 2 (an interpretation, recorded in the amendment log of `docs/PROTOCOL.md` section 12, to be confirmed in the
amendment log before any held-out run).

  S0  the nominal object pose and target, no randomness.
  S1  object position uniform in the pick area, yaw uniform in [0, 90) degrees, target uniform in the place area.
  S2  as S1 plus two cylindrical obstacles (radius 15 mm, height 100 mm) uniform in the corridor x in [100, 200] mm,
      y in [-45, 45] mm, whose surfaces are at least 40 mm from the circle that circumscribes the cube at the object
      position and at the target ("footprint": the half diagonal of the 30 mm cube, 21.2 mm) and not touching each other.
      Draws that violate this are redrawn from the same generator, when 50 obstacle draws fail (the corridor can leave no room when the
      pick and place points are both near its edge) the object and target are redrawn too.

"Object footprint" and "target zone" are not defined further in the protocol. The circumscribed circle of the cube is the reading used here.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

import numpy as np

from . import kinematics as K

FAMILY_ID = {"S0": 0, "S1": 1, "S2": 2}
CUBE_SIDE = 30.0
CUBE_FOOTPRINT_R = CUBE_SIDE * math.sqrt(2.0) / 2.0
OBSTACLE_R = 15.0
OBSTACLE_H = 100.0
OBSTACLE_GAP = 40.0
CORRIDOR_X = (100.0, 200.0)
CORRIDOR_Y = (-45.0, 45.0)
MAX_REDRAWS = 1000
OBSTACLE_TRIES = 50                              # obstacle draws per object/target draw before the whole scenario is redrawn

@dataclass(frozen = True)
class Scenario:
    seed: int
    family: str
    pick_xy: Tuple[float, float]
    yaw: float                                   # rad, cube yaw about z, in [0, pi/2)
    place_xy: Tuple[float, float]
    obstacles: Tuple[Tuple[float, float], ...]   # (x, y) mm of each obstacle axis

def make_scenario(seed: int, family: str) -> Scenario:
    if family not in FAMILY_ID:
        raise ValueError(f"unknown family {family!r}")
    if family == "S0":
        return Scenario(seed, family, K.PICK_CENTRE, 0.0, K.PLACE_CENTRE, ())
    rng = np.random.default_rng(np.random.SeedSequence([seed, FAMILY_ID[family]]))
    half = K.AREA_SIZE / 2.0
    need = OBSTACLE_R + CUBE_FOOTPRINT_R + OBSTACLE_GAP
    for _ in range(MAX_REDRAWS):
        pick = tuple(float(v) for v in np.array(K.PICK_CENTRE) + rng.uniform(-half, half, 2))
        yaw = float(rng.uniform(0.0, math.pi / 2.0))
        place = tuple(float(v) for v in np.array(K.PLACE_CENTRE) + rng.uniform(-half, half, 2))
        if family == "S1":
            return Scenario(seed, family, pick, yaw, place, ())
        for _ in range(OBSTACLE_TRIES):
            obstacles = [(float(rng.uniform(*CORRIDOR_X)), float(rng.uniform(*CORRIDOR_Y))) for _ in range(2)]
            far = all(math.dist(o, c) >= need for o in obstacles for c in (pick, place))
            apart = math.dist(obstacles[0], obstacles[1]) >= 2 * OBSTACLE_R + 5.0
            if far and apart:
                return Scenario(seed, family, pick, yaw, place, tuple(obstacles))
    raise RuntimeError("no admissible scenario found")