"""
Actuator candidates for the large joints (J2 shoulder pair and J3 elbow) and their torque margin.

Values are supplier or datasheet claims read on 02/11/2026 (see docs/ACTUATORS.md), none is a measurement. Torque is
taken at 6.0 V, the supply of the design, so the value for a servo rated differently is converted as stated in `note`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List

from .servos import KGCM_TO_NM

DERATE = 0.6          # A-01 nominal
SAFETY = 1.5          # F-03
SHARING = 0.8         # A-11 nominal, two servos on one joint

@dataclass(frozen = True)
class Candidate:
    name: str
    stall_kgcm_6v: float
    mass_g: float
    size_mm: str
    travel_deg: str
    feedback: str
    note: str

    def usable_nm(self, derate: float = DERATE) -> float:
        return derate * self.stall_kgcm_6v * KGCM_TO_NM

CANDIDATES: List[Candidate] = [
    Candidate("MG996R", 11.0, 55.0, "40.7 x 19.7 x 42.9", "about 120", "none",
              "TowerPro datasheet (Cornell ECE copy): 11 kgf.cm at 6 V, stall 2.5 A. The CAD is built around it."),
    Candidate("DS3218", 20.0, 60.0, "40.5 x 20 x 40 (seller page, check the flange drawing)", "180 or 270 (option)", "none",
              "DSSERVO seller page: 21 kg.cm at 5 V and 23.5 kg.cm at 6.8 V. 20 kg.cm is the conservative rated figure used here. "
              "Maximum 6.8 V. Stall current not listed."),
    Candidate("STS3215", 16.5, 55.0, "45.2 x 24.7 x 35", "360, 12-bit encoder", "position (magnetic encoder), serial bus",
              "Feetech datasheet (translated copy, Core Electronics): 16.5 kg.cm at 6 V and 19.5 kg.cm at 7.4 V, the voltage "
              "pairing inferred from the order of the values, stall 2.5 A, backlash 0.5 deg. Not a footprint match for the CAD."),
]

def utilisation(c: Candidate, tau_j2: float, tau_j3: float, derate: float = DERATE) -> Dict[str, float]:
    """F-03 utilisation (SAFETY x torque / usable torque) of a shoulder pair, a single shoulder servo and an elbow servo."""
    u = c.usable_nm(derate)
    return {"shoulder_pair": SAFETY * tau_j2 / (2 * SHARING * u), "shoulder_single": SAFETY * tau_j2 / u,
            "elbow": SAFETY * tau_j3 / u}