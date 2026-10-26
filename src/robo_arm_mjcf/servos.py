"""
Hobby-servo catalogue, unit conversions and torque derating.

Every torque, speed, mass and size in CATALOGUE comes from the supplier's product
listing (Neriko Electronics), pasted by the author and re-read on the product pages
on 26/10/2026. These are supplier claims, not bench measurements, and hobby-servo
listings are often optimistic. The usable-torque derating (assumption A-01 in
docs/PROTOCOL.md) exists for that reason.

An independent datasheet was checked only for the MG996R (a copy of the TowerPro
datasheet hosted by Cornell ECE, read 26/10/2026). It agrees on mass, size and
torque at 6 V, and differs on three points: travel is about 120 deg (not 180),
speed at 6 V is 0.14 s/60 deg (listing 0.18) and stall current is 2.5 A at 6 V.
The listing values stay in the main fields (they are the slower, more conservative
speed). The datasheet values are in the datasheet_* and *_current_* fields.

Listing issues that must be resolved before relying on the numbers:
  * MG996R: the listing URL says "13kg" but the listing text says 9 / 11 kg.cm
    at 4.8 / 6 V. The text values are used (the lower ones).
  * MG90S: the listing says both "continuous 0-360" and "positional 0-180".
    Continuous-rotation servos cannot do position control. Check the received part.
  * MG90S: no 6 V speed and no dimensions are listed. The 4.8 V speed is used for
    6 V (conservative) and dimensions are left as None (measure the part).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

KGCM_TO_NM = 0.0980665  # 1 kg.cm = 0.0980665 N.m (exact: 1 kgf = 9.80665 N, 1 cm = 0.01 m)
V_LOW = 4.8
V_HIGH = 6.0

@dataclass(frozen = True)
class ServoSpec:
    name: str
    mass_g: float
    stall_kgcm_4v8: float
    stall_kgcm_6v: float
    sec_per_60deg_4v8: float
    sec_per_60deg_6v: Optional[float]  # None = not listed
    span_deg: float
    dims_mm: Optional[Tuple[float, float, float]]  # None = not listed
    gear: str
    source: str
    # Values from an independent datasheet, None where none was checked.
    datasheet_span_deg: Optional[float] = None
    stall_current_a_6v: Optional[float] = None
    running_current_a_6v: Optional[float] = None
    datasheet_source: str = ""

    def _interp(self, v4v8: float, v6v: float, volts: float) -> float:
        if not (V_LOW - 1e-9 <= volts <= V_HIGH + 1e-9):
            raise ValueError(f"supply {volts} V outside the listed range {V_LOW}-{V_HIGH} V")
        frac = (volts - V_LOW) / (V_HIGH - V_LOW)
        return v4v8 + frac * (v6v - v4v8)

    def stall_torque_nm(self, volts: float = V_HIGH) -> float:
        """Listed stall torque in N.m, linearly interpolated between 4.8 V and 6 V."""
        return self._interp(self.stall_kgcm_4v8, self.stall_kgcm_6v, volts) * KGCM_TO_NM

    def usable_torque_nm(self, volts: float = V_HIGH, derate: float = 0.6) -> float:
        """Usable torque = derate x listed stall torque (A-01 nominal derate = 0.6)."""
        if not (0.0 < derate <= 1.0):
            raise ValueError("derate must be in (0, 1]")
        return derate * self.stall_torque_nm(volts)

    def speed_deg_s(self, volts: float = V_HIGH) -> float:
        """No-load speed in deg/s. Falls back to the 4.8 V value if 6 V is not listed."""
        s48 = 60.0 / self.sec_per_60deg_4v8
        s6 = 60.0 / self.sec_per_60deg_6v if self.sec_per_60deg_6v else s48
        return self._interp(s48, s6, volts)

_SRC = "Neriko Electronics listing, re-read on the product page 26/10/2026 (unverified supplier claim)"
_MG996R_DS = ("TowerPro MG996R datasheet (copy hosted by Cornell ECE), read 26/10/2026: 9.4/11 kgf.cm at 4.8/6 V, "
              "0.17/0.14 s/60 deg, operating angle about 120 deg, stall 2.5 A and running 900 mA at 6 V")

CATALOGUE = {
    "MG996R": ServoSpec("MG996R", 55.0, 9.0, 11.0, 0.19, 0.18, 180.0, (40.7, 19.7, 42.9), "metal", _SRC,
                        datasheet_span_deg = 120.0, stall_current_a_6v = 2.5, running_current_a_6v = 0.9,
                        datasheet_source = _MG996R_DS),
    "SG90": ServoSpec("SG90", 10.5, 2.0, 2.2, 0.09, 0.08, 180.0, (22.8, 12.2, 28.5), "plastic", _SRC),
    "MG90S": ServoSpec("MG90S", 13.4, 1.8, 2.2, 0.10, None, 180.0, None, "metal", _SRC),
}