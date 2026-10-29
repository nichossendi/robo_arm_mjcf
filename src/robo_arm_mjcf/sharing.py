"""
Load sharing of two position-controlled servos on one joint (assumption A-11).

Model. Each servo is a proportional position controller whose torque saturates at its usable torque
tau_max once its position error reaches e_sat (degrees):

    tau_i = tau_max * clip(e_i / e_sat, -1, 1)

Both servos are driven by the same command but their rest positions differ by an offset delta (degrees)
because of deadband, backlash and horn-alignment residual. The joint settles where the two torques add up to
the load. The servo with the larger error reaches tau_max first, when the other still has
tau_max * (1 - delta / e_sat). The design limit used here is that no servo may exceed its usable torque (the
meaning of F-03), so the pair can hold

    tau_pair = tau_max * (2 - delta / e_sat),   efficiency = tau_pair / (2 * tau_max) = 1 - delta / (2 * e_sat).

The pair could carry more if the joint were allowed to deflect until both servos saturate. This is excluded
because the deflection would add to the end-point error.

What delta is made of. The shoulder carries gravity in one direction at every task pose (the arm is always in front
of the turret), so both gear trains take up their backlash in the same direction and backlash (A-05) does not add to
delta. What remains is the deadband (A-04, 0 to 1.5 degrees: each servo stops correcting anywhere inside it) plus the
alignment residual left after the two servos are trimmed against each other in software (the ESP32 drives each servo
on its own channel, so each gets its own pulse-width offset). With a residual of 0.5 degrees, delta is 0.5 to 2.0
degrees, nominal 1.0.

What is not known. e_sat is the position error at which a servo reaches its torque limit, a property of its control
loop that no listing gives. Digital servos such as the MG996R are sold on their high holding gain, so the range is
taken as 2.5 to 15 degrees, lower than an analogue servo would need. The range is a judgement, not a measurement.

Idle fight. With no load the two servos still push against each other with delta / (2 e_sat) of their usable torque
each, which draws current and heats them. Both are saturated, the condition that burns servos, when delta reaches
2 e_sat. The trim procedure in docs/DESIGN.md (minimise the idle current of the pair) is what keeps delta small.

The model leaves out any difference in the two servos' actual torque. It is a way to choose a defensible range for
A-11, not a measurement.
"""

from __future__ import annotations

from typing import Dict, List

# Offset between the two servos' rest positions under a one-directional load, degrees: deadband + trim residual.
OFFSET_RANGE_DEG = (0.5, 2.0)
OFFSET_NOMINAL_DEG = 1.0
TRIM_RESIDUAL_DEG = 0.5
# Position error at which a hobby servo reaches its torque limit, degrees. A judgement, not a datasheet value.
SAT_ERROR_RANGE_DEG = (2.5, 15.0)
SAT_ERROR_NOMINAL_DEG = 7.5

# Values written to PROTOCOL.md assumption A-11.
A11_NOMINAL = 0.8
A11_RANGE = (0.6, 0.95)

def sharing_efficiency(offset_deg: float, sat_error_deg: float) -> float:
    """Fraction of the two servos' combined usable torque available before the first one saturates."""
    if sat_error_deg <= 0.0:
        raise ValueError("sat_error_deg must be positive")
    if offset_deg < 0.0:
        raise ValueError("offset_deg must not be negative")
    return max(0.0, 1.0 - offset_deg / (2.0 * sat_error_deg))

def efficiency_range() -> Dict[str, float]:
    """Efficiency at the corners and at the central values of the two input ranges."""
    lo = sharing_efficiency(OFFSET_RANGE_DEG[1], SAT_ERROR_RANGE_DEG[0])   # largest offset, stiffest-limited servo
    hi = sharing_efficiency(OFFSET_RANGE_DEG[0], SAT_ERROR_RANGE_DEG[1])
    mid = sharing_efficiency(OFFSET_NOMINAL_DEG, SAT_ERROR_NOMINAL_DEG)
    return {"min": lo, "central": mid, "max": hi}

def idle_fight_fraction(offset_deg: float, sat_error_deg: float) -> float:
    """Fraction of usable torque each servo spends pushing against the other with no load (1.0 = both saturated)."""
    if sat_error_deg <= 0.0:
        raise ValueError("sat_error_deg must be positive")
    return min(1.0, abs(offset_deg) / (2.0 * sat_error_deg))

def efficiency_table(offsets = (0.5, 1.0, 1.5, 2.0), sat_errors = (2.5, 5.0, 10.0, 15.0)) -> List[Dict[str, float]]:
    rows = []
    for d in offsets:
        row: Dict[str, float] = {"offset_deg": d}
        for e in sat_errors:
            row[f"e_sat_{e:g}"] = round(sharing_efficiency(d, e), 3)
        rows.append(row)
    return rows