"""
Failure taxonomy of `docs/PROTOCOL.md` section 7.

Each failed episode gets exactly one category, by an earliest-event rule: the category of the first failure event on the episode
timeline, except that `sim_instability` takes precedence over all the others. An `Events` record holds the time (simulated
seconds) of the first event of each kind or None. Perception and planning happen before the arm moves, so their events carry
negative times: `PERCEPTION_TIME` (the image is taken and the grasp is planned from it) and `PLANNING_TIME` (the search runs).
Physical events carry the simulated time at which they were first seen. Equal times are ordered as the categories of the table.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Dict, Optional, Tuple

CATEGORIES: Tuple[str, ...] = ("sim_instability", "perception_failure", "planning_failure", "collision", "grasp_failure",
                               "drop_in_transit", "placement_error", "timeout", "unclassified")

PERCEPTION_TIME = -2.0
PLANNING_TIME = -1.0
DROP_DISTANCE_MM = 25.0        # a carried cube whose centre is farther than this from the tool point has been lost
LIFT_MIN_MM = 30.0             # the cube centre must be at least this far above its starting height after the lift (PROTOCOL section 7)

@dataclass(frozen = True)
class Events:
    """First time of each failure event or None when it did not occur. Field names are the category names."""
    sim_instability: Optional[float] = None
    perception_failure: Optional[float] = None
    planning_failure: Optional[float] = None
    collision: Optional[float] = None
    grasp_failure: Optional[float] = None
    drop_in_transit: Optional[float] = None
    placement_error: Optional[float] = None
    timeout: Optional[float] = None

    def merged(self, other: "Events") -> "Events":
        """The earlier time of each event of the two records."""
        out = {}
        for f in fields(self):
            a, b = getattr(self, f.name), getattr(other, f.name)
            out[f.name] = b if a is None else a if b is None else min(a, b)
        return Events(**out)

def classify(events: Events) -> str:
    """Category of a failed episode. `unclassified` when no event was recorded (it must stay at zero)."""
    if events.sim_instability is not None:
        return "sim_instability"
    found = [(getattr(events, c), i, c) for i, c in enumerate(CATEGORIES[1:-1]) if getattr(events, c) is not None]
    if not found:
        return "unclassified"
    return min(found)[2]

def count(categories) -> Dict[str, int]:
    """Counts per category in table order, zeros included, for a list of categories of failed episodes."""
    out = {c: 0 for c in CATEGORIES}
    for c in categories:
        out[c] += 1
    return out