"""
One row per episode in a results CSV (requirement R-04) and the configuration hash.

The row holds the seed, the scenario family, the configuration name and its hash, the outcome, the failure category, the secondary metrics
of `docs/PROTOCOL.md` section 6 and the timings. `state_hash` is the R-02 fingerprint of the executed trajectory and the cube's final
state: the same seed, configuration and software give the same hash on the same machine. Wall-clock timings are not part of any hash.
"""

from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path
from typing import Dict, Iterable, List

from . import episode as E
from . import randomisation as RD
from . import system as SY

FIELDS = ("seed", "family", "config", "config_hash", "success", "category", "failed_criteria", "stage", "cycle_s", "place_err_mm",
          "tilt_deg", "saturation", "carry_mm", "pad_table_mm", "grasped", "detected", "perception_err_mm", "yaw_err_deg",
          "max_lag_mm", "state_hash", "perception_s", "planning_s", "episode_wall_s")
TIMING_FIELDS = ("perception_s", "planning_s", "episode_wall_s")
NAN = float("nan")

def config_hash(name: str, par: Dict[str, float]) -> str:
    """
    SHA-256 (first 16 hex digits) of everything that defines the configuration: its name and keyword arguments, the arm and servo
    parameters (`cad/arm_parameters.csv`), the randomisation ranges and limits and the judging constants of the episode runner.
    """
    spec = dict(name = name, kwargs = {k: (list(v) if isinstance(v, tuple) else v) for k, v in SY.CONFIG_KWARGS[name].items()},
                parameters = {k: float(v) for k, v in sorted(par.items())},
                randomisation = dict(ranges = RD.RANGES, limits = RD.LIMITS, stream = RD.STREAM_DR),
                judging = dict(tolerance_xy = E.TOLERANCE_XY_MM, upright = E.UPRIGHT_DEG, rest_lin = E.REST_LIN_MM_S, rest_ang = E.REST_ANG_RAD_S,
                             height = E.HEIGHT_TOL_MM, obstacle = E.OBSTACLE_MOVE_MM, settle = E.SETTLE_AFTER_RELEASE_S, limit = E.EPISODE_LIMIT_S))
    return hashlib.sha256(json.dumps(spec, sort_keys = True).encode()).hexdigest()[:16]

def episode_row(res: SY.SystemResult, config: str, chash: str, wall_s: float = NAN) -> Dict[str, object]:
    o = res.outcome
    ok = res.estimate is not None and res.estimate.ok
    return dict(seed = res.seed, family = res.family, config = config, config_hash = chash, success = int(res.success), category = res.category,
                failed_criteria = " ".join(o.failed) if o else "", stage = res.stage,
                cycle_s = o.cycle_time_s if o else NAN, place_err_mm = o.place_error_mm if o else NAN, tilt_deg = o.tilt_deg if o else NAN,
                saturation = o.saturation if o else NAN, carry_mm = o.carry_offset_mm if o else NAN,
                pad_table_mm = o.pad_table_clearance_mm if o else NAN, grasped = int(bool(o and o.grasped)), detected = int(ok),
                perception_err_mm = res.pos_error_mm if ok else NAN, yaw_err_deg = res.yaw_error_deg if ok else NAN,
                max_lag_mm = o.max_lag_mm if o else NAN, state_hash = o.state_hash if o else "",
                perception_s = res.perception_s, planning_s = res.planning_s, episode_wall_s = wall_s)

def write_rows(path, rows: Iterable[Dict[str, object]]) -> int:
    rows = list(rows)
    Path(path).parent.mkdir(parents = True, exist_ok = True)
    with open(path, "w", newline = "") as f:
        w = csv.DictWriter(f, fieldnames = FIELDS)
        w.writeheader()
        w.writerows(rows)
    return len(rows)

def read_rows(path) -> List[Dict[str, object]]:
    with open(path, newline = "") as f:
        return list(csv.DictReader(f))

def validate(row: Dict[str, object]) -> None:
    """Raise ValueError when a row does not follow the schema (the fields, the category list and the success/category rule)."""
    from .failure import CATEGORIES
    if set(row) != set(FIELDS):
        raise ValueError(f"fields differ from the schema: {sorted(set(row) ^ set(FIELDS))}")
    ok = int(row["success"])
    cat = row["category"]
    if ok and cat:
        raise ValueError("a successful episode has no failure category")
    if not ok and cat not in CATEGORIES:
        raise ValueError(f"unknown failure category {cat!r}")