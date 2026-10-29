"""
Design study: sweep link lengths, shoulder height and actuation topology.

A design is 'geometrically feasible' if the arm can reach every sampled pick and
place point at three heights with the tool pointing straight down, within the
servo angular span, the elbow fold limit and the elbow height limit. Among those,
designs are ranked by the largest torque utilisation of any joint (F-03 requires
utilisation <= 1). All inputs are design-stage assumptions, see docs/DESIGN.md.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional

import numpy as np

from .kinematics import ik_planar, span_deg, task_points, to_polar
from .servos import CATALOGUE, V_HIGH
from .statics import (
    PARALLEL_EFFICIENCY, SAFETY_FACTOR, ArmDesign, MassAssumptions, TOPOLOGIES, capacity_nm, joint_torques,
    moving_mass_kg, utilisation, yaw_inertia,
)

HEIGHTS_MM = (15.0, 75.0)            # TCP height: grasp (cube centre) and pre-grasp / carry (cube bottom 60 mm up)
PHI_TOPDOWN = -math.pi / 2           # tool pointing straight down
SPAN_LIMIT_DEG = 120.0               # usable servo span: MG996R datasheet says about 120 deg (listing claims 180), applied to every joint because micro-servo spans are unverified
YAW_SPAN_MARGIN_DEG = 10.0           # keep 5 deg clear at each end of the base-yaw servo travel
ELBOW_FOLD_MAX_DEG = 130.0           # largest |elbow angle| before the links collide (estimate)
ELBOW_MIN_Z_MM = 40.0                # elbow must stay this far above the table (estimate)
REACH_MARGIN = 0.95                  # wrist-to-shoulder distance must stay <= this fraction of L1 + L2 (avoids near-singular poses)
YAW_MOVE_TIME_S = 1.0                # pick-to-place yaw move time for the dynamic yaw check

# Design-rule grid (mm). L <= 140 so a link plus its end bosses fits a 170 mm print volume.
# L3 >= 95 is the estimated height of the wrist-roll servo + gripper stack (checked in CAD).
L12_GRID = tuple(range(100, 141, 5))
L3_GRID = tuple(range(95, 126, 5))
Z0_GRID = tuple(range(60, 121, 10))

@dataclass
class Result:
    design: ArmDesign
    reach_fraction: float
    span2_deg: float
    span3_deg: float
    span4_deg: float
    fold_max_deg: float
    reach_ratio_max: float
    elbow_zmin_mm: float
    tau_shoulder: float
    tau_elbow: float
    tau_wrist: float
    util_shoulder: float
    util_elbow: float
    util_wrist: float
    worst_shoulder_r_mm: float
    worst_shoulder_z_mm: float
    moving_mass_g: float
    yaw_util: float
    geometric_ok: bool

    @property
    def util_max(self) -> float:
        return max(self.util_shoulder, self.util_elbow, self.util_wrist)

    @property
    def torque_ok(self) -> bool:
        return self.util_max <= 1.0

    def row(self) -> Dict[str, object]:
        d = self.design
        return {
            "topology": d.topology, "L1": d.L1, "L2": d.L2, "L3": d.L3, "z0": d.z0,
            "reach_fraction": round(self.reach_fraction, 6),
            "span_shoulder_deg": round(self.span2_deg, 2), "span_elbow_deg": round(self.span3_deg, 2),
            "span_wrist_deg": round(self.span4_deg, 2), "elbow_fold_max_deg": round(self.fold_max_deg, 2),
            "reach_ratio_max": round(self.reach_ratio_max, 4),
            "elbow_zmin_mm": round(self.elbow_zmin_mm, 1),
            "tau_shoulder_Nm": round(self.tau_shoulder, 4), "tau_elbow_Nm": round(self.tau_elbow, 4),
            "tau_wrist_Nm": round(self.tau_wrist, 4),
            "util_shoulder": round(self.util_shoulder, 4), "util_elbow": round(self.util_elbow, 4),
            "util_wrist": round(self.util_wrist, 4), "util_max": round(self.util_max, 4),
            "worst_shoulder_r_mm": round(self.worst_shoulder_r_mm, 1),
            "worst_shoulder_z_mm": round(self.worst_shoulder_z_mm, 1),
            "moving_mass_g": round(self.moving_mass_g, 1), "yaw_dyn_util": round(self.yaw_util, 4),
            "geometric_ok": self.geometric_ok, "torque_ok": self.torque_ok,
        }

def evaluate_design(design: ArmDesign, xy: np.ndarray, heights: Iterable[float] = HEIGHTS_MM,
                    a: MassAssumptions = MassAssumptions(), volts: float = V_HIGH, derate: float = 0.6,
                    sharing: float = PARALLEL_EFFICIENCY) -> Result:
    """
    Evaluate one design over task points xy (mm) at every height, tool pointing down.

    If any target is unreachable, geometry fails and the torque fields are NaN
    (torques over a partial set of poses would be misleading).
    """
    heights = tuple(heights)
    r_pts, yaw = to_polar(xy)
    r = np.tile(r_pts, len(heights))
    z = np.repeat(np.array(heights), len(r_pts))
    th2, th3, th4, ok = ik_planar(r, z, PHI_TOPDOWN, design.L1, design.L2, design.L3, design.z0)
    reach = float(ok.mean())
    mass_g = 1000.0 * moving_mass_kg(design, a, include_payload = False)
    nan = float("nan")
    if reach < 1.0:
        return Result(design = design, reach_fraction = reach, span2_deg = nan, span3_deg = nan, span4_deg = nan,
                      fold_max_deg = nan, reach_ratio_max = nan, elbow_zmin_mm = nan, tau_shoulder = nan, tau_elbow = nan,
                      tau_wrist = nan, util_shoulder = nan, util_elbow = nan, util_wrist = nan, worst_shoulder_r_mm = nan,
                      worst_shoulder_z_mm = nan, moving_mass_g = mass_g, yaw_util = nan, geometric_ok = False)
    tau = joint_torques(design, th2, th3, th4, a)
    taumax = tuple(float(x.max()) for x in tau)
    u = utilisation(design, taumax, volts, derate, sharing)
    i_worst = int(np.argmax(tau[0]))
    elbow_z = design.z0 + design.L1 * np.sin(th2)
    fold = float(np.degrees(np.abs(th3).max()))
    d_wrist = np.sqrt(design.L1 ** 2 + design.L2 ** 2 + 2.0 * design.L1 * design.L2 * np.cos(th3))
    reach_ratio = float(d_wrist.max() / (design.L1 + design.L2))
    spans = (span_deg(th2), span_deg(th3), span_deg(th4))
    # Dynamic yaw check: bang-bang move over the full pick-to-place yaw range.
    dtheta = float(yaw.max() - yaw.min())
    alpha = 4.0 * dtheta / YAW_MOVE_TIME_S ** 2
    inertia = float(yaw_inertia(design, th2, th3, th4, a).max())
    yaw_cap = CATALOGUE["MG996R"].usable_torque_nm(volts, derate)
    yaw_util = SAFETY_FACTOR * inertia * alpha / yaw_cap
    geometric_ok = bool(
        max(spans) <= SPAN_LIMIT_DEG and fold <= ELBOW_FOLD_MAX_DEG and float(elbow_z.min()) >= ELBOW_MIN_Z_MM
        and reach_ratio <= REACH_MARGIN
    )
    return Result(design = design, reach_fraction = reach, span2_deg = spans[0], span3_deg = spans[1], span4_deg = spans[2],
                  fold_max_deg = fold, reach_ratio_max = reach_ratio, elbow_zmin_mm = float(elbow_z.min()),
                  tau_shoulder = taumax[0], tau_elbow = taumax[1], tau_wrist = taumax[2], util_shoulder = u[0],
                  util_elbow = u[1], util_wrist = u[2], worst_shoulder_r_mm = float(r[i_worst]),
                  worst_shoulder_z_mm = float(z[i_worst]), moving_mass_g = mass_g, yaw_util = yaw_util,
                  geometric_ok = geometric_ok)

def yaw_span_deg(xy: np.ndarray) -> float:
    """
    Base-yaw (J1) range in degrees needed to face every point of xy (mm).

    This depends only on where the pick and place areas are, not on the arm design. The extremes are
    at the corners of the areas, so xy must include the corners (task_points does with include_corners).
    """
    _, yaw = to_polar(xy)
    return float(np.degrees(yaw.max() - yaw.min()))

def yaw_ok(xy: np.ndarray) -> bool:
    """True if the yaw range fits the usable servo span with YAW_SPAN_MARGIN_DEG to spare."""
    return yaw_span_deg(xy) <= SPAN_LIMIT_DEG - YAW_SPAN_MARGIN_DEG

def candidate_designs(topologies: Iterable[str] = TOPOLOGIES, l12: Iterable[int] = L12_GRID,
                      l3: Iterable[int] = L3_GRID, z0: Iterable[int] = Z0_GRID) -> List[ArmDesign]:
    return [ArmDesign(float(a), float(b), float(c), float(d), t)
            for t, a, b, c, d in itertools.product(topologies, l12, l12, l3, z0)]

def run_sweep(xy: np.ndarray, designs: Optional[List[ArmDesign]] = None, a: MassAssumptions = MassAssumptions(),
              volts: float = V_HIGH, derate: float = 0.6) -> List[Result]:
    designs = candidate_designs() if designs is None else designs
    return [evaluate_design(d, xy, HEIGHTS_MM, a, volts, derate) for d in designs]

def best_per_topology(results: List[Result], n: int = 5) -> Dict[str, List[Result]]:
    """
    The n geometrically feasible designs with the lowest max utilisation, per topology.

    Ties on utilisation (to 3 decimals) are broken by lower moving mass, then by shorter reach.
    """
    out: Dict[str, List[Result]] = {}
    for t in TOPOLOGIES:
        rows = [r for r in results if r.design.topology == t and r.geometric_ok]
        rows.sort(key = lambda r: (round(r.util_max, 3), r.moving_mass_g, r.design.L1 + r.design.L2))
        out[t] = rows[:n]
    return out

def sensitivity(design: ArmDesign, xy: np.ndarray, derates = (0.4, 0.6, 0.8), volts = (4.8, 5.4, 6.0),
                struct_scales = (1.0, 1.3)) -> List[Dict[str, object]]:
    """Maximum utilisation of a design under each combination of derate, supply voltage and mass scale."""
    rows = []
    for dr, v, k in itertools.product(derates, volts, struct_scales):
        res = evaluate_design(design, xy, HEIGHTS_MM, MassAssumptions(struct_scale = k), v, dr)
        rows.append({"topology": design.topology, "derate": dr, "volts": v, "struct_scale": k,
                     "util_shoulder": round(res.util_shoulder, 6), "util_elbow": round(res.util_elbow, 6),
                     "util_wrist": round(res.util_wrist, 6), "util_max": round(res.util_max, 6),
                     "torque_ok": res.torque_ok})
    return rows

def wrist_tilt_table(design: ArmDesign, tilts_deg = (-90, -75, -60, -45, -30, 0), a: MassAssumptions = MassAssumptions(),
                     volts: float = V_HIGH, derate: float = 0.6) -> List[Dict[str, object]]:
    """Wrist-pitch utilisation versus tool angle (0 = horizontal, -90 = straight down), payload held."""
    rows = []
    for tilt in tilts_deg:
        _, _, t4 = joint_torques(design, 0.0, 0.0, math.radians(tilt), a)
        u = SAFETY_FACTOR * float(t4) / capacity_nm(design, "wrist", volts, derate)
        rows.append({"tool_angle_deg": tilt, "tau_wrist_Nm": round(float(t4), 4), "util_wrist": round(u, 3)})
    return rows

def max_tcp_height_mm(design: ArmDesign, r_mm: float, margin: float = 1.0) -> float:
    """
    Highest TCP height reachable at horizontal distance r_mm with the tool pointing down.

    The wrist may be at most margin * (L1 + L2) from the shoulder axis. Returns NaN if r_mm is beyond that.
    """
    big_d = margin * (design.L1 + design.L2)
    if r_mm > big_d:
        return float("nan")
    return design.z0 + math.sqrt(big_d ** 2 - r_mm ** 2) - design.L3

def select(results: List[Result], topology: str, max_reach_ratio: float = 0.92, max_fold_deg: float = 125.0) -> List[Result]:
    """
    Geometrically feasible designs of a topology with some slack, best (lowest max utilisation) first.
    max_reach_ratio < REACH_MARGIN and max_fold_deg < ELBOW_FOLD_MAX_DEG keep the pick away from
    the boundary of the feasible set, where a small modelling error would make the design infeasible.
    Ties on utilisation (3 decimals) are broken by moving mass, link-length sum, L3, then z0.
    """
    rows = [r for r in results if r.design.topology == topology and r.geometric_ok
            and r.reach_ratio_max <= max_reach_ratio and r.fold_max_deg <= max_fold_deg]
    rows.sort(key = lambda r: (round(r.util_max, 3), r.moving_mass_g, r.design.L1 + r.design.L2, r.design.L3, r.design.z0))
    return rows

def near_optimal_ranges(rows: List[Result], tol: float = 0.05) -> Dict[str, object]:
    """Parameter ranges among designs whose max utilisation is within tol (absolute) of the best in rows."""
    if not rows:
        return {}
    best = min(r.util_max for r in rows)
    near = [r for r in rows if r.util_max <= best + tol]
    rng = lambda f: (min(f(r) for r in near), max(f(r) for r in near))
    return {"n_near_optimal": len(near), "best_util_max": best,
            "L1": rng(lambda r: r.design.L1), "L2": rng(lambda r: r.design.L2),
            "L3": rng(lambda r: r.design.L3), "z0": rng(lambda r: r.design.z0)}

def margin_cost_table(results: List[Result], topology: str, caps = (0.95, 0.92, 0.90, 0.88),
                      max_fold_deg: float = 125.0) -> List[Dict[str, object]]:
    """Best achievable max utilisation as the reach-margin requirement is tightened."""
    out = []
    for cap in caps:
        rows = select(results, topology, cap, max_fold_deg)
        out.append({"topology": topology, "max_reach_ratio": cap, "n_designs": len(rows),
                    "best_util_max": round(rows[0].util_max, 4) if rows else float("nan")})
    return out

def breakeven_derate(result: Result, derate: float = 0.6) -> float:
    """
    Usable-torque fraction (of listed 6 V stall torque) at which the worst joint just meets F-03.
    Utilisation is inversely proportional to the derate, so break-even = derate * util_max.
    """
    return derate * result.util_max