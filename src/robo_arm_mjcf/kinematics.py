"""
Planar kinematics of the arm in its vertical plane and the task workspace.

Model. After the base yaw joint (J1) rotates the arm to face a target, the rest of
the arm moves in a vertical plane with coordinates (r, z): r is the horizontal
distance from the J1 axis, z is the height above the base mounting face.

  shoulder axis S = (0, z0)
  upper arm   length L1, absolute angle th2 from horizontal (positive = up)
  forearm     length L2, absolute angle psi = th2 + th3
  tool        length L3 from the wrist-pitch axis to the tool centre point (TCP),
              absolute angle phi = psi + th4  (phi = -90 deg means pointing straight down)

Joint angles used by the servos are the relative angles (th2, th3, th4). All
functions accept numpy arrays and broadcast. Units: millimetres and radians.
IK returns the elbow-up solution only (th3 <= 0).
"""

from __future__ import annotations

import math
from typing import Dict, Tuple

import numpy as np

# Task areas, from docs/REQUIREMENTS.md section 3 (initial targets, mm).
PICK_CENTRE = (150.0, -90.0)   # REQUIREMENTS v0.3 (was 180.0 in v0.2)
PLACE_CENTRE = (150.0, 90.0)
AREA_SIZE = 80.0

def fk_planar(th2, th3, th4, L1: float, L2: float, L3: float, z0: float) -> Dict[str, np.ndarray]:
    """Forward kinematics. Returns elbow, wrist and tcp as (r, z) pairs plus phi."""
    th2, th3, th4 = np.broadcast_arrays(np.asarray(th2, float), np.asarray(th3, float), np.asarray(th4, float))
    psi = th2 + th3
    phi = psi + th4
    elbow = np.stack([L1 * np.cos(th2), z0 + L1 * np.sin(th2)], axis = -1)
    wrist = elbow + L2 * np.stack([np.cos(psi), np.sin(psi)], axis = -1)
    tcp = wrist + L3 * np.stack([np.cos(phi), np.sin(phi)], axis = -1)
    return {"elbow": elbow, "wrist": wrist, "tcp": tcp, "phi": phi}

def ik_planar(r, z, phi, L1: float, L2: float, L3: float, z0: float):
    """
    Elbow-up inverse kinematics for a TCP target (r, z) and tool angle phi.

    Returns (th2, th3, th4, ok). Entries where the target is out of reach are NaN
    and ok is False there.
    """
    r, z, phi = np.broadcast_arrays(np.asarray(r, float), np.asarray(z, float), np.asarray(phi, float))
    wr = r - L3 * np.cos(phi)
    wz = z - L3 * np.sin(phi)
    dr = wr
    dz = wz - z0
    d2 = dr * dr + dz * dz
    c3 = (d2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    ok = np.abs(c3) <= 1.0 + 1e-12
    c3c = np.clip(c3, -1.0, 1.0)
    th3 = -np.arccos(c3c)  # elbow up
    gamma = np.arctan2(dz, dr)
    alpha = np.arctan2(L2 * np.sin(th3), L1 + L2 * np.cos(th3))
    th2 = gamma - alpha
    th4 = phi - th2 - th3
    th2 = np.where(ok, th2, np.nan)
    th3 = np.where(ok, th3, np.nan)
    th4 = np.where(ok, th4, np.nan)
    return th2, th3, th4, ok

def _area_points(centre: Tuple[float, float], n: int, rng: np.random.Generator) -> np.ndarray:
    half = AREA_SIZE / 2.0
    xs = rng.uniform(centre[0] - half, centre[0] + half, n)
    ys = rng.uniform(centre[1] - half, centre[1] + half, n)
    return np.stack([xs, ys], axis = -1)

def task_points(n: int = 10000, seed: int = 0, include_corners: bool = True,
                x_centre: float = PICK_CENTRE[0], y_offset: float = PLACE_CENTRE[1]) -> np.ndarray:
    """
    Uniform random (x, y) points over the pick and place areas (n in total).

    The pick area is centred at (x_centre, -y_offset) and the place area at
    (x_centre, +y_offset). Defaults are the docs/REQUIREMENTS.md v0.2 values.

    With include_corners, a deterministic 5x5 grid over each area (including the
    corners and edge mid-points) is appended, because torque and reach extremes
    occur at the corners and random sampling can miss them.
    """
    rng = np.random.default_rng(seed)
    n_pick = n // 2
    pick_c, place_c = (x_centre, -y_offset), (x_centre, y_offset)
    pts = [_area_points(pick_c, n_pick, rng), _area_points(place_c, n - n_pick, rng)]
    if include_corners:
        half = AREA_SIZE / 2.0
        g = np.linspace(-half, half, 5)
        gx, gy = np.meshgrid(g, g)
        for c in (pick_c, place_c):
            pts.append(np.stack([c[0] + gx.ravel(), c[1] + gy.ravel()], axis = -1))
    return np.concatenate(pts, axis = 0)

def to_polar(xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Radius (mm) and yaw angle (rad) of (x, y) points about the J1 axis."""
    return np.hypot(xy[:, 0], xy[:, 1]), np.arctan2(xy[:, 1], xy[:, 0])

def span_deg(angles_rad: np.ndarray) -> float:
    """Total angular range (max - min) in degrees, ignoring NaN. 0 if nothing valid."""
    a = np.asarray(angles_rad, float)
    a = a[np.isfinite(a)]
    if a.size == 0:
        return 0.0
    return float(math.degrees(a.max() - a.min()))