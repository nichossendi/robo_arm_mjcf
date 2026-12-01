"""
Cube and obstacle poses from the rendered overhead image.

Input is an RGB image rendered by MuJoCo from the camera of `scene.build_scene`, with Gaussian noise (A-10), ground truth is not
read. Marked objects: a red cube and blue cylinders on a beige table (a real set-up would mark them the same way).

  1. Colour classes from saturation and dominant channel, restricted to the image of the work area. Connected blobs.
  2. Model fit by silhouette. The object models are known: a cube of 30 mm and cylinders of 15 mm radius and 100 mm height. The
     silhouette of a convex object under perspective is the convex hull of its projected vertices, so the side faces that the camera
     sees away from the optical axis are explained by the model instead of biasing a centroid. The pose that minimises the squared
     difference between a soft silhouette (one pixel wide edge) and the blob is found with Nelder-Mead from several starting yaws.
  3. A blob of obstacle colour that one cylinder explains badly is fitted with two (cylinders overlap in the image).

The estimator projects with `camera.Camera.perturbed(error)`: the calibration residual of A-09, so that the effect of a wrong
extrinsic calibration is part of the result. The intrinsics are taken as exact. The yaw of the cube is defined modulo 90 degrees and
returned in [0, 90) degrees.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import mujoco
import numpy as np

from . import camera as C
from . import scene as SC
from .scenario import CUBE_SIDE, OBSTACLE_H, OBSTACLE_R

NOISE_SIGMA_NOMINAL = 2.0                       # A-10, grey levels of 255
ROI_MM = ((80.0, 220.0), (-160.0, 160.0), (0.0, 110.0))     # x, y, z limits of what the image is searched for
MIN_BLOB_PX = 120
SATURATION_MIN = 0.7
DOMINANCE_MIN = 0.12
TWO_CYLINDER_COST = 0.06                        # cost per blob pixel above which a second cylinder is tried
TWO_CYLINDER_GAIN = 0.6                         # and kept when the cost falls below this fraction of the one-cylinder cost
MAX_OBSTACLES_PER_BLOB = 2

# ---------------------------------------------------------------------------------------------------------------- image

def render_rgb(model: mujoco.MjModel, data: mujoco.MjData, camera: str = SC.CAMERA_NAME, size = SC.CAMERA_SIZE) -> np.ndarray:
    """RGB uint8 image (height, width, 3) of the named camera."""
    w, h = size
    r = mujoco.Renderer(model, h, w)
    try:
        r.update_scene(data, camera = camera)
        img = r.render().copy()
    finally:
        try:
            r.close()
        except Exception:                                    # the software EGL context raises on release, nothing is left to free
            r._gl_context = None
    return img

def add_noise(img: np.ndarray, sigma: float, rng: np.random.Generator) -> np.ndarray:
    """Gaussian pixel noise of standard deviation `sigma` grey levels (of 255), clipped and rounded (A-10)."""
    if sigma <= 0:
        return img
    return np.clip(np.rint(img.astype(float) + rng.normal(0.0, sigma, img.shape)), 0, 255).astype(np.uint8)

def colour_masks(img: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """(cube mask, obstacle mask): saturated pixels whose dominant channel is red (cube) or blue (obstacle)."""
    f = img.astype(float) / 255.0
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    mx, mn = f.max(axis = 2), f.min(axis = 2)
    sat = (mx - mn) / np.maximum(mx, 1e-6)
    sat_ok = sat > SATURATION_MIN
    cube = sat_ok & (r - np.maximum(g, b) > DOMINANCE_MIN)
    obstacle = sat_ok & (b - np.maximum(r, g) > DOMINANCE_MIN)
    return cube, obstacle

def roi_box(cam: C.Camera) -> Tuple[int, int, int, int]:
    """Pixel box (u0, u1, v0, v1) that contains the image of the work area."""
    (x0, x1), (y0, y1), (z0, z1) = ROI_MM
    corners = np.array([(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float)
    uv = cam.project(corners)
    return (max(0, int(uv[:, 0].min())), min(cam.width, int(uv[:, 0].max()) + 1),
            max(0, int(uv[:, 1].min())), min(cam.height, int(uv[:, 1].max()) + 1))

def blobs(mask: np.ndarray, min_px: int = MIN_BLOB_PX) -> List[np.ndarray]:
    """8-connected components of a boolean mask as (n, 2) arrays of (u, v) pixel indices, largest first."""
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype = bool)
    out = []
    for v0, u0 in zip(*np.nonzero(mask)):
        if seen[v0, u0]:
            continue
        stack = [(v0, u0)]
        seen[v0, u0] = True
        pts = []
        while stack:
            v, u = stack.pop()
            pts.append((u, v))
            for dv in (-1, 0, 1):
                for du in (-1, 0, 1):
                    vv, uu = v + dv, u + du
                    if 0 <= vv < h and 0 <= uu < w and mask[vv, uu] and not seen[vv, uu]:
                        seen[vv, uu] = True
                        stack.append((vv, uu))
        if len(pts) >= min_px:
            out.append(np.array(pts))
    return sorted(out, key = len, reverse = True)

# ------------------------------------------------------------------------------------------------------------ silhouette

def convex_hull(points: np.ndarray) -> np.ndarray:
    """Convex hull (monotone chain), counter-clockwise in the algebraic sense, without repeated end point."""
    pts = sorted(map(tuple, points))
    if len(pts) <= 2:
        return np.array(pts)

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h
    lower, upper = half(pts), half(reversed(pts))
    return np.array(lower[:-1] + upper[:-1])

def soft_coverage(poly: np.ndarray, pu: np.ndarray, pv: np.ndarray) -> np.ndarray:
    """Coverage in [0, 1] of the pixels (centres pu, pv) by a convex polygon: 0.5 on the edge, one pixel wide transition."""
    a = poly
    b = np.roll(poly, -1, axis = 0)
    e = b - a
    norm = np.hypot(e[:, 0], e[:, 1])
    sd = np.full(pu.shape, np.inf)
    for i in range(len(a)):
        d = (-e[i, 1] * (pu - a[i, 0]) + e[i, 0] * (pv - a[i, 1])) / norm[i]
        sd = np.minimum(sd, d)
    return np.clip(sd + 0.5, 0.0, 1.0)

def cube_hull(cam: C.Camera, x: float, y: float, yaw: float) -> np.ndarray:
    h = CUBE_SIDE / 2.0
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(x + c * a - s * b, y + s * a + c * b, z) for a in (-h, h) for b in (-h, h) for z in (0.0, CUBE_SIDE)]
    return convex_hull(cam.project(np.array(pts)))

_CIRCLE = np.stack([np.cos(np.linspace(0, 2 * math.pi, 16, endpoint = False)), np.sin(np.linspace(0, 2 * math.pi, 16, endpoint = False))], 1)

def cylinder_hull(cam: C.Camera, x: float, y: float) -> np.ndarray:
    ring = OBSTACLE_R * _CIRCLE
    pts = np.concatenate([np.column_stack([x + ring[:, 0], y + ring[:, 1], np.full(16, z)]) for z in (0.0, OBSTACLE_H)])
    return convex_hull(cam.project(pts))

def nelder_mead(f, x0, step, iters: int):
    """Minimal Nelder-Mead, returns (x, f(x))."""
    n = len(x0)
    sim = [np.array(x0, float)] + [np.array(x0, float) + np.eye(n)[i] * step[i] for i in range(n)]
    fs = [f(p) for p in sim]
    for _ in range(iters):
        order = np.argsort(fs)
        sim, fs = [sim[i] for i in order], [fs[i] for i in order]
        cen = np.mean(sim[:-1], axis = 0)
        xr = cen + (cen - sim[-1])
        fr = f(xr)
        if fr < fs[0]:
            xe = cen + 2.0 * (cen - sim[-1])
            fe = f(xe)
            sim[-1], fs[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < fs[-2]:
            sim[-1], fs[-1] = xr, fr
        else:
            xc = cen + 0.5 * ((xr if fr < fs[-1] else sim[-1]) - cen)
            fc = f(xc)
            if fc < min(fr, fs[-1]):
                sim[-1], fs[-1] = xc, fc
            else:
                sim = [sim[0]] + [sim[0] + 0.5 * (p - sim[0]) for p in sim[1:]]
                fs = [fs[0]] + [f(p) for p in sim[1:]]
        if max(np.abs(sim[i] - sim[0]).max() for i in range(1, n + 1)) < 1e-3:
            break
    i = int(np.argmin(fs))
    return sim[i], fs[i]

def _grid(pix: np.ndarray, pad: int = 6):
    """Crop grid around a blob: pixel-centre coordinates (pu, pv) and the blob as a 0/1 image."""
    u0, v0 = pix.min(axis = 0) - pad
    u1, v1 = pix.max(axis = 0) + pad + 1
    pu, pv = np.meshgrid(np.arange(u0, u1) + 0.5, np.arange(v0, v1) + 0.5)
    m = np.zeros(pu.shape)
    m[pix[:, 1] - v0, pix[:, 0] - u0] = 1.0
    return pu, pv, m

def fit_cube(cam: C.Camera, pix: np.ndarray) -> Tuple[float, float, float, float]:
    """(x mm, y mm, yaw rad in [0, pi/2), cost per blob pixel) of the cube whose silhouette best explains the blob."""
    pu, pv, m = _grid(pix)
    centre = cam.ray_to_plane(pix.mean(axis = 0) + 0.5, CUBE_SIDE / 2.0)

    def cost(p):
        cov = soft_coverage(cube_hull(cam, p[0], p[1], math.radians(p[2])), pu, pv)
        return float(np.sum((cov - m) ** 2))
    starts = []
    for yaw0 in range(0, 90, 15):
        p, f = nelder_mead(cost, [centre[0], centre[1], float(yaw0)], [2.0, 2.0, 8.0], 70)
        starts.append((f, p))
    starts.sort(key = lambda t: t[0])
    p, f = nelder_mead(cost, starts[0][1], [0.5, 0.5, 1.5], 250)
    return float(p[0]), float(p[1]), math.radians(p[2] % 90.0), f / len(pix)

def fit_cylinders(cam: C.Camera, pix: np.ndarray, centres: Sequence[Tuple[float, float]]):
    """Positions (n, 2) mm of cylinders that jointly explain the blob, from initial centres and the cost per blob pixel."""
    pu, pv, m = _grid(pix)
    n = len(centres)

    def cost(p):
        cov = np.zeros(pu.shape)
        for k in range(n):
            cov = np.maximum(cov, soft_coverage(cylinder_hull(cam, p[2 * k], p[2 * k + 1]), pu, pv))
        return float(np.sum((cov - m) ** 2))
    p, f = nelder_mead(cost, np.array(centres, float).ravel(), [2.0] * (2 * n), 250)
    p, f = nelder_mead(cost, p, [0.5] * (2 * n), 250)
    return p.reshape(n, 2), f / len(pix)

def _two_centres(cam: C.Camera, pix: np.ndarray) -> List[Tuple[float, float]]:
    """k-means (k = 2) of the blob pixels projected on the plane half way up the cylinders."""
    pts = cam.ray_to_plane(pix + 0.5, OBSTACLE_H / 2.0)[:, :2]
    d = pts - pts.mean(axis = 0)
    axis = np.linalg.svd(d, full_matrices = False)[2][0]
    c = [pts.mean(axis = 0) + axis * s for s in (-OBSTACLE_R, OBSTACLE_R)]
    for _ in range(10):
        lab = np.linalg.norm(pts[:, None, :] - np.array(c)[None], axis = 2).argmin(axis = 1)
        c = [pts[lab == k].mean(axis = 0) if np.any(lab == k) else c[k] for k in range(2)]
    return [tuple(v) for v in c]

# ------------------------------------------------------------------------------------------------------------------ result

@dataclass
class Perception:
    ok: bool
    reason: str = ""
    cube_xy: Optional[Tuple[float, float]] = None
    cube_yaw: Optional[float] = None                         # rad in [0, pi/2)
    obstacles: Tuple[Tuple[float, float], ...] = ()
    cube_cost: float = float("nan")                          # cost per blob pixel of the fit: a quality measure
    n_blobs: Tuple[int, int] = (0, 0)                        # (cube blobs, obstacle blobs) found

def perceive_image(img: np.ndarray, cam_assumed: C.Camera) -> Perception:
    """Estimate the cube pose and the obstacle positions from an RGB image, projecting with `cam_assumed`."""
    u0, u1, v0, v1 = roi_box(cam_assumed)
    cube_m, obst_m = colour_masks(img)
    keep = np.zeros_like(cube_m)
    keep[v0:v1, u0:u1] = True
    cube_blobs = blobs(cube_m & keep)
    obst_blobs = blobs(obst_m & keep)
    nb = (len(cube_blobs), len(obst_blobs))
    if not cube_blobs:
        return Perception(False, "no cube detected", n_blobs = nb)
    x, y, yaw, cost = fit_cube(cam_assumed, cube_blobs[0])
    obstacles: List[Tuple[float, float]] = []
    for pix in obst_blobs:
        c0 = cam_assumed.ray_to_plane(pix.mean(axis = 0) + 0.5, OBSTACLE_H / 2.0)[:2]
        pos, f1 = fit_cylinders(cam_assumed, pix, [tuple(c0)])
        if f1 > TWO_CYLINDER_COST and MAX_OBSTACLES_PER_BLOB >= 2:
            pos2, f2 = fit_cylinders(cam_assumed, pix, _two_centres(cam_assumed, pix))
            if f2 < TWO_CYLINDER_GAIN * f1:
                pos = pos2
        obstacles += [(float(p[0]), float(p[1])) for p in pos]
    return Perception(True, "", (x, y), yaw, tuple(obstacles), cost, nb)

def perceive(model: mujoco.MjModel, data: mujoco.MjData, rng: np.random.Generator, noise_sigma: float = NOISE_SIGMA_NOMINAL,
             camera_error: Optional[C.CameraError] = None, return_image: bool = False):
    """Render the scene, add the sensor noise and estimate the poses. `camera_error` is the calibration residual of A-09."""
    img = add_noise(render_rgb(model, data), noise_sigma, rng)
    est = perceive_image(img, C.Camera.overhead().perturbed(camera_error))
    return (est, img) if return_image else est

# ----------------------------------------------------------------------------------------------------------------- errors

def yaw_error_deg(est: float, true: float) -> float:
    """Smallest signed difference between two cube yaws, which repeat every 90 degrees."""
    return (math.degrees(est - true) + 45.0) % 90.0 - 45.0

def match_obstacles(est: Sequence[Tuple[float, float]], true: Sequence[Tuple[float, float]]):
    """
    Errors (mm) of the estimates matched one to one with the true positions by the smallest total distance and the number of
    estimates without a partner. Two obstacles at most, so every assignment is tried.
    """
    est, true = list(est), list(true)
    if not est or not true:
        return [], abs(len(est) - len(true))
    import itertools
    n = min(len(est), len(true))
    best = None
    for ei in itertools.permutations(range(len(est)), n):
        for ti in itertools.permutations(range(len(true)), n):
            errs = [math.dist(est[a], true[b]) for a, b in zip(ei, ti)]
            if best is None or sum(errs) < sum(best):
                best = errs
    return best, abs(len(est) - len(true))