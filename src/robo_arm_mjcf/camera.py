"""
Pinhole camera of the overhead sensor and its calibration error.

The camera is the MuJoCo camera of `scene.build_scene` (named `scene.CAMERA_NAME`). This module repeats its model in plain NumPy so
that the estimator can back-project pixels and so that the estimator can be given a camera pose that differs from the true one
(assumption A-09, the residual of the extrinsic calibration).

Conventions: world in mm, +z up. Camera frame as in MuJoCo and OpenGL: x right in the image, y up in the image, the camera looks along
its own -z. Pixel (u, v): u to the right from the left edge, v down from the top edge, pixel centres at integer + 0.5.
The principal point is the image centre and the pixels are square. The intrinsics are assumed known exactly.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from . import scene as SC

def rotation_from_xyaxes(xy) -> np.ndarray:
    """Columns = camera x, y, z axes in the world, from MuJoCo's `xyaxes` (x axis, y axis)."""
    x = np.asarray(xy[:3], float)
    y = np.asarray(xy[3:], float)
    x = x / np.linalg.norm(x)
    y = y - x * (x @ y)
    y = y / np.linalg.norm(y)
    return np.stack([x, y, np.cross(x, y)], axis = 1)

def rodrigues(v: np.ndarray) -> np.ndarray:
    """Rotation matrix of the rotation vector v (rad)."""
    th = float(np.linalg.norm(v))
    if th < 1e-15:
        return np.eye(3)
    k = np.asarray(v, float) / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * (K @ K)

@dataclass(frozen = True)
class CameraError:
    """Calibration residual: the estimator believes the camera is at `translation_mm` (world) and rotated by `rotation_vec_rad`
    (world axes, applied about the camera centre) relative to where it really is."""
    translation_mm: tuple = (0.0, 0.0, 0.0)
    rotation_vec_rad: tuple = (0.0, 0.0, 0.0)

    @property
    def is_zero(self) -> bool:
        return not any(self.translation_mm) and not any(self.rotation_vec_rad)

def draw_camera_error(rng: np.random.Generator, k: float) -> CameraError:
    """A-09 at scale k: translation of 0 to 3 k mm and rotation of 0 to 1 k degrees, each in a uniformly random direction
    and with a uniformly random size (the protocol's range at k = 1 is 0 to 3 mm and 0 to 1 degree, nominal 0)."""
    def direction():
        v = rng.normal(size = 3)
        return v / np.linalg.norm(v)
    t = direction() * rng.uniform(0.0, 3.0 * k)
    r = direction() * math.radians(rng.uniform(0.0, 1.0 * k))
    return CameraError(tuple(float(a) for a in t), tuple(float(a) for a in r))

@dataclass(frozen = True)
class Camera:
    position_mm: np.ndarray        # (3,) camera centre in the world
    R: np.ndarray                  # (3, 3) camera axes (columns) in the world
    fovy_deg: float
    width: int
    height: int

    @classmethod
    def overhead(cls) -> "Camera":
        return cls(np.array(SC.CAMERA_POS_MM, float), rotation_from_xyaxes(SC.CAMERA_XYAXES), SC.CAMERA_FOVY_DEG, *SC.CAMERA_SIZE)

    @property
    def focal_px(self) -> float:
        return 0.5 * self.height / math.tan(math.radians(self.fovy_deg) / 2.0)

    def perturbed(self, err: Optional[CameraError]) -> "Camera":
        if err is None or err.is_zero:
            return self
        return Camera(self.position_mm + np.asarray(err.translation_mm, float), rodrigues(np.asarray(err.rotation_vec_rad)) @ self.R,
                      self.fovy_deg, self.width, self.height)

    def project(self, pts_mm: np.ndarray) -> np.ndarray:
        """World points (..., 3) -> pixel coordinates (..., 2) as (u, v)."""
        p = (np.asarray(pts_mm, float) - self.position_mm) @ self.R           # camera coordinates (x right, y up, z backwards)
        f = self.focal_px
        u = self.width / 2.0 + f * p[..., 0] / (-p[..., 2])
        v = self.height / 2.0 - f * p[..., 1] / (-p[..., 2])
        return np.stack([u, v], axis = -1)

    def ray_to_plane(self, uv: np.ndarray, z_mm: float) -> np.ndarray:
        """World point where the ray through pixel(s) uv meets the horizontal plane at height z_mm. uv is (..., 2)."""
        uv = np.asarray(uv, float)
        f = self.focal_px
        d_cam = np.stack([(uv[..., 0] - self.width / 2.0) / f, -(uv[..., 1] - self.height / 2.0) / f, -np.ones(uv.shape[:-1])], axis = -1)
        d = d_cam @ self.R.T
        s = (z_mm - self.position_mm[2]) / d[..., 2]
        return self.position_mm + d * s[..., None]