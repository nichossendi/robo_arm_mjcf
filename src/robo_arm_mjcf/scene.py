"""
The task scene around the arm: table, cube and obstacles and the collision geometry of the arm.

`sim/robo_arm.xml` keeps the arm's meshes visual only. `build_scene` opens it with `MjSpec`, makes the convex hulls of the
arm's parts collide with the environment (never with each other: neighbouring parts overlap by design), adds the table,
the cube O1 and the obstacles of a `Scenario` and compiles. Two flavours:

  * dynamic = True   cube and obstacles are free bodies: the physics scene in which a plan is executed.
  * dynamic = False  everything is fixed, the environment geoms carry a clearance margin, the cube is also given as a
                   second geom attached to the gripper ("cube_carried"): the planning scene of `planner.CollisionChecker`.

Collision bits: arm geoms contype 2 / conaffinity 0, environment geoms contype 1 / conaffinity 3, so that the arm touches
the environment, the environment touches itself (the cube on the table) and the arm does not touch itself.
The base is left out of the collision geometry: it stands on the table by design and no obstacle can reach it.
Finger meshes are left out and the finger pads (boxes) stand in for them. Hulls are conservative: a part with a hollow is filled.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict

import mujoco
import numpy as np

from .scenario import CUBE_SIDE, OBSTACLE_H, OBSTACLE_R, Scenario

ROOT = Path(__file__).resolve().parents[2]
XML = ROOT / "sim" / "robo_arm.xml"
ARM, ENV = 2, 1
BASE_GEOMS = {"base_vis", "yaw_servo_vis", "bearing_lower_vis", "bearing_upper_vis"}
FINGER_MESHES = {"finger_a_vis", "finger_b_vis"}
CUBE_MASS = 0.020
OBSTACLE_DENSITY = 1000.0       # kg/m3, so about 71 g. The protocol gives no obstacle mass (Assumption)
TCP_U = 0.13                    # m, the tool point along the gripper axis
CARRIED_TRIM = 0.003            # m, see build_scene
CUBE_RGBA = [0.85, 0.12, 0.10, 1]       # the marked objects of the perception: a red cube, blue cylinders, a beige table
OBSTACLE_RGBA = [0.10, 0.25, 0.85, 1]
# Overhead camera on a fixed frame: 450 mm above (150, 0), looking down, image up = world +x (away from the base), image right = world -y.
CAMERA_NAME = "overhead"
CAMERA_POS_MM = (150.0, 0.0, 450.0)
CAMERA_XYAXES = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0)
CAMERA_FOVY_DEG = 50.0
CAMERA_SIZE = (640, 480)        # width, height in pixels

def quat_z(angle: float):
    return [math.cos(angle / 2.0), 0.0, 0.0, math.sin(angle / 2.0)]

def build_scene(sc: Scenario, dynamic: bool, clearance_mm: float = 0.0, cube_clearance_mm: float = 0.0,
                table_clearance_mm: float = 0.0, xml: Path = XML) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(xml))
    for key in list(spec.keys):
        spec.delete(key)                       # a keyframe cannot cover the extra free bodies, the poses are set in code
    for g in spec.geoms:
        if g.name.endswith("_pad") or (g.name.endswith("_vis") and g.name not in BASE_GEOMS | FINGER_MESHES):
            g.contype, g.conaffinity = ARM, 0
    # Diffuse light for the camera: strong ambient so that the side faces keep their colour (no effect on the physics).
    spec.visual.headlight.ambient = [0.45, 0.45, 0.45]
    spec.visual.headlight.diffuse = [0.5, 0.5, 0.5]
    spec.visual.headlight.specular = [0.0, 0.0, 0.0]
    clear = clearance_mm * 1e-3
    world = spec.worldbody
    table = world.add_body(name = "table_body", pos = [0.0, 0.0, -0.05])
    table.add_geom(name = "table", type = mujoco.mjtGeom.mjGEOM_BOX, size = [0.6, 0.6, 0.05], contype = ENV, conaffinity = ENV | ARM,
                   friction = [0.8, 0.005, 0.0001], margin = table_clearance_mm * 1e-3, rgba = [0.85, 0.8, 0.7, 1])
    for k, (x, y) in enumerate(sc.obstacles):
        b = world.add_body(name = f"obstacle_{k}", pos = [x * 1e-3, y * 1e-3, OBSTACLE_H * 0.5e-3])
        if dynamic:
            b.add_freejoint()
            r, h = OBSTACLE_R * 1e-3, OBSTACLE_H * 1e-3
            mass = OBSTACLE_DENSITY * math.pi * r * r * h
            b.mass, b.inertia = mass, [mass * (3 * r * r + h * h) / 12.0] * 2 + [0.5 * mass * r * r]
            b.explicitinertial = 1
            b.ipos, b.iquat = [0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]   # MjSpec leaves them at the body's world pose
        b.add_geom(name = f"obstacle_{k}", type = mujoco.mjtGeom.mjGEOM_CYLINDER, size = [OBSTACLE_R * 1e-3, OBSTACLE_H * 0.5e-3, 0],
                   density = OBSTACLE_DENSITY, contype = ENV, conaffinity = ENV | ARM, friction = [0.6, 0.005, 0.0001],
                   margin = clear, rgba = OBSTACLE_RGBA)
    half = CUBE_SIDE * 0.5e-3
    world.add_camera(name = CAMERA_NAME, pos = [v * 1e-3 for v in CAMERA_POS_MM], xyaxes = list(CAMERA_XYAXES), fovy = CAMERA_FOVY_DEG)
    cube = world.add_body(name = "cube", pos = [sc.pick_xy[0] * 1e-3, sc.pick_xy[1] * 1e-3, half], quat = quat_z(sc.yaw))
    if dynamic:
        cube.add_freejoint()
        cube.mass, cube.inertia = CUBE_MASS, [CUBE_MASS * (2 * half) ** 2 / 6.0] * 3
        cube.explicitinertial = 1
        cube.ipos, cube.iquat = [0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]
    cube.add_geom(name = "cube", type = mujoco.mjtGeom.mjGEOM_BOX, size = [half] * 3, mass = CUBE_MASS, contype = ENV,
                  conaffinity = ENV | ARM, friction = [0.6, 0.005, 0.0001], margin = cube_clearance_mm * 1e-3, rgba = CUBE_RGBA)
    if not dynamic:
        gripper = next(b for b in spec.bodies if b.name == "gripper")
        # Compiled as an arm geom: a geom compiled with contype = conaffinity = 0 is left out of the collision tree and cannot be
        # switched on later. The planner switches it off with (0, 0), which is allowed. No margin of its own: the obstacles
        # carry the clearance. It is CARRIED_TRIM shorter along the tool axis so that it can stand on the table at the place pose.
        gripper.add_geom(name = "cube_carried", type = mujoco.mjtGeom.mjGEOM_BOX, size = [half - CARRIED_TRIM, half, half],
                         pos = [TCP_U, 0, 0], contype = ARM, conaffinity = 0, rgba = [0.3, 0.4, 0.9, 0.5])
    return spec.compile()