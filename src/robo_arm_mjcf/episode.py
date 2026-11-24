"""
Execution of a plan in the physics scene and the success criteria of `docs/PROTOCOL.md` section 5.

The plan is executed through the servo model with contacts. The cube is held by friction between the pads (no assisted grasp).
`Monitor` watches every physics step for the collision category of criterion 5 and for obstacle motion (criterion 6).
`evaluate` applies criteria 1 to 4 at 1.0 s after the gripper has finished opening at the target.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import mujoco
import numpy as np

from . import scene as SC
from . import trajectory as T
from .scenario import Scenario

TOLERANCE_XY_MM = 15.0
UPRIGHT_DEG = 10.0
REST_LIN_MM_S = 5.0
REST_ANG_RAD_S = 0.1
HEIGHT_TOL_MM = 3.0
OBSTACLE_MOVE_MM = 5.0
SETTLE_AFTER_RELEASE_S = 1.0
EPISODE_LIMIT_S = 30.0

class Monitor:
    """
    Counts forbidden contacts at every step: any arm geom other than a finger pad against the table or an obstacle and a
    pad against an obstacle (criterion 5). Pad against table and anything against the cube are recorded separately.
    """

    def __init__(self, model: mujoco.MjModel):
        self.model = model
        names = {i: model.geom(i).name for i in range(model.ngeom)}
        self.arm = {i for i in names if model.geom_contype[i] == SC.ARM}
        self.pads = {i for i, n in names.items() if n.endswith("_pad")}
        self.table = {i for i, n in names.items() if n == "table"}
        self.obstacles = {i for i, n in names.items() if n.startswith("obstacle_")}
        self.cube = {i for i, n in names.items() if n == "cube"}
        self.obstacle_bodies = [model.body(f"obstacle_{k}").id for k in range(len(self.obstacles))]
        self.collisions: Dict[str, int] = {}
        self.first_time: Optional[float] = None
        self.other_cube_contacts = 0
        self.obstacle_start = None
        self.max_obstacle_move = 0.0

    def __call__(self, data: mujoco.MjData):
        m = self.model
        if self.obstacle_start is None:
            self.obstacle_start = [data.xpos[b].copy() for b in self.obstacle_bodies]
        for i in range(data.ncon):
            c = data.contact[i]
            a, b = (c.geom1, c.geom2) if c.geom1 in self.arm else (c.geom2, c.geom1)
            if a not in self.arm or b in self.arm:
                continue
            kind = None
            if b in self.obstacles:
                kind = "pad-obstacle" if a in self.pads else "arm-obstacle"
            elif b in self.table and a not in self.pads:
                kind = "arm-table"
            elif b in self.cube and a not in self.pads:
                self.other_cube_contacts += 1
            if kind:
                self.collisions[kind] = self.collisions.get(kind, 0) + 1
                if self.first_time is None:
                    self.first_time = data.time
        for b, p0 in zip(self.obstacle_bodies, self.obstacle_start):
            self.max_obstacle_move = max(self.max_obstacle_move, float(np.linalg.norm(data.xpos[b] - p0)) * 1e3)

    @property
    def collided(self) -> bool:
        return bool(self.collisions)

@dataclass
class Outcome:
    success: bool
    failed: List[str]                  # criteria that failed ("1".."6")
    place_error_mm: float
    tilt_deg: float
    cube_height_mm: float
    speed_mm_s: float
    collisions: Dict[str, int]
    obstacle_move_mm: float
    cycle_time_s: float
    grasped: bool                      # the cube was lifted by the pads (above the table, still over the pick point)
    max_lag_mm: float = 0.0            # largest distance between the planned and the actual tool point

def run_episode(sc: Scenario, plan: T.Plan, model: mujoco.MjModel, par: Dict[str, float], gravity_ff: bool = True,
                off = ()) -> Outcome:
    """Execute `plan` (starting from its first row) in the dynamic scene `model` and judge the episode."""
    mon = Monitor(model)
    cube_body = model.body("cube").id
    cube_q = model.jnt_qposadr[model.body_jntadr[cube_body]]
    cube_v = model.jnt_dofadr[model.body_jntadr[cube_body]]
    snap = {}
    t_rel = plan.segment("release")[1] * T.FRAME            # the gripper has finished opening
    t_eval = t_rel + SETTLE_AFTER_RELEASE_S

    def monitor(data):
        mon(data)
        if "pose" not in snap and data.time >= t_eval:
            snap["pose"] = (data.qpos[cube_q:cube_q + 7].copy(), data.qvel[cube_v:cube_v + 6].copy())
        if "lift" not in snap and data.time >= plan.segment("rise_pick")[1] * T.FRAME:
            snap["lift"] = data.qpos[cube_q:cube_q + 3].copy()

    log = T.execute(model, par, plan, off = off, gravity_ff = gravity_ff, start_keyframe = None, monitor = monitor)
    pose, vel = snap["pose"]
    pos = pose[:3] * 1e3
    quat = pose[3:7]
    z_axis = np.array([2 * (quat[1] * quat[3] + quat[0] * quat[2]), 2 * (quat[2] * quat[3] - quat[0] * quat[1]),
                       1 - 2 * (quat[1] ** 2 + quat[2] ** 2)])
    tilt = math.degrees(math.acos(float(np.clip(z_axis[2], -1, 1))))
    err = math.hypot(pos[0] - sc.place_xy[0], pos[1] - sc.place_xy[1])
    lin, ang = float(np.linalg.norm(vel[:3])) * 1e3, float(np.linalg.norm(vel[3:]))
    failed = []
    if err > TOLERANCE_XY_MM:
        failed.append("1")
    if tilt > UPRIGHT_DEG:
        failed.append("2")
    if lin > REST_LIN_MM_S or ang > REST_ANG_RAD_S:
        failed.append("3")
    if abs(pos[2] - SC.CUBE_SIDE / 2) > HEIGHT_TOL_MM:
        failed.append("4")
    if mon.collided:
        failed.append("5")
    if mon.max_obstacle_move > OBSTACLE_MOVE_MM:
        failed.append("6")
    if t_eval > EPISODE_LIMIT_S:
        failed.append("time")
    lifted = "lift" in snap and math.hypot(snap["lift"][0] * 1e3 - sc.pick_xy[0], snap["lift"][1] * 1e3 - sc.pick_xy[1]) < 15 \
        and snap["lift"][2] * 1e3 > SC.CUBE_SIDE / 2 + 20
    return Outcome(success = not failed, failed = failed, place_error_mm = err, tilt_deg = tilt, cube_height_mm = float(pos[2]),
                   speed_mm_s = lin, collisions = dict(mon.collisions), obstacle_move_mm = mon.max_obstacle_move,
                   cycle_time_s = t_rel, grasped = bool(lifted),
                   max_lag_mm = float(np.linalg.norm(T.tracking_error(log), axis = 1).max()))