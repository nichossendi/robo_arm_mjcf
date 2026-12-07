"""
Execution of a plan in the physics scene and the success criteria of `docs/PROTOCOL.md` section 5.

The plan is executed through the servo model with contacts. The cube is held by friction between the pads (no assisted grasp).
`Monitor` watches every physics step for the collision category of criterion 5, for obstacle motion (criterion 6), for a lost
cube and for numerical trouble. `run_episode` applies criteria 1 to 4 at 1.0 s after the gripper has finished opening at the
target and records the first time of each failure event of `docs/PROTOCOL.md` section 7 (`failure.Events`).
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import mujoco
import numpy as np

from . import failure as FL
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

class SimInstability(Exception):
    """A non-finite state or a MuJoCo warning: the episode is stopped (category sim_instability)."""

    def __init__(self, time: float, reason: str):
        super().__init__(f"{reason} at t = {time:.3f} s")
        self.time, self.reason = time, reason

class EpisodeTimeout(Exception):
    """The 30 s limit passed before the gripper had finished opening."""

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
        self.obstacle_move_time: Optional[float] = None
        self._warnings0: Optional[int] = None

    def __call__(self, data: mujoco.MjData):
        m = self.model
        warnings = int(sum(w.number for w in data.warning))
        if self._warnings0 is None:
            self._warnings0 = warnings
        if warnings > self._warnings0:
            raise SimInstability(data.time, "MuJoCo warning")
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
            raise SimInstability(data.time, "non-finite state")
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
        if self.obstacle_move_time is None and self.max_obstacle_move > OBSTACLE_MOVE_MM:
            self.obstacle_move_time = data.time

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
    grasped: bool                      # the cube centre was at least FL.LIFT_MIN_MM above its starting height after the lift
    max_lag_mm: float = 0.0            # largest distance between the planned and the actual tool point
    events: FL.Events = field(default_factory = FL.Events)
    category: str = ""                 # failure category of PROTOCOL section 7 ("" for a success)
    saturation: float = float("nan")   # fraction of control frames in which any of the five arm joints is at its torque limit
    carry_offset_mm: float = float("nan")   # largest distance between the cube centre and the tool point while carried
    pad_table_clearance_mm: float = float("nan")   # smallest pad-to-table distance when the tool is down, before the fingers close
    state_hash: str = ""               # SHA-256 of the executed joint trajectory and the cube's final state (requirement R-02)

def run_episode(sc: Scenario, plan: T.Plan, model: mujoco.MjModel, par: Dict[str, float], gravity_ff: bool = True,
                off = (), ff_kp: Optional[np.ndarray] = None) -> Outcome:
    """
    Execute `plan` (starting from its first row) in the dynamic scene `model` and judge the episode. `ff_kp` is the stiffness
    the controller assumes for its gravity feed-forward (default: that of `model`. The randomised plants differ from it).
    """
    mon = Monitor(model)
    cube_body = model.body("cube").id
    cube_q = model.jnt_qposadr[model.body_jntadr[cube_body]]
    cube_v = model.jnt_dofadr[model.body_jntadr[cube_body]]
    tcp_site = model.site("tcp").id
    pads = sorted(mon.pads)
    table = next(iter(mon.table))
    snap: Dict[str, object] = {}
    t_lift = plan.segment("rise_pick")[1] * T.FRAME             # the lift is finished
    t_down = plan.segment("settle_pick_lo")[1] * T.FRAME         # the tool is down, the fingers are still open
    t_release0 = plan.segment("release")[0] * T.FRAME            # the gripper starts to open at the target
    t_rel = plan.segment("release")[1] * T.FRAME                 # the gripper has finished opening
    t_eval = t_rel + SETTLE_AFTER_RELEASE_S
    z0 = {}
    carry = {"max": 0.0, "lost": None}
    fromto = np.zeros(6)

    def monitor(data):
        mon(data)
        if "z0" not in z0:
            z0["z0"] = float(data.qpos[cube_q + 2])
        t = data.time
        if "pose" not in snap and t >= t_eval:
            snap["pose"] = (data.qpos[cube_q:cube_q + 7].copy(), data.qvel[cube_v:cube_v + 6].copy())
        if "lift" not in snap and t >= t_lift:
            snap["lift"] = data.qpos[cube_q:cube_q + 3].copy()
        if "down" not in snap and t >= t_down:
            snap["down"] = min(mujoco.mj_geomDistance(model, data, p, table, 0.05, fromto) for p in pads) * 1e3
        if t_lift <= t < t_release0 and _lifted(snap, z0):
            d = float(np.linalg.norm(data.qpos[cube_q:cube_q + 3] - data.site_xpos[tcp_site])) * 1e3
            carry["max"] = max(carry["max"], d)
            if carry["lost"] is None and d > FL.DROP_DISTANCE_MM:
                carry["lost"] = t
        if t >= EPISODE_LIMIT_S and t_rel > EPISODE_LIMIT_S:
            raise EpisodeTimeout()                              # 30 s have passed and the gripper has not finished opening

    events = {}
    log = None
    try:
        log = T.execute(model, par, plan, off = off, gravity_ff = gravity_ff, ff_kp = ff_kp, start_keyframe = None, monitor = monitor)
    except SimInstability as e:
        events["sim_instability"] = e.time
    except EpisodeTimeout:
        events["timeout"] = EPISODE_LIMIT_S
    if mon.first_time is not None:
        events["collision"] = mon.first_time
    if mon.obstacle_move_time is not None:
        events["collision"] = min(events.get("collision", math.inf), mon.obstacle_move_time)
    lifted = _lifted(snap, z0)
    if "lift" in snap and not lifted:
        events["grasp_failure"] = t_lift
    if carry["lost"] is not None:
        events["drop_in_transit"] = carry["lost"]
    nan = float("nan")
    clearance = float(snap.get("down", nan))
    if "pose" not in snap:                                    # stopped before the evaluation time
        failed = ["instability"] if "sim_instability" in events else ["time"]
        ev = FL.Events(**events)
        return Outcome(success = False, failed = failed, place_error_mm = nan, tilt_deg = nan, cube_height_mm = nan, speed_mm_s = nan,
                       collisions = dict(mon.collisions), obstacle_move_mm = mon.max_obstacle_move, cycle_time_s = t_rel,
                       grasped = bool(lifted), events = ev, category = FL.classify(ev), carry_offset_mm = carry["max"],
                       pad_table_clearance_mm = clearance)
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
    if any(c in failed for c in ("1", "2", "3", "4")):
        events["placement_error"] = t_eval
    if "time" in failed:
        events["timeout"] = EPISODE_LIMIT_S
    if "sim_instability" in events:                          # the run stopped after the evaluation time
        failed.append("instability")
    ev = FL.Events(**events)
    sat = float(log.saturated[:, :5].any(axis = 1).mean()) if log is not None else float("nan")
    digest = hashlib.sha256()
    if log is not None:
        digest.update(np.ascontiguousarray(log.q).tobytes())
        digest.update(np.ascontiguousarray(log.tcp).tobytes())
    digest.update(np.ascontiguousarray(pose).tobytes())
    digest.update(np.ascontiguousarray(vel).tobytes())
    return Outcome(success = not failed, failed = failed, place_error_mm = err, tilt_deg = tilt, cube_height_mm = float(pos[2]),
                   speed_mm_s = lin, collisions = dict(mon.collisions), obstacle_move_mm = mon.max_obstacle_move,
                   cycle_time_s = t_rel, grasped = bool(lifted),
                   max_lag_mm = float(np.linalg.norm(T.tracking_error(log), axis = 1).max()) if log is not None else float("nan"),
                   events = ev, category = "" if not failed else FL.classify(ev), saturation = sat, carry_offset_mm = carry["max"],
                   pad_table_clearance_mm = clearance, state_hash = digest.hexdigest())

def _lifted(snap, z0) -> bool:
    """The cube centre is at least FL.LIFT_MIN_MM above its starting height once the lift is finished."""
    return "lift" in snap and "z0" in z0 and (snap["lift"][2] - z0["z0"]) * 1e3 >= FL.LIFT_MIN_MM