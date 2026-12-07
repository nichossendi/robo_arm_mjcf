"""
One episode of the whole system: stow pose, camera image, perception, planning, execution, judging.

The episode starts with the arm in the stow pose (`mjcf_build.STOW_DEG`), out of the camera's view of the work area. The camera image is
taken there, the poses are estimated from it, the planner works on the estimated scenario (the target centre is given, not perceived),
and the plan is executed and judged in the true scene. With `perception = "truth"` the estimate is replaced by the true poses: the
ablation A2 of `docs/PROTOCOL.md`. Random draws use their own streams, `SeedSequence([seed, family_id, stream])`.
"""

from __future__ import annotations

import dataclasses
import math
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import mujoco
import numpy as np

from . import camera as C
from . import episode as E
from . import failure as FL
from . import ik as IK
from . import perception as PC
from . import planner as P
from . import randomisation as RD
from . import scene as SC
from . import trajectory as T
from .scenario import FAMILY_ID, Scenario, make_scenario

STREAM_NOISE, STREAM_CAMERA, STREAM_SIGMA = 77, 78, 79
PERCEPTION_FAIL_MM, PERCEPTION_FAIL_DEG = 20.0, 20.0        # PROTOCOL section 7, perception_failure

def draw_noise_sigma(rng: np.random.Generator, k: float) -> float:
    """A-10 at scale k: nominal 2, range 0 to 6 at k = 1, so uniform in [2 - 2k, 2 + 4k] clipped at 0 (k = 0 gives 2)."""
    return float(max(0.0, rng.uniform(PC.NOISE_SIGMA_NOMINAL - 2.0 * k, PC.NOISE_SIGMA_NOMINAL + 4.0 * k)))

@dataclass
class SystemResult:
    seed: int
    family: str
    stage: str                              # "perception", "planning" or "executed"
    reason: str = ""
    outcome: Optional[E.Outcome] = None
    estimate: Optional[PC.Perception] = None
    pos_error_mm: float = float("nan")      # cube position error of the estimate
    yaw_error_deg: float = float("nan")
    obstacle_error_mm: float = float("nan")  # largest error of the matched obstacle estimates
    obstacle_miscount: int = 0              # estimated minus true number of obstacles, in absolute value
    jaw_error_mm: float = float("nan")      # position error along the jaw axis of the planned grasp (the direction F-04 budgets)
    noise_sigma: float = 0.0
    camera_error: Optional[C.CameraError] = None
    perception_s: float = 0.0
    planning_s: float = float("nan")        # wall-clock time of the planner, NaN when it never ran
    randomisation: Optional[RD.Draw] = None  # the drawn plant parameters (assumptions A-01 to A-08, A-11 to A-15) when k > 0
    events: FL.Events = dataclasses.field(default_factory = FL.Events)
    category: str = ""                      # failure category of PROTOCOL section 7 ("" for a success)

    @property
    def success(self) -> bool:
        return self.outcome is not None and self.outcome.success

    @property
    def cycle_time_s(self) -> float:
        return self.outcome.cycle_time_s if self.outcome is not None else float("nan")

    @property
    def perception_failed(self) -> bool:
        """The 'perception_failure' of the failure taxonomy: not detected or a position or yaw error above the limits."""
        if self.estimate is None or not self.estimate.ok:
            return True
        return self.pos_error_mm > PERCEPTION_FAIL_MM or abs(self.yaw_error_deg) > PERCEPTION_FAIL_DEG

def estimated_scenario(sc: Scenario, est: PC.Perception) -> Scenario:
    return dataclasses.replace(sc, pick_xy = tuple(est.cube_xy), yaw = float(est.cube_yaw), obstacles = tuple(est.obstacles))

def run_system_episode(seed: int, family: str, par: Dict[str, float], kin: IK.ArmKinematics, lim: T.Limits, q_start: np.ndarray,
                       finger_open: float, perception: str = "rendered", k: float = 0.0, noise_sigma: Optional[float] = None,
                       camera_error: Optional[C.CameraError] = None, collision_free: bool = True, gravity_ff: bool = True,
                       off=(), execute: bool = True,
                       pose_error: Optional[Tuple[float, float, float]] = None) -> SystemResult:
    """
    Run one episode. `k` scales the randomisation of the whole assumption register (0 = nominal: the servo, friction and mass
    of the plant as in the table, no calibration error, sigma 2, `randomisation.py` for the plant, A-09 and A-10 for the camera). Explicit
    `noise_sigma` and `camera_error` override the draws. With execute = False only the perception is run.
    """
    sc = make_scenario(seed, family)
    fid = FAMILY_ID[family]
    if noise_sigma is None:
        noise_sigma = PC.NOISE_SIGMA_NOMINAL if k == 0 else draw_noise_sigma(np.random.default_rng(np.random.SeedSequence([seed, fid, STREAM_SIGMA])), k)
    if camera_error is None and k > 0:
        camera_error = C.draw_camera_error(np.random.default_rng(np.random.SeedSequence([seed, fid, STREAM_CAMERA])), k)
    res = SystemResult(seed, family, "perception", noise_sigma = noise_sigma, camera_error = camera_error)
    model = SC.build_scene(sc, True)
    par_run, ff_kp = par, None
    if k > 0:                                         # the plant is randomised, the planner and the feed-forward stay nominal
        res.randomisation = RD.draw(seed, fid, k)
        ff_kp = RD.nominal_stiffness(model)
        par_run = RD.apply(model, par, res.randomisation)

    t0 = time.perf_counter()
    if perception == "truth":
        est = PC.Perception(True, "", tuple(sc.pick_xy), float(sc.yaw) % (math.pi / 2), tuple(sc.obstacles))
    else:
        data = mujoco.MjData(model)
        data.qpos[:5] = q_start[:5]
        mujoco.mj_forward(model, data)
        est = PC.perceive(model, data, np.random.default_rng(np.random.SeedSequence([seed, fid, STREAM_NOISE])), noise_sigma, camera_error)
    res.perception_s = time.perf_counter() - t0
    if pose_error is not None and est.ok:
        est = inject_pose_error(sc, est, kin, *pose_error)
    res.estimate = est
    if not est.ok:
        res.reason = est.reason
        res.events = FL.Events(perception_failure = FL.PERCEPTION_TIME)
        res.category = FL.classify(res.events)
        return res
    res.pos_error_mm = math.dist(est.cube_xy, sc.pick_xy)
    res.yaw_error_deg = PC.yaw_error_deg(est.cube_yaw, sc.yaw)
    errs, miss = PC.match_obstacles(est.obstacles, sc.obstacles)
    res.obstacle_error_mm = max(errs) if errs else 0.0
    res.obstacle_miscount = miss
    arm_yaw = math.atan2(est.cube_xy[1], est.cube_xy[0])
    jaw = arm_yaw + math.pi / 2.0 - float(kin.roll_for(np.array(arm_yaw), np.array(est.cube_yaw)))
    d = np.array(est.cube_xy) - np.array(sc.pick_xy)
    res.jaw_error_mm = float(d[0] * math.cos(jaw) + d[1] * math.sin(jaw))
    if res.perception_failed:
        res.events = FL.Events(perception_failure = FL.PERCEPTION_TIME)
    if not execute:
        return res

    res.stage = "planning"
    t0 = time.perf_counter()
    try:
        plan = P.plan_episode(kin, lim, estimated_scenario(sc, est), q_start, finger_open, collision_free = collision_free)
    except P.PlanningFailure as e:
        res.planning_s = time.perf_counter() - t0
        res.reason = e.reason
        res.events = res.events.merged(FL.Events(planning_failure = FL.PLANNING_TIME))
        res.category = FL.classify(res.events)
        return res
    res.planning_s = time.perf_counter() - t0
    res.stage = "executed"
    res.outcome = E.run_episode(sc, plan, model, par_run, gravity_ff = gravity_ff, off = off, ff_kp = ff_kp)
    res.events = res.events.merged(res.outcome.events)
    res.category = "" if res.outcome.success else FL.classify(res.events)
    return res

def inject_pose_error(sc: Scenario, est: PC.Perception, kin: IK.ArmKinematics, jaw_mm: float, perp_mm: float,
                      yaw_deg: float) -> PC.Perception:
    """Shift the estimated cube pose by `jaw_mm` along and `perp_mm` across the true jaw axis and by `yaw_deg` in yaw."""
    arm_yaw = math.atan2(sc.pick_xy[1], sc.pick_xy[0])
    jaw = arm_yaw + math.pi / 2.0 - float(kin.roll_for(np.array(arm_yaw), np.array(sc.yaw)))
    x = est.cube_xy[0] + jaw_mm * math.cos(jaw) - perp_mm * math.sin(jaw)
    y = est.cube_xy[1] + jaw_mm * math.sin(jaw) + perp_mm * math.cos(jaw)
    return dataclasses.replace(est, cube_xy = (x, y), cube_yaw = (est.cube_yaw + math.radians(yaw_deg)) % (math.pi / 2.0))

# Configurations of docs/PROTOCOL.md section 4 (R1 to R4 are C0 with the randomisation scale k = 0.5, 1, 1.5, 2). The keyword arguments of
# `run_system_episode` that define each one, everything else is the nominal system.
A1_OFF = ("latency", "backlash", "deadband", "quantisation")
CONFIG_KWARGS = {
    "C0": {},
    "A1": {"off": A1_OFF},
    "A2": {"perception": "truth"},
    "A3": {"collision_free": False},
    "R1": {"k": 0.5},
    "R2": {"k": 1.0},
    "R3": {"k": 1.5},
    "R4": {"k": 2.0},
}

def run_config(name: str, seed: int, family: str, par, kin, lim, q_start, finger_open) -> SystemResult:
    """
    One episode of protocol configuration `name`: C0 (full system), A1 (ideal servos but torque and speed limits), A2 (true
    poses instead of the image), A3 (straight joint-space transfer without collision checking, meant for S2) or R1 to R4 (C0 at
    randomisation scale k = 0.5, 1, 1.5, 2).
    """
    if name not in CONFIG_KWARGS:
        raise ValueError(f"unknown configuration {name!r}")
    return run_system_episode(seed, family, par, kin, lim, q_start, finger_open, **CONFIG_KWARGS[name])