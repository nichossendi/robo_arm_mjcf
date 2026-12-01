"""
One episode of the whole system: stow pose, camera image, perception, planning, execution, judging.

The episode starts with the arm in the stow pose (`mjcf_build.STOW_DEG`), out of the camera's view of the work area. The camera image is
taken there, the poses are estimated from it, the planner works on the estimated scenario (the target centre is given, not perceived)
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
from . import ik as IK
from . import perception as PC
from . import planner as P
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
    planning_s: float = 0.0

    @property
    def success(self) -> bool:
        return self.outcome is not None and self.outcome.success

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
                       off = (), execute: bool = True) -> SystemResult:
    """
    Run one episode. `k` scales the randomisation of A-09 and A-10 (0 = nominal: no calibration error, sigma 2). Explicit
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

    t0 = time.perf_counter()
    if perception == "truth":
        est = PC.Perception(True, "", tuple(sc.pick_xy), float(sc.yaw) % (math.pi / 2), tuple(sc.obstacles))
    else:
        data = mujoco.MjData(model)
        data.qpos[:5] = q_start[:5]
        mujoco.mj_forward(model, data)
        est = PC.perceive(model, data, np.random.default_rng(np.random.SeedSequence([seed, fid, STREAM_NOISE])), noise_sigma, camera_error)
    res.perception_s = time.perf_counter() - t0
    res.estimate = est
    if not est.ok:
        res.reason = est.reason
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
    if not execute:
        return res

    res.stage = "planning"
    t0 = time.perf_counter()
    try:
        plan = P.plan_episode(kin, lim, estimated_scenario(sc, est), q_start, finger_open, collision_free = collision_free)
    except P.PlanningFailure as e:
        res.reason = e.reason
        return res
    res.planning_s = time.perf_counter() - t0
    res.stage = "executed"
    res.outcome = E.run_episode(sc, plan, model, par, gravity_ff = gravity_ff, off = off)
    return res