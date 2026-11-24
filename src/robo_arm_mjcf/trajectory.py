"""
Trajectories for the arm and their execution through the servo model.

A plan is a table of commands, one row per 20 ms servo frame (S-04): five joint angles (rad) and the position of
finger A (m) for the gripper. Three kinds of segment are joined into one plan:

  * `sync_move`   joint-space move of all six channels, one trapezoidal profile scaled so that every channel
                  arrives together, within the speed and acceleration limits.
  * `line_move`   straight line of the tool point (the approach and retreat above an object), timed along the line and
                  stretched if any joint would exceed its limit.
  * `hold`        the same command for a time (closing and opening the gripper, settling).

Limits come from the model (`limits_from_model`): the speed is a fraction of each servo's no-load speed, so that the
torque-speed line (A-12) leaves torque for gravity and acceleration and the acceleration is the one that a fraction of
the usable torque gives at the highest joint inertia of the task poses.

`execute` runs a plan through `ServoBank` and returns the actual motion, so that the tracking error against the plan can
be measured, with and without a gravity feed-forward.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import mujoco
import numpy as np

from . import ik as IK
from . import servo_model as SM

FRAME = 0.02                    # s, S-04
SPEED_FRACTION = 0.4            # of the no-load speed: leaves 60% of the torque at full speed (above the 39% that gravity takes
                                # at the worst shoulder pose, utilisation 0.59 / safety factor 1.5)
ACCEL_TORQUE_FRACTION = 0.3     # of the usable torque is spent on acceleration
APPROACH_Z = 75.0               # mm, approach height (REQUIREMENTS section 3, F-02)
GRASP_Z = 15.0                  # mm, object-centre height
CARTESIAN_SPEED = 60.0          # mm/s along the approach line before the joint-limit stretch
CARTESIAN_ACCEL = 600.0         # mm/s2
GRIPPER_DWELL = 0.4             # s, after the close or open command (the rack travels 16 mm in about 0.35 s at 40% speed)

@dataclass(frozen = True)
class Limits:
    vmax: np.ndarray            # (6,) rad/s for the joints, m/s for the gripper
    amax: np.ndarray            # (6,) rad/s2, m/s2

def limits_from_model(model: mujoco.MjModel, par: Dict[str, float], bank: Optional[SM.ServoBank] = None,
                      speed_fraction: float = SPEED_FRACTION, accel_fraction: float = ACCEL_TORQUE_FRACTION) -> Limits:
    bank = bank or SM.ServoBank(model, par)
    kin = IK.ArmKinematics(par)
    data = mujoco.MjData(model)
    inertia = np.zeros(6)
    for xyz in ((243.0, 0.0, 15.0), (150.0, 0.0, 75.0), (121.0, 0.0, 15.0)):          # extended, home, folded
        sol = kin.solve(xyz)
        data.qpos[:] = 0.0
        data.qpos[:4] = sol.q[:4]
        data.qpos[4] = sol.q[4]
        mujoco.mj_forward(model, data)
        full = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, data, full)
        inertia = np.maximum(inertia, np.diag(full)[bank.dadr])          # includes the armature
    return Limits(vmax = speed_fraction * bank.v_nl, amax = accel_fraction * bank.tau / inertia)

# ---------------------------------------------------------------------------------------------------------------
# profiles
# ---------------------------------------------------------------------------------------------------------------

def trapezoid(distance: float, vmax: float, amax: float, dt: float = FRAME) -> np.ndarray:
    """Position along a rest-to-rest trapezoidal (or triangular) velocity profile, sampled every `dt`, ending exactly at `distance`."""
    if distance <= 0.0:
        return np.zeros(1)
    t_acc = vmax / amax
    if distance >= vmax * t_acc:                       # reaches vmax
        t_cruise = (distance - vmax * t_acc) / vmax
    else:                                              # triangular
        t_acc = math.sqrt(distance / amax)
        vmax = amax * t_acc
        t_cruise = 0.0
    total = 2 * t_acc + t_cruise
    n = max(1, int(math.ceil(total / dt - 1e-9)))
    stretch = total / (n * dt)                         # slow the profile slightly so that a whole number of frames is used
    t = np.arange(n + 1) * dt * stretch
    s = np.where(t <= t_acc, 0.5 * amax * t ** 2,
                 np.where(t <= t_acc + t_cruise, 0.5 * amax * t_acc ** 2 + vmax * (t - t_acc),
                          distance - 0.5 * amax * np.maximum(total - t, 0.0) ** 2))
    s[-1] = distance
    return s

def sync_move(q0: np.ndarray, q1: np.ndarray, lim: Limits, dt: float = FRAME) -> np.ndarray:
    """(n+1, 6) samples from q0 to q1, all channels arriving together. A zero move returns the single row q0."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dq = q1 - q0
    moving = np.abs(dq) > 1e-12
    if not moving.any():
        return q0[None, :].copy()
    vs = np.min(lim.vmax[moving] / np.abs(dq[moving]))
    as_ = np.min(lim.amax[moving] / np.abs(dq[moving]))
    s = trapezoid(1.0, vs, as_, dt)
    return q0[None, :] + s[:, None] * dq[None, :]

def hold(q: np.ndarray, seconds: float, dt: float = FRAME) -> np.ndarray:
    n = max(1, int(round(seconds / dt)))
    return np.repeat(np.asarray(q, float)[None, :], n, axis = 0)

def line_move(kin: IK.ArmKinematics, p0: np.ndarray, p1: np.ndarray, object_yaw: float, gripper: float, lim: Limits,
              v_cart: float = CARTESIAN_SPEED, a_cart: float = CARTESIAN_ACCEL, dt: float = FRAME) -> np.ndarray:
    """Straight tool-point line p0 to p1 (mm), tool down, gripper held at `gripper`. Stretched until no joint exceeds its limits."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    length = float(np.linalg.norm(p1 - p0))
    if length < 1e-9:
        sol = kin.solve(p0, object_yaw)
        return np.append(sol.q, gripper)[None, :]
    direction = (p1 - p0) / length
    for _ in range(8):
        s = trapezoid(length, v_cart, a_cart, dt)
        pts = p0[None, :] + s[:, None] * direction[None, :]
        q, reach, within = kin.solve_many(pts, object_yaw)
        if not within.all():
            raise ValueError("line leaves the reachable window")
        # unwrap the roll: the representative nearest zero can jump by 90 degrees along a line only at a boundary
        if np.abs(np.diff(q[:, 4])).max() > math.radians(60):
            raise ValueError("roll jumps along the line, choose the object yaw away from the +-45 degree boundary")
        full = np.hstack([q, np.full((len(q), 1), gripper)])
        speed = np.abs(np.diff(full[:, :5], axis = 0)) / dt
        accel = np.abs(np.diff(full[:, :5], 2, axis = 0)) / dt ** 2 if len(full) > 2 else np.zeros((1, 5))
        rho = max(float((speed / lim.vmax[:5]).max()), math.sqrt(float((accel / lim.amax[:5]).max())), 1.0)
        if rho <= 1.0 + 1e-9:
            return full
        v_cart, a_cart = v_cart / rho, a_cart / (rho * rho)
    raise RuntimeError("line_move did not converge to the joint limits")

# ---------------------------------------------------------------------------------------------------------------
# the pick-and-place plan
# ---------------------------------------------------------------------------------------------------------------

@dataclass
class Plan:
    q: np.ndarray                                   # (n, 6) commands, one per frame
    segments: List[Tuple[str, int, int]] = field(default_factory = list)      # (name, first row, last row)

    @property
    def t(self) -> np.ndarray:
        return np.arange(len(self.q)) * FRAME

    def append(self, name: str, rows: np.ndarray):
        start = len(self.q)
        self.q = np.vstack([self.q, rows]) if start else rows.copy()
        self.segments.append((name, start, start + len(rows) - 1))

    def segment(self, name: str) -> Tuple[int, int]:
        for n, a, b in self.segments:
            if n == name:
                return a, b
        raise KeyError(name)

def plan_pick_place(kin: IK.ArmKinematics, lim: Limits, q_home: np.ndarray, finger_open: float, pick_xy, pick_yaw: float,
                    place_xy, place_yaw: float, finger_closed: float = 0.0) -> Plan:
    """
    Home, open, approach, descend, close, rise, transfer, descend, release, rise, home.

    `q_home` is the 6-vector of the home pose with the gripper closed. `finger_open` is finger A's position when open (m).
    Raises ValueError when a target is unreachable.
    """
    plan = Plan(q = np.zeros((0, 6)))
    pick_hi = np.array([pick_xy[0], pick_xy[1], APPROACH_Z])
    pick_lo = np.array([pick_xy[0], pick_xy[1], GRASP_Z])
    place_hi = np.array([place_xy[0], place_xy[1], APPROACH_Z])
    place_lo = np.array([place_xy[0], place_xy[1], GRASP_Z])
    for name, p, yaw in (("pick", pick_hi, pick_yaw), ("place", place_hi, place_yaw)):
        sol = kin.solve(p, yaw)
        if not sol.ok:
            raise ValueError(f"{name} approach point: {sol.reason}")
        sol = kin.solve(p - np.array([0, 0, APPROACH_Z - GRASP_Z]), yaw)
        if not sol.ok:
            raise ValueError(f"{name} grasp point: {sol.reason}")
    q_pick_hi = np.append(kin.solve(pick_hi, pick_yaw).q, finger_open)
    q_place_hi = np.append(kin.solve(place_hi, place_yaw).q, finger_closed)
    plan.append("start", hold(q_home, 0.2))
    plan.append("to_pick", sync_move(q_home, q_pick_hi, lim))
    plan.append("settle_pick_hi", hold(q_pick_hi, 0.2))
    plan.append("descend_pick", line_move(kin, pick_hi, pick_lo, pick_yaw, finger_open, lim))
    q = plan.q[-1].copy()
    plan.append("settle_pick_lo", hold(q, 0.3))
    q[5] = finger_closed
    plan.append("close", np.vstack([sync_move(plan.q[-1], q, lim), hold(q, GRIPPER_DWELL)]))
    plan.append("rise_pick", line_move(kin, pick_lo, pick_hi, pick_yaw, finger_closed, lim))
    plan.append("transfer", sync_move(plan.q[-1], q_place_hi, lim))
    plan.append("settle_place_hi", hold(q_place_hi, 0.2))
    plan.append("descend_place", line_move(kin, place_hi, place_lo, place_yaw, finger_closed, lim))
    q = plan.q[-1].copy()
    plan.append("settle_place_lo", hold(q, 0.3))
    q[5] = finger_open
    plan.append("release", np.vstack([sync_move(plan.q[-1], q, lim), hold(q, GRIPPER_DWELL)]))
    plan.append("rise_place", line_move(kin, place_lo, place_hi, place_yaw, finger_open, lim))
    q_home_open = q_home.copy()
    plan.append("return", sync_move(plan.q[-1], q_home_open, lim))
    plan.append("end", hold(q_home_open, 0.4))
    return plan

# ---------------------------------------------------------------------------------------------------------------
# execution through the servo model
# ---------------------------------------------------------------------------------------------------------------

@dataclass
class Log:
    t: np.ndarray               # (n,) s, start of each frame
    q_plan: np.ndarray          # (n, 6)
    q: np.ndarray               # (n, 6) actual, at the end of each frame
    tcp_plan: np.ndarray        # (n, 3) mm, forward kinematics of the plan
    tcp: np.ndarray             # (n, 3) mm, actual (site "tcp")
    saturated: np.ndarray       # (n, 6) bool, the servo was at its force limit at the end of the frame
    force: np.ndarray           # (n, 6) actuator force at the end of the frame

def gravity_offsets(model: mujoco.MjModel, data: mujoco.MjData, q: np.ndarray, bank: SM.ServoBank,
                    kp: Optional[np.ndarray] = None) -> np.ndarray:
    """
    Command offsets (rad, m) that cancel the static sag of each position actuator under gravity at pose `q`.

    `kp` is the stiffness the controller believes the servos have (default: the model's). On hardware it would come from
    a measurement of the sag under a known load (A-15); a wrong value leaves part of the sag.
    """
    data.qpos[:] = model.qpos0
    data.qpos[bank.qadr] = q
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)
    bias = data.qfrc_bias[bank.dadr]
    kp = model.actuator_gainprm[:, 0] if kp is None else kp
    return bias / kp

def execute(model: mujoco.MjModel, par: Dict[str, float], plan: Plan, off: Iterable[str] = (),
            gravity_ff: bool = False, bank: Optional[SM.ServoBank] = None, ff_kp: Optional[np.ndarray] = None,
            start_keyframe: Optional[int] = 0, monitor = None) -> Log:
    """
    Run `plan` one command per frame, from a keyframe of the model (default 0, home) or, with start_keyframe = None,
    from the plan's first row (scene models have no keyframes). `monitor(data)` is called after every physics step.
    """
    data = mujoco.MjData(model)
    bank = bank or SM.ServoBank(model, par, off = off)
    if start_keyframe is None:
        data.qpos[:] = model.qpos0
        data.qpos[bank.qadr] = plan.q[0]
        data.qpos[model.jnt_qposadr[model.joint("finger_b_slide").id]] = plan.q[0][5]
    else:
        mujoco.mj_resetDataKeyframe(model, data, start_keyframe)
    mujoco.mj_forward(model, data)
    bank.reset(data, target = plan.q[0])
    scratch = mujoco.MjData(model)
    site = model.site("tcp").id
    n = len(plan.q)
    log = Log(t = plan.t, q_plan = plan.q, q = np.zeros((n, 6)), tcp_plan = np.zeros((n, 3)), tcp = np.zeros((n, 3)),
              saturated = np.zeros((n, 6), bool), force = np.zeros((n, 6)))
    try:
        for k in range(n):
            cmd = plan.q[k].copy()
            if gravity_ff:
                cmd[:5] += gravity_offsets(model, scratch, plan.q[k], bank, ff_kp)[:5]
            for _ in range(bank.frame_steps):
                bank.apply(data, cmd)
                mujoco.mj_step(model, data)
                if monitor is not None:
                    monitor(data)
            log.q[k] = data.qpos[bank.qadr]
            log.tcp[k] = data.site_xpos[site] * 1e3
            log.force[k] = data.actuator_force
            log.saturated[k] = np.abs(data.actuator_force) >= 0.999 * np.abs(model.actuator_forcerange[:, 1])
            scratch.qpos[:] = model.qpos0
            scratch.qpos[bank.qadr] = plan.q[k]
            mujoco.mj_kinematics(model, scratch)
            log.tcp_plan[k] = scratch.site_xpos[site] * 1e3
    finally:
        bank.restore_limits()
    return log

def tracking_error(log: Log) -> np.ndarray:
    """(n, 3) tool-point error in mm, actual minus plan."""
    return log.tcp - log.tcp_plan