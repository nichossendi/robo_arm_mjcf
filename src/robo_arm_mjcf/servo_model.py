"""
Hobby-servo behaviour for the MuJoCo model.

`sim/robo_arm.xml` holds ideal position actuators (stiffness, damping, a force limit). `ServoBank` wraps the compiled
model and adds, around those actuators, what a hobby servo does that an ideal one does not:

  * **Command frame** (S-04): the command is read once per `servo_frame` (20 ms, the 50 Hz PWM frame) and held.
  * **Quantisation** (A-03): the commanded angle is rounded to a multiple of `servo_quant`.
  * **Latency** (A-06): `servo_latency` is the mean command-to-motion latency as one would measure it (A-06), which already
    contains the mean wait for the next frame, half a frame. The pure delay after the frame is therefore
    `servo_latency - servo_frame / 2` (10 ms for the nominal 20 ms).
  * **Backlash** (A-05): a play operator of total width `servo_backlash` between the command and the angle the loop
    steers to. This is a reduced-order model: in a real servo the potentiometer sits on the output shaft, so the loop
    is closed around the play and the actual offset direction is set by the load. The operator bounds the angle
    error by half the play and gives the lag after a reversal. It does not reproduce the hunting a real servo can show.
  * **Deadband** (A-04): inside `servo_deadband` of the target the drive is zero, so the joint rests anywhere inside it.
  * **Torque-speed limit** (A-02): the torque the servo can deliver in the direction of motion falls linearly from
    the usable torque at standstill to zero at the no-load speed. Braking torque is the full usable torque. This is
    the standard permanent-magnet DC motor line and is an assumption (A-12), not a measurement. With `par["servo_speed_exp"]` = p
    (default 1) the fall is `1 - (v / v_nl) ** p`, the flatter curves of the A-12 range.

Each effect can be switched off on its own (requirement S-03) by naming it in `off`: `frame`, `quantisation`, `latency`,
`backlash`, `deadband`, `speed_limit` (the torque no longer falls with speed, it acts on the torque limit, so it shows only while `torque_limit` is on)
and `torque_limit` (no force limit at all).
`ServoBank(model, par, off = IDEAL)` is the position actuator of `robo_arm.xml` as it stands (stiffness, damping, usable-torque
limit). `off = ALL` removes the torque limit too.

Units follow the joint: radians and N.m for hinges, metres and N for the gripper slide. For the gripper the
servo shaft is the pinion, so angles of the servo are converted with the pinion pitch radius (`pinion_pitch_r`).
Everything is read from the model and `cad/arm_parameters.csv`, nothing is hard-coded here.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Dict, Iterable, Optional

import mujoco
import numpy as np

JOINT_KEYS = ("j1", "j2", "j3", "j4", "j5", "grip")
ALL = ("frame", "quantisation", "latency", "backlash", "deadband", "speed_limit", "torque_limit")
IDEAL = ("frame", "quantisation", "latency", "backlash", "deadband", "speed_limit")   # the actuators of robo_arm.xml as they are

class ServoBank:
    """The six servos of the arm (J1 to J5 and the gripper) around a compiled `robo_arm.xml`."""

    def __init__(self, model: mujoco.MjModel, par: Dict[str, float], off: Iterable[str] = ()):
        if model.nu != 6:
            raise ValueError(f"expected 6 actuators, found {model.nu}")
        self.model = model
        self.off = frozenset(off)
        unknown = self.off - set(ALL)
        if unknown:
            raise ValueError(f"unknown effect(s) {sorted(unknown)}; choose from {ALL}")
        self.dt = float(model.opt.timestep)
        rp = par["pinion_pitch_r"] * 1e-3            # m per rad of the pinion
        self.ratio = np.array([1.0] * 5 + [rp])       # joint units per rad of servo shaft
        self.tau = model.actuator_forcerange[:, 1].copy()               # usable torque (N.m) or total rack force (N)
        self.v_nl = np.array([math.radians(par[f"speed_{k}"]) for k in JOINT_KEYS]) * self.ratio   # no-load speed, joint units/s
        self.quant = math.radians(par["servo_quant"]) * self.ratio
        self.deadband = math.radians(par["servo_deadband"]) * self.ratio
        self.play = math.radians(par["servo_backlash"]) * self.ratio
        self.speed_exp = float(par.get("servo_speed_exp", 1.0))        # A-12: 1 = linear fall of the torque with speed
        self.frame_steps = max(1, int(round(par["servo_frame"] * 1e-3 / self.dt)))
        pure = par["servo_latency"] * 1e-3 - 0.5 * par["servo_frame"] * 1e-3
        self.delay_steps = max(0, int(round(pure / self.dt)))
        self.qadr = np.array([model.jnt_qposadr[model.actuator_trnid[i, 0]] for i in range(6)])
        self.dadr = np.array([model.jnt_dofadr[model.actuator_trnid[i, 0]] for i in range(6)])
        self.ctrlrange = model.actuator_ctrlrange.copy()
        self.reset(None)

    # ------------------------------------------------------------------ state

    def reset(self, data: Optional[mujoco.MjData], target: Optional[np.ndarray] = None):
        """Forget the command history. With `data`, start every servo at its present angle (or at `target`)."""
        q = np.zeros(6) if data is None else data.qpos[self.qadr].copy()
        start = q if target is None else np.asarray(target, float)
        self._buffer = deque([start.copy() for _ in range(self.delay_steps)])
        self._latched = start.copy()
        self._tick = 0
        self._y = start.copy()                      # the angle the loop steers to, after quantisation and play
        self._ref = start.copy()

    # ------------------------------------------------------------------ pieces (public so that tests can check each)

    def torque_limits(self, velocity: np.ndarray):
        """(lower, upper) force limits for the joint velocities (joint units/s): driving falls to 0 at the no-load speed."""
        v = np.asarray(velocity, float)
        if "torque_limit" in self.off:
            big = np.full(6, 1e9)
            return -big, big
        if "speed_limit" in self.off:
            return -self.tau, self.tau.copy()
        drive = self.tau * np.clip(1.0 - (np.abs(v) / self.v_nl) ** self.speed_exp, 0.0, 1.0)
        up = np.where(v >= 0, drive, self.tau)
        lo = np.where(v >= 0, -self.tau, -drive)
        return lo, up

    def _quantise(self, ref: np.ndarray) -> np.ndarray:
        return np.round(ref / self.quant) * self.quant

    def _play(self, y: np.ndarray, u: np.ndarray) -> np.ndarray:
        half = self.play / 2.0
        return np.where(u > y + half, u - half, np.where(u < y - half, u + half, y))

    def _deadband(self, y: np.ndarray, q: np.ndarray) -> np.ndarray:
        e = y - q
        return np.where(np.abs(e) <= self.deadband, q, y - np.sign(e) * self.deadband)

    # ------------------------------------------------------------------ stepping

    def apply(self, data: mujoco.MjData, target: np.ndarray):
        """Set `data.ctrl` and the force limits for the next physics step from the commanded `target`."""
        q = data.qpos[self.qadr]
        v = data.qvel[self.dadr]
        target = np.asarray(target, float)
        if "frame" in self.off or self._tick % self.frame_steps == 0:
            self._latched = target.copy()
        self._tick += 1
        ref = self._latched if "quantisation" in self.off else self._quantise(self._latched)
        if "latency" in self.off or not self.delay_steps:
            delayed = ref
        else:
            self._buffer.append(ref)
            delayed = self._buffer.popleft()
        self._y = delayed.copy() if "backlash" in self.off else self._play(self._y, delayed)
        ctrl = self._y if "deadband" in self.off else self._deadband(self._y, q)
        data.ctrl[:] = np.clip(ctrl, self.ctrlrange[:, 0], self.ctrlrange[:, 1])
        lo, up = self.torque_limits(v)
        self.model.actuator_forcerange[:, 0] = lo
        self.model.actuator_forcerange[:, 1] = up

    def step(self, data: mujoco.MjData, target: np.ndarray, n: int = 1):
        for _ in range(n):
            self.apply(data, target)
            mujoco.mj_step(self.model, data)

    def restore_limits(self):
        """Put the model's force limits back to the usable torque (call when done, the limits are shared with the model)."""
        self.model.actuator_forcerange[:, 0] = -self.tau
        self.model.actuator_forcerange[:, 1] = self.tau