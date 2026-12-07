"""
Domain randomisation of the assumption register (`docs/PROTOCOL.md` sections 4 and 8).

At scale k, each parameter listed in section 8 is drawn uniformly, once per episode, from its k = 1 range scaled about the nominal
value: `[nominal + k (low - nominal), nominal + k (high - nominal)]`, then clipped to the physical floor and ceiling of `LIMITS`
(a value below zero or a latency shorter than the half frame the model already contains, has no meaning). The generator is
`default_rng(SeedSequence([seed, family_id, STREAM_DR]))`. A-09 and A-10 keep their own streams (`system.py`, `camera.py`).
Parameters are drawn in the fixed order of `ORDER`, so adding one later cannot change the others of an existing draw.

The plant is randomised, the controller is not: the planner, the trajectory limits and the gravity feed-forward keep the nominal
model (a controller does not know the true servo), so `apply` returns the changed parameter table for the servo bank and the
nominal stiffness for the feed-forward.

What each assumption changes in the plant:
  A-01 usable torque fraction      forcerange of all six actuators (and the stiffness kp = torque / saturation error)
  A-02 no-load speed fraction      speed_* of the servo bank
  A-03 to A-06                     quantisation, deadband, backlash and latency of the servo bank
  A-07 friction                    friction coefficient of the cube and both pads
  A-08 object mass                 mass and inertia of the cube
  A-11 shoulder load sharing       torque of J2 (two servos) relative to twice the single-servo torque
  A-12 torque-speed law            exponent p in 1 - (v / v_nl) ** p
  A-13 servo inertia               armature of the joints (the gripper racks share the pinion's, as in mjcf_build)
  A-14 viscous friction            damping of the joints (the gripper as in mjcf_build)
  A-15 saturation error            stiffness kp = torque / error, kv = 0.05 kp
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Tuple

import mujoco
import numpy as np

STREAM_DR = 100
JOINT_NAMES = ("J1_yaw", "J2_shoulder", "J3_elbow", "J4_wrist_pitch", "J5_wrist_roll")
KEYS = ("j1", "j2", "j3", "j4", "j5")
FINGERS = ("finger_a_slide", "finger_b_slide")
PADS = ("finger_a_pad", "finger_b_pad")

# id: (name, nominal, low at k = 1, high at k = 1), the table of PROTOCOL section 8 (A-09 and A-10 are drawn elsewhere).
RANGES: Dict[str, Tuple[str, float, float, float]] = {
    "A-01": ("torque_fraction", 0.6, 0.4, 0.8),
    "A-02": ("speed_fraction", 1.0, 0.7, 1.0),
    "A-03": ("quantisation_deg", 0.5, 0.25, 1.0),
    "A-04": ("deadband_deg", 0.5, 0.0, 1.5),
    "A-05": ("backlash_deg", 0.5, 0.0, 2.0),
    "A-06": ("latency_ms", 20.0, 10.0, 40.0),
    "A-07": ("friction", 0.6, 0.3, 1.0),
    "A-08": ("object_mass_g", 20.0, 14.0, 26.0),
    "A-11": ("load_sharing", 0.8, 0.6, 0.95),
    "A-12": ("speed_exponent", 1.0, 1.0, 1.5),
    "A-13": ("servo_inertia", 0.0005, 0.0002, 0.005),
    "A-14": ("viscous_fraction", 0.1, 0.03, 0.3),
    "A-15": ("saturation_error_deg", 7.5, 2.5, 15.0),
}
ORDER = tuple(RANGES)
# Physical floors and ceilings (low, high) applied after scaling by k. At k = 1 none of them is active.
LIMITS: Dict[str, Tuple[float, float]] = {
    "A-01": (0.05, 1.0), "A-02": (0.1, 1.0), "A-03": (0.01, 10.0), "A-04": (0.0, 10.0), "A-05": (0.0, 10.0),
    "A-06": (10.0, 200.0), "A-07": (0.05, 3.0), "A-08": (2.0, 100.0), "A-11": (0.2, 1.0), "A-12": (1.0, 3.0),
    "A-13": (2e-5, 0.05), "A-14": (0.0, 2.0), "A-15": (1.0, 45.0),
}

@dataclass(frozen = True)
class Draw:
    k: float
    values: Dict[str, float]            # by assumption id

    def __getitem__(self, aid: str) -> float:
        return self.values[aid]

def scaled_range(aid: str, k: float) -> Tuple[float, float]:
    _, nom, lo, hi = RANGES[aid]
    a, b = nom + k * (lo - nom), nom + k * (hi - nom)
    fl, ce = LIMITS[aid]
    return min(max(a, fl), ce), min(max(b, fl), ce)

def draw(seed: int, family_id: int, k: float) -> Draw:
    """The randomised parameters of one episode. k = 0 gives the nominal values without touching the generator."""
    if k < 0:
        raise ValueError("k must be >= 0")
    rng = np.random.default_rng(np.random.SeedSequence([seed, family_id, STREAM_DR]))
    out = {}
    for aid in ORDER:
        lo, hi = scaled_range(aid, k)
        u = rng.uniform(lo, hi)                # always drawn, so that the stream does not depend on k
        out[aid] = RANGES[aid][1] if k == 0 else float(u)
    return Draw(k, out)

def nominal_stiffness(model: mujoco.MjModel) -> np.ndarray:
    """Position gains of the six actuators as the controller knows them (before any randomisation)."""
    return model.actuator_gainprm[:, 0].copy()

def apply(model: mujoco.MjModel, par: Dict[str, float], d: Draw) -> Dict[str, float]:
    """Change the compiled scene `model` in place to the randomised plant and return the parameter table for its servo bank."""
    if d.k == 0:
        return dict(par)
    p = dict(par)
    t_scale = d["A-01"] / RANGES["A-01"][1]
    s_scale = d["A-02"] / RANGES["A-02"][1]
    share = d["A-11"] / RANGES["A-11"][1]
    for key in KEYS:
        p[f"torque_{key}"] = par[f"torque_{key}"] * t_scale * (share if key == "j2" else 1.0)
    for key in KEYS + ("grip",):
        p[f"speed_{key}"] = par[f"speed_{key}"] * s_scale
    p["grip_force_max"] = par["grip_force_max"] * t_scale
    p["servo_quant"], p["servo_deadband"], p["servo_backlash"] = d["A-03"], d["A-04"], d["A-05"]
    p["servo_latency"] = d["A-06"]
    p["servo_armature"], p["servo_friction"], p["servo_sat_error"] = d["A-13"], d["A-14"], d["A-15"]
    p["servo_speed_exp"] = d["A-12"]
    sat = math.radians(d["A-15"])
    mm = 1e-3
    rp = par["pinion_pitch_r"] * mm
    for i, key in enumerate(KEYS):                                   # J1 to J5
        t = p[f"torque_{key}"]
        kp = t / sat
        model.actuator_gainprm[i, 0], model.actuator_biasprm[i, 1], model.actuator_biasprm[i, 2] = kp, -kp, -0.05 * kp
        model.actuator_forcerange[i] = (-t, t)
        dof = model.jnt_dofadr[model.joint(JOINT_NAMES[i]).id]
        model.dof_armature[dof] = p["servo_armature"]
        model.dof_damping[dof] = p["servo_friction"] * t / math.radians(p[f"speed_{key}"])
    fmax = p["grip_force_max"]
    kp_g = fmax / (sat * rp)
    model.actuator_gainprm[5, 0], model.actuator_biasprm[5, 1], model.actuator_biasprm[5, 2] = kp_g, -kp_g, -0.05 * kp_g
    model.actuator_forcerange[5] = (-fmax, fmax)
    for name in FINGERS:
        dof = model.jnt_dofadr[model.joint(name).id]
        model.dof_armature[dof] = 0.5 * p["servo_armature"] / rp ** 2
        model.dof_damping[dof] = 0.5 * p["servo_friction"] * fmax / (math.radians(p["speed_grip"]) * rp)
    for name in PADS + ("cube",):
        model.geom_friction[model.geom(name).id, 0] = d["A-07"]
    body = model.body("cube").id
    m = d["A-08"] * 1e-3
    model.body_inertia[body] *= m / model.body_mass[body]
    model.body_mass[body] = m
    return p