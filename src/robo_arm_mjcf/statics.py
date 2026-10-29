"""
Mass model and static joint torques of the planar arm (virtual work).

Everything here is a design-stage ESTIMATE. The mass model is a set of point
masses on the links, with masses and positions from the assumptions below. Later,
these are replaced by mass properties exported from Fusion 360.

Torque method. The gravitational potential energy of the point masses is
U(q) = g * sum(m_i * z_i(q)). The static torque each servo must supply is the
partial derivative dU/dq_k with the other actuated coordinates held fixed.
Which coordinates are actuated depends on the actuation topology:

  'relative'        q = (th2, th3, th4): each servo drives its joint relative to the
                    previous link (servo mounted at the joint it drives).
  'absolute_elbow'  q = (th2, psi, th4): the elbow servo sits on the turret and
                    drives the forearm's ABSOLUTE angle psi through a parallelogram
                    linkage (assumed 1:1, frictionless, with a rod of known mass).

Joint torques are returned as magnitudes in N.m. Static only: inertial torques
are not included here (the safety factor of 1.5 in F-03 covers them at this stage).
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Dict, List, Tuple

import numpy as np

from .servos import CATALOGUE, V_HIGH

G = 9.81  # m/s^2
SAFETY_FACTOR = 1.5  # F-03
PARALLEL_EFFICIENCY = 0.8  # two servos on one joint do not share load perfectly (design assumption)

@dataclass(frozen = True)
class MassAssumptions:
    """Design-stage mass assumptions (all replaced by CAD values later on)."""
    structure_g_per_mm: float = 0.30   # printed link, hollow section with walls and some infill
    wire_g_per_mm: float = 0.02        # servo lead along a link
    rod_g_per_mm: float = 0.15         # parallelogram rod (remote elbow only)
    joint_hardware_g: float = 4.0      # horn, screws, bushing per joint
    gripper_structure_g: float = 15.0  # printed gripper body
    fingers_g: float = 20.0            # fingers and linkage
    payload_g: float = 50.0            # docs/REQUIREMENTS.md section 3
    struct_scale: float = 1.0          # multiplies all printed/hardware masses (sensitivity)
    servo_com_back_mm: Dict[str, float] = field(
        default_factory=lambda: {"MG996R": 15.0, "MG90S": 8.0, "SG90": 8.0}
    )  # servo body CoM sits this far behind its output axis, on the proximal link

@dataclass(frozen = True)
class ArmDesign:
    L1: float
    L2: float
    L3: float
    z0: float
    topology: str  # 'baseline' | 'dual_shoulder' | 'remote_elbow'
    shoulder_servo: str = "MG996R"
    elbow_servo: str = "MG996R"
    wrist_servo: str = "MG90S"
    roll_servo: str = "SG90"
    grip_servo: str = "MG90S"

    @property
    def coords(self) -> str:
        return "absolute_elbow" if self.topology == "remote_elbow" else "relative"

    @property
    def n_shoulder_servos(self) -> int:
        return 2 if self.topology == "dual_shoulder" else 1

TOPOLOGIES = ("baseline", "dual_shoulder", "remote_elbow")

@dataclass(frozen = True)
class MassPoint:
    mass_kg: float
    link: int      # 0 = turret (no pitch motion), 1 = upper arm, 2 = forearm, 3 = tool
    s_mm: float    # distance along the link from its proximal joint axis
    label: str = ""

def mass_points(design: ArmDesign, a: MassAssumptions = MassAssumptions(), include_payload: bool = True) -> List[MassPoint]:
    """Point-mass model of everything that moves with the shoulder, plus the payload."""
    k = a.struct_scale
    pts: List[MassPoint] = []

    def add(mass_g: float, link: int, s_mm: float, label: str) -> None:
        pts.append(MassPoint(mass_g / 1000.0, link, s_mm, label))

    sh, el = CATALOGUE[design.shoulder_servo], CATALOGUE[design.elbow_servo]
    wr, ro, gr = CATALOGUE[design.wrist_servo], CATALOGUE[design.roll_servo], CATALOGUE[design.grip_servo]
    back = a.servo_com_back_mm

    # Shoulder servo(s): body fixed to the turret.
    for i in range(design.n_shoulder_servos):
        add(sh.mass_g, 0, 0.0, f"shoulder servo {i + 1}")

    # Elbow servo: on the upper arm at the elbow or on the turret if driven remotely.
    if design.topology == "remote_elbow":
        add(el.mass_g, 0, 0.0, "elbow servo (turret)")
        add(a.rod_g_per_mm * design.L1 * k, 1, design.L1 / 2.0, "parallelogram rod")
    else:
        add(el.mass_g, 1, design.L1 - back[design.elbow_servo], "elbow servo")

    # Links: structure plus wiring, at mid-length.
    add((a.structure_g_per_mm + a.wire_g_per_mm) * design.L1 * k, 1, design.L1 / 2.0, "upper arm")
    add((a.structure_g_per_mm + a.wire_g_per_mm) * design.L2 * k, 2, design.L2 / 2.0, "forearm")

    # Wrist pitch servo: body on the forearm at the wrist.
    add(wr.mass_g, 2, design.L2 - back[design.wrist_servo], "wrist pitch servo")

    # Joint hardware (horns, screws) on the distal side of each joint.
    add(a.joint_hardware_g * k, 1, 0.0, "shoulder hardware")
    add(a.joint_hardware_g * k, 2, 0.0, "elbow hardware")
    add(a.joint_hardware_g * k, 3, 0.0, "wrist hardware")
    add(a.joint_hardware_g * k, 3, 40.0, "roll hardware")

    # Tool stack: roll servo, gripper servo, gripper body, fingers.
    add(ro.mass_g, 3, 20.0, "roll servo")
    add(gr.mass_g, 3, design.L3 - 45.0, "gripper servo")
    add(a.gripper_structure_g * k, 3, design.L3 - 40.0, "gripper body")
    add(a.fingers_g * k, 3, design.L3 - 20.0, "fingers")

    if include_payload:
        add(a.payload_g, 3, design.L3, "payload")
    return pts

def _absolute_angles(q2, q3, q4, coords: str):
    """Absolute link angles (th2, psi, phi) from actuated coordinates."""
    if coords == "relative":
        psi = q2 + q3
    elif coords == "absolute_elbow":
        psi = q3
    else:
        raise ValueError(f"unknown coords {coords!r}")
    return q2, psi, psi + q4

def _positions(design: ArmDesign, pts: List[MassPoint], th2, psi, phi) -> Tuple[np.ndarray, np.ndarray]:
    """Horizontal distance r and height z (both in metres) of each mass point; shape (n_pts, ...)."""
    L1, L2, z0 = design.L1 / 1000.0, design.L2 / 1000.0, design.z0 / 1000.0
    th2, psi, phi = np.broadcast_arrays(np.asarray(th2, float), np.asarray(psi, float), np.asarray(phi, float))
    ex, ez = L1 * np.cos(th2), z0 + L1 * np.sin(th2)
    wx, wz = ex + L2 * np.cos(psi), ez + L2 * np.sin(psi)
    rs, zs = [], []
    for p in pts:
        s = p.s_mm / 1000.0
        if p.link == 0:
            rs.append(np.zeros_like(th2))
            zs.append(np.full_like(th2, z0))
        elif p.link == 1:
            rs.append(s * np.cos(th2))
            zs.append(z0 + s * np.sin(th2))
        elif p.link == 2:
            rs.append(ex + s * np.cos(psi))
            zs.append(ez + s * np.sin(psi))
        else:
            rs.append(wx + s * np.cos(phi))
            zs.append(wz + s * np.sin(phi))
    return np.stack(rs), np.stack(zs)

def potential_energy(design: ArmDesign, pts: List[MassPoint], q2, q3, q4):
    """Gravitational potential energy (J) at actuated coordinates (q2, q3, q4)."""
    th2, psi, phi = _absolute_angles(q2, q3, q4, design.coords)
    _, z = _positions(design, pts, th2, psi, phi)
    m = np.array([p.mass_kg for p in pts]).reshape((-1,) + (1,) * np.ndim(th2))
    return G * np.sum(m * z, axis = 0)

def joint_torques(design: ArmDesign, th2, th3, th4, a: MassAssumptions = MassAssumptions(), include_payload: bool = True):
    """
    Static gravity torques (N.m, magnitudes) the shoulder, elbow and wrist servos must hold.

    Inputs are the RELATIVE joint angles from IK. For the remote-elbow topology the
    elbow torque returned is the torque on the absolute-forearm-angle actuator.
    """
    pts = mass_points(design, a, include_payload)
    th2, th3, th4 = (np.asarray(x, float) for x in (th2, th3, th4))
    q2, q3, q4 = th2, (th2 + th3 if design.coords == "absolute_elbow" else th3), th4
    h = 1e-6
    taus = []
    for axis in range(3):
        d = [0.0, 0.0, 0.0]
        d[axis] = h
        up = potential_energy(design, pts, q2 + d[0], q3 + d[1], q4 + d[2])
        dn = potential_energy(design, pts, q2 - d[0], q3 - d[1], q4 - d[2])
        taus.append(np.abs((up - dn) / (2.0 * h)))
    return taus[0], taus[1], taus[2]

def yaw_inertia(design: ArmDesign, th2, th3, th4, a: MassAssumptions = MassAssumptions(), include_payload: bool = True):
    """Moment of inertia (kg.m^2) of the pitching arm about the vertical J1 axis (point masses)."""
    pts = mass_points(design, a, include_payload)
    th2, th3, th4 = (np.asarray(x, float) for x in (th2, th3, th4))
    t2, psi, phi = _absolute_angles(th2, th3 if design.coords == "relative" else th2 + th3, th4, design.coords)
    r, _ = _positions(design, pts, t2, psi, phi)
    m = np.array([p.mass_kg for p in pts]).reshape((-1,) + (1,) * np.ndim(th2))
    return np.sum(m * r * r, axis = 0)

def moving_mass_kg(design: ArmDesign, a: MassAssumptions = MassAssumptions(), include_payload: bool = False) -> float:
    """Total mass of all point masses (servos, structure, hardware), optionally with payload."""
    return float(sum(p.mass_kg for p in mass_points(design, a, include_payload)))

def capacity_nm(design: ArmDesign, joint: str, volts: float = V_HIGH, derate: float = 0.6,
                sharing: float = PARALLEL_EFFICIENCY) -> float:
    """
    Usable torque capacity of the servo(s) driving a joint: 'shoulder', 'elbow' or 'wrist'.

    `sharing` is the load-sharing efficiency of two servos on one joint (assumption A-11). It applies only
    to the two-servo shoulder.
    """
    if joint == "shoulder":
        n = design.n_shoulder_servos
        eff = sharing if n > 1 else 1.0
        return n * eff * CATALOGUE[design.shoulder_servo].usable_torque_nm(volts, derate)
    if joint == "elbow":
        return CATALOGUE[design.elbow_servo].usable_torque_nm(volts, derate)
    if joint == "wrist":
        return CATALOGUE[design.wrist_servo].usable_torque_nm(volts, derate)
    raise ValueError(f"unknown joint {joint!r}")

def utilisation(design: ArmDesign, tau: Tuple, volts: float = V_HIGH, derate: float = 0.6,
               sharing: float = PARALLEL_EFFICIENCY) -> Tuple:
    """Per-joint utilisation = SAFETY_FACTOR * torque / capacity. F-03 requires <= 1."""
    return tuple(
        SAFETY_FACTOR * t / capacity_nm(design, j, volts, derate, sharing)
        for t, j in zip(tau, ("shoulder", "elbow", "wrist"))
    )

def with_assumptions(a: MassAssumptions, **kw) -> MassAssumptions:
    return replace(a, **kw)