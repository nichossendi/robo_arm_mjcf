import numpy as np
import pytest

from robo_arm_mjcf.kinematics import ik_planar
from robo_arm_mjcf.statics import (
    ArmDesign, MassAssumptions, MassPoint, G, capacity_nm, joint_torques, mass_points,
    moving_mass_kg, potential_energy, utilisation, yaw_inertia, SAFETY_FACTOR,
)
import robo_arm_mjcf.statics as statics

class OnePoint:
    """Context manager that swaps the mass model for a single hand-placed point mass."""

    def __init__(self, point):
        self.point = point

    def __enter__(self):
        self._orig = statics.mass_points
        statics.mass_points = lambda design, a = None, include_payload = True: [self.point]

    def __exit__(self, *exc):
        statics.mass_points = self._orig

D_REL = ArmDesign(130, 130, 100, 90, "baseline")
D_REM = ArmDesign(130, 130, 100, 90, "remote_elbow")

def test_point_mass_on_upper_arm_torque_closed_form():
    m, s = 0.1, 80.0
    th2 = 0.6
    with OnePoint(MassPoint(m, 1, s)):
        t2, t3, t4 = joint_torques(D_REL, th2, -0.5, -1.0)
    assert t2 == pytest.approx(m * G * (s / 1000) * np.cos(th2), rel = 1e-6)
    assert t3 == pytest.approx(0.0, abs = 1e-6)
    assert t4 == pytest.approx(0.0, abs = 1e-6)

def test_point_mass_at_tcp_horizontal_arm_torques():
    # Straight, horizontal arm with a payload at the tip: torque = m g x lever arm for every joint.
    m = 0.05
    with OnePoint(MassPoint(m, 3, 100.0)):
        t2, t3, t4 = joint_torques(D_REL, 0.0, 0.0, 0.0)
    assert t2 == pytest.approx(m * G * (130 + 130 + 100) / 1000, rel = 1e-6)
    assert t3 == pytest.approx(m * G * (130 + 100) / 1000, rel = 1e-6)
    assert t4 == pytest.approx(m * G * 100 / 1000, rel = 1e-6)

def test_tool_pointing_down_has_no_wrist_torque():
    with OnePoint(MassPoint(0.05, 3, 100.0)):
        _, _, t4 = joint_torques(D_REL, 0.8, -1.0, -np.pi / 2 - 0.8 + 1.0)
    assert t4 == pytest.approx(0.0, abs = 1e-6)

def test_remote_elbow_splits_forearm_load_off_the_shoulder():
    # A point mass on the forearm: with a remote elbow the shoulder only supports it at the elbow
    # (lever arm L1 cos th2) and the elbow actuator carries the forearm lever (s cos psi).
    m, s = 0.1, 90.0
    th2, th3 = 0.7, -0.9
    psi = th2 + th3
    with OnePoint(MassPoint(m, 2, s)):
        r2, r3, _ = joint_torques(D_REM, th2, th3, 0.0)
        b2, b3, _ = joint_torques(D_REL, th2, th3, 0.0)
    assert r2 == pytest.approx(m * G * 0.130 * np.cos(th2), rel = 1e-6)
    assert r3 == pytest.approx(m * G * (s / 1000) * np.cos(psi), rel = 1e-6)
    # Baseline shoulder carries the sum of the two moments' horizontal levers.
    assert b2 == pytest.approx(m * G * (0.130 * np.cos(th2) + (s / 1000) * np.cos(psi)), rel = 1e-6)
    assert b3 == pytest.approx(r3, rel = 1e-6)

def test_remote_and_baseline_shoulder_torque_identity_on_full_model():
    # tau2(relative) = tau2(absolute-elbow) + tau_psi  for identical masses of the same links.
    # Use designs with identical mass points on links 1-3 by comparing baseline to dual_shoulder
    # (same coordinates, same link masses) and checking the remote model against it.
    th2, th3, th4, ok = ik_planar(np.array([200.0]), np.array([15.0]), np.array([-np.pi / 2]), 130, 130, 100, 90)
    assert ok.all()
    a = MassAssumptions()
    # Mass points on links 1..3 excluding the elbow servo / rod differences:
    pts_b = [p for p in mass_points(D_REL, a) if p.link >= 1 and p.label != "elbow servo"]
    pts_r = [p for p in mass_points(D_REM, a) if p.link >= 1 and p.label != "parallelogram rod"]
    labels_b = sorted(p.label for p in pts_b)
    labels_r = sorted(p.label for p in pts_r)
    assert labels_b == labels_r
    with OnePoint(MassPoint(1e-9, 0, 0.0)):
        pass  # sanity: context manager restores
    orig = statics.mass_points
    try:
        statics.mass_points = lambda d, a_ = None, include_payload = True: pts_b
        tb = joint_torques(D_REL, th2, th3, th4)
        statics.mass_points = lambda d, a_ = None, include_payload = True: pts_r
        tr = joint_torques(D_REM, th2, th3, th4)
    finally:
        statics.mass_points = orig
    assert tb[0] == pytest.approx(tr[0] + tr[1], rel = 1e-5)
    assert tb[1] == pytest.approx(tr[1], rel = 1e-5)
    assert tb[2] == pytest.approx(tr[2], rel = 1e-5)

def test_turret_mass_adds_no_pitch_torque():
    with OnePoint(MassPoint(1.0, 0, 0.0)):
        t = joint_torques(D_REL, 0.4, -0.3, -1.0)
    assert all(x == pytest.approx(0.0, abs = 1e-6) for x in t)

def test_potential_energy_of_point_mass():
    with OnePoint(MassPoint(0.2, 1, 100.0)):
        U = potential_energy(D_REL, statics.mass_points(D_REL), 0.5, -0.5, 0.0)
    assert U == pytest.approx(0.2 * G * (0.090 + 0.100 * np.sin(0.5)))

def test_yaw_inertia_of_point_mass():
    with OnePoint(MassPoint(0.05, 3, 100.0)):
        I = yaw_inertia(D_REL, 0.0, 0.0, 0.0)
    assert I == pytest.approx(0.05 * (0.130 + 0.130 + 0.100) ** 2)

def test_remote_elbow_inertia_uses_absolute_forearm_angle():
    # Same physical pose in either coordinate convention must give the same inertia for the same points.
    pts = [MassPoint(0.1, 2, 90.0), MassPoint(0.05, 3, 100.0)]
    th2, th3, th4 = 0.7, -0.9, -1.2
    with OnePoint(pts[0]):
        pass
    orig = statics.mass_points
    try:
        statics.mass_points = lambda d, a_ = None, include_payload = True: pts
        i_rel = yaw_inertia(D_REL, th2, th3, th4)
        i_rem = yaw_inertia(D_REM, th2, th3, th4)
    finally:
        statics.mass_points = orig
    assert i_rel == pytest.approx(i_rem, rel = 1e-12)

def test_mass_points_labels_and_payload_toggle():
    with_p = moving_mass_kg(D_REL, include_payload = True)
    without = moving_mass_kg(D_REL, include_payload = False)
    assert with_p - without == pytest.approx(0.050)
    assert any(p.label == "payload" for p in mass_points(D_REL))
    assert not any(p.label == "payload" for p in mass_points(D_REL, include_payload = False))

def test_remote_elbow_has_rod_and_no_elbow_servo_on_arm():
    labels = [p.label for p in mass_points(D_REM)]
    assert "parallelogram rod" in labels and "elbow servo" not in labels and "elbow servo (turret)" in labels

def test_dual_shoulder_has_two_turret_servos_and_double_capacity():
    d = ArmDesign(130, 130, 100, 90, "dual_shoulder")
    labels = [p.label for p in mass_points(d)]
    assert sum(1 for l in labels if l.startswith("shoulder servo")) == 2
    single = capacity_nm(D_REL, "shoulder")
    assert capacity_nm(d, "shoulder") == pytest.approx(2 * 0.8 * single)

def test_utilisation_definition():
    tau = (0.2, 0.1, 0.01)
    u = utilisation(D_REL, tau)
    assert u[0] == pytest.approx(SAFETY_FACTOR * 0.2 / capacity_nm(D_REL, "shoulder"))
    assert u[2] == pytest.approx(SAFETY_FACTOR * 0.01 / capacity_nm(D_REL, "wrist"))

def test_struct_scale_changes_only_printed_masses():
    base = moving_mass_kg(D_REL)
    heavy = moving_mass_kg(D_REL, MassAssumptions(struct_scale = 1.3))
    assert heavy > base
    # Servo masses are fixed: heavier than 1.3x total would mean servo masses were scaled too.
    assert heavy < 1.3 * base