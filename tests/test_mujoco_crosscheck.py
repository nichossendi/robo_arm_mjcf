"""
Independent check of the static-torque code against MuJoCo's rigid-body dynamics.

src/robo_arm_mjcf/statics.py gets joint torques from the gradient of gravitational
potential energy (virtual work). MuJoCo computes the gravity load on each joint with
its own recursive Newton-Euler code. The two share no code, so agreement means the
joint-angle conventions, lever arms and mass positions in statics.py are consistent
with a real physics engine, which is the engine the simulation will use later.

MuJoCo's qfrc_bias at zero velocity equals dU/dq for gravity, i.e. the torque a servo
must supply to hold the pose. The test model is the tree 'upper arm -> forearm -> tool'
with the point masses from mass_points(). For the remote-elbow topology (elbow servo on
the turret driving the forearm's absolute angle) the generalised forces are obtained from
the tree's by the chain rule: shoulder = a2 - a3, elbow = a3, wrist = a4.
"""

import math

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf.kinematics import fk_planar, ik_planar, task_points, to_polar  # noqa: E402
from robo_arm_mjcf.statics import ArmDesign, TOPOLOGIES, joint_torques, mass_points  # noqa: E402

MM = 1e-3

def build_model(design: ArmDesign, include_payload: bool = True):
    """MJCF of the planar tree with every point mass as a tiny sphere on its link."""
    pts = mass_points(design, include_payload = include_payload)
    by_link = {1: [], 2: [], 3: []}
    for p in pts:
        if p.link in by_link:  # link 0 (turret) never moves with the pitch joints
            by_link[p.link].append(p)

    def geoms(link):
        return "\n".join(
            f'<geom type = "sphere" size = "0.001" pos = "{p.s_mm * MM:.9f} 0 0" mass = "{p.mass_kg:.9f}" '
            f'contype="0" conaffinity = "0"/>'
            for p in by_link[link]
        )

    xml = f"""
    <mujoco>
      <option gravity="0 0 -9.81" timestep = "0.001"/>
      <worldbody>
        <body name = "upper" pos = "0 0 {design.z0 * MM:.9f}">
          <joint name = "j2" type = "hinge" axis = "0 -1 0"/>
          {geoms(1)}
          <body name = "fore" pos = "{design.L1 * MM:.9f} 0 0">
            <joint name = "j3" type = "hinge" axis = "0 -1 0"/>
            {geoms(2)}
            <body name = "tool" pos = "{design.L2 * MM:.9f} 0 0">
              <joint name = "j4" type = "hinge" axis = "0 -1 0"/>
              {geoms(3)}
              <site name = "tcp" pos = "{design.L3 * MM:.9f} 0 0"/>
            </body>
          </body>
        </body>
      </worldbody>
    </mujoco>
    """
    return mujoco.MjModel.from_xml_string(xml)

def hold_torques_mujoco(model, th2, th3, th4):
    data = mujoco.MjData(model)
    data.qpos[:] = [th2, th3, th4]
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)
    return data.qfrc_bias.copy(), data.site_xpos[0].copy()

def sample_poses(design: ArmDesign, n: int = 40, seed: int = 3):
    """Reachable joint-angle triples from IK at random task points, tool pointing down."""
    xy = task_points(n, seed = seed, x_centre = 150.0, include_corners = False)
    r, _ = to_polar(xy)
    out = []
    for z in (15.0, 75.0):
        t2, t3, t4, ok = ik_planar(r, np.full_like(r, z), -math.pi / 2, design.L1, design.L2, design.L3, design.z0)
        out += [(a, b, c) for a, b, c, k in zip(t2, t3, t4, ok) if k]
    assert len(out) >= n  # at least half of the requested poses must be reachable
    return out

DESIGNS = [ArmDesign(140.0, 140.0, 100.0, 60.0, t) for t in TOPOLOGIES] + [
    ArmDesign(120.0, 150.0, 110.0, 80.0, "baseline"),
]

@pytest.mark.parametrize("design", DESIGNS, ids = lambda d: f"{d.topology}-{d.L1:g}-{d.L2:g}")
def test_mujoco_tcp_position_matches_fk(design):
    model = build_model(design)
    for th2, th3, th4 in sample_poses(design, n = 10):
        _, site = hold_torques_mujoco(model, th2, th3, th4)
        tcp = fk_planar(th2, th3, th4, design.L1, design.L2, design.L3, design.z0)["tcp"]
        np.testing.assert_allclose([site[0], site[2]], tcp * MM, atol = 1e-9)
        assert abs(site[1]) < 1e-12  # stays in the vertical plane

@pytest.mark.parametrize("design", DESIGNS, ids = lambda d: f"{d.topology}-{d.L1:g}-{d.L2:g}")
@pytest.mark.parametrize("payload", [True, False])
def test_static_torques_match_mujoco_gravity_load(design, payload):
    model = build_model(design, include_payload = payload)
    for th2, th3, th4 in sample_poses(design):
        bias, _ = hold_torques_mujoco(model, th2, th3, th4)
        a2, a3, a4 = bias
        if design.topology == "remote_elbow":
            expected = (abs(a2 - a3), abs(a3), abs(a4))
        else:
            expected = (abs(a2), abs(a3), abs(a4))
        got = joint_torques(design, th2, th3, th4, include_payload = payload)
        np.testing.assert_allclose([float(g) for g in got], expected, rtol = 1e-5, atol = 1e-8)

def lever_arm_torques(design: ArmDesign, th2, th3, th4):
    """Textbook statics: torque about each pitch axis = g * sum(mass * horizontal lever arm) of
    everything beyond it. Only the 'baseline' topology (each servo mounted at its own joint)."""
    pts = mass_points(design)
    L1, L2 = design.L1 * MM, design.L2 * MM
    psi, phi = th2 + th3, th2 + th3 + th4
    ex = L1 * math.cos(th2)                      # elbow, horizontal distance from the shoulder axis
    wx = ex + L2 * math.cos(psi)                 # wrist
    g = 9.81
    sh = el = wr = 0.0
    for p in pts:
        s = p.s_mm * MM
        if p.link == 1:
            x = s * math.cos(th2)
            sh += p.mass_kg * x
        elif p.link == 2:
            x = ex + s * math.cos(psi)
            sh += p.mass_kg * x
            el += p.mass_kg * (x - ex)
        elif p.link == 3:
            x = wx + s * math.cos(phi)
            sh += p.mass_kg * x
            el += p.mass_kg * (x - ex)
            wr += p.mass_kg * (x - wx)
    return g * sh, g * el, g * wr

def test_three_methods_agree_at_the_far_corner_pose():
    """
    Lever-arm sum, energy gradient (statics.py) and MuJoCo give the same torques.

    Pose: baseline 140/140/100/60, target at r = 243 mm (near the far corner of the areas), height 15 mm,
    tool pointing down. Regression values 0.4661 / 0.2021 N.m were cross-checked by all three methods.
    """
    design = ArmDesign(140.0, 140.0, 100.0, 60.0, "baseline")
    t2, t3, t4, ok = ik_planar(243.0, 15.0, -math.pi / 2, design.L1, design.L2, design.L3, design.z0)
    assert bool(ok)
    th = (float(t2), float(t3), float(t4))
    lever = lever_arm_torques(design, *th)
    energy = [float(x) for x in joint_torques(design, *th)]
    bias, _ = hold_torques_mujoco(build_model(design), *th)
    np.testing.assert_allclose(energy, lever, rtol = 1e-6, atol = 1e-9)
    np.testing.assert_allclose(np.abs(bias), lever, rtol = 1e-6, atol = 1e-9)
    assert lever[0] == pytest.approx(0.4661, abs = 2e-4)
    assert lever[1] == pytest.approx(0.2021, abs = 2e-4)
    assert lever[2] == pytest.approx(0.0, abs = 1e-9)  # tool vertical, its mass is on the wrist axis (model assumption)