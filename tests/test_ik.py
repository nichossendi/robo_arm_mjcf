"""Inverse kinematics of the whole arm against the analytic kinematics and the generated MuJoCo model."""

import math
from pathlib import Path

import numpy as np
import pytest

from robo_arm_mjcf import arm_parameters as AP
from robo_arm_mjcf import ik as IK
from robo_arm_mjcf import kinematics as K

ROOT = Path(__file__).resolve().parents[1]
PARAMS = ROOT / "cad" / "arm_parameters.csv"
XML = ROOT / "sim" / "robo_arm.xml"

@pytest.fixture(scope = "module")
def kin():
    return IK.ArmKinematics.from_csv(PARAMS)

def task_xyz(n = 2000, z = 15.0, seed = 5):
    xy = K.task_points(n, seed = seed)
    return np.column_stack([xy, np.full(len(xy), z)])

@pytest.mark.parametrize("z", [15.0, 75.0])
def test_f02_reachability_with_the_joint_windows(kin, z):
    xyz = task_xyz(10000, z, seed = 12345)
    yaw = np.random.default_rng(1).uniform(0, math.pi / 2, len(xyz))
    q, reach, within = kin.solve_many(xyz, yaw)
    assert within.mean() >= 0.95          # F-02
    assert within.mean() == 1.0           # and in fact every sampled point

def test_ik_then_fk_returns_the_target_with_the_tool_down(kin):
    xyz = task_xyz(500, 15.0)
    q, reach, within = kin.solve_many(xyz, 0.3)
    assert within.all()
    for target, qq in zip(xyz, q):
        p, axis = kin.fk(qq)
        assert np.allclose(p, target, atol = 1e-8)
        assert np.allclose(axis, [0, 0, -1], atol = 1e-12)
        assert qq[2] < 0                                   # elbow up

def test_roll_is_within_45_degrees_and_periodic_in_the_object_yaw(kin):
    yaw = np.radians(np.linspace(-80, 80, 33))
    obj = np.radians(np.linspace(0, 89.9, 33))
    r = kin.roll_for(yaw, obj)
    assert np.abs(r).max() <= math.radians(45) + 1e-12
    assert np.allclose(kin.roll_for(yaw, obj + math.pi / 2), r)
    assert np.allclose(kin.roll_for(yaw, obj - math.pi), r)

def test_failure_reasons(kin):
    far = kin.solve([400, 0, 15])
    assert not far.ok and far.reason == "out of reach" and np.isnan(far.q[1:4]).all()
    side = kin.solve([150 * math.cos(math.radians(80)), 150 * math.sin(math.radians(80)), 75])
    assert not side.ok and "J1 yaw" in side.reason
    assert kin.solve([150, 0, 75]).ok

mujoco = pytest.importorskip("mujoco")

@pytest.fixture(scope = "module")
def sim():
    m = mujoco.MjModel.from_xml_path(str(XML))
    return m, mujoco.MjData(m)

def test_mujoco_forward_kinematics_reaches_the_ik_target(kin, sim):
    m, d = sim
    rng = np.random.default_rng(3)
    xyz = task_xyz(60, 15.0)[rng.permutation(60)]
    worst = 0.0
    for t in xyz:
        sol = kin.solve(t, rng.uniform(0, math.pi / 2))
        assert sol.ok
        d.qpos[:] = 0.0
        d.qpos[:5] = sol.q
        mujoco.mj_forward(m, d)
        worst = max(worst, float(np.linalg.norm(d.site_xpos[m.site("tcp").id] * 1e3 - t)))
        assert np.allclose(d.site_xmat[m.site("tcp").id].reshape(3, 3)[:, 0], [0, 0, -1], atol = 1e-9)
    assert worst < 1e-4        # mm

def test_roll_puts_the_jaws_on_the_cube_faces(kin, sim):
    """Convention check against the model: the pad-to-pad axis, in the world, is parallel to a face normal of the cube."""
    m, d = sim
    rng = np.random.default_rng(4)
    for _ in range(25):
        t = np.array([rng.uniform(110, 190), rng.uniform(-110, 110), 15.0])
        obj = rng.uniform(0, math.pi / 2)
        sol = kin.solve(t, obj)
        if not sol.ok:
            continue
        d.qpos[:] = 0.0
        d.qpos[:5] = sol.q
        mujoco.mj_forward(m, d)
        v = d.geom_xpos[m.geom("finger_a_pad").id] - d.geom_xpos[m.geom("finger_b_pad").id]
        ang = math.atan2(v[1], v[0])
        assert ang == pytest.approx(kin.jaw_axis_yaw(sol.q), abs = 1e-9) or abs(math.sin(ang - kin.jaw_axis_yaw(sol.q))) < 1e-9
        diff = (ang - obj) % (math.pi / 2)
        assert min(diff, math.pi / 2 - diff) < 1e-9