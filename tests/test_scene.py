"""The physics scene and the planning scene built around the arm."""

from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import ik as IK  # noqa: E402
from robo_arm_mjcf import planner as P  # noqa: E402
from robo_arm_mjcf import scenario as SCN  # noqa: E402
from robo_arm_mjcf import scene as SC  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(not SC.XML.exists(), reason = "run scripts/build_mjcf.py first")

@pytest.fixture(scope = "module")
def kin():
    return IK.ArmKinematics(AP.read(ROOT / "cad" / "arm_parameters.csv"))

@pytest.fixture(scope = "module")
def sc():
    return SCN.make_scenario(0, "S2")

def test_collision_bits(sc):
    m = SC.build_scene(sc, dynamic = True)
    for name in ("table", "cube", "obstacle_0", "obstacle_1"):
        g = m.geom(name)
        assert g.contype[0] == SC.ENV and g.conaffinity[0] == SC.ENV | SC.ARM
    arm = [i for i in range(m.ngeom) if m.geom_contype[i] == SC.ARM]
    assert len(arm) >= 10 and all(m.geom_conaffinity[i] == 0 for i in arm)
    names = {m.geom(i).name for i in arm}
    assert {"finger_a_pad", "finger_b_pad", "upper_arm_vis"} <= names
    assert not names & (SC.BASE_GEOMS | SC.FINGER_MESHES)

def test_dynamic_bodies_have_their_own_inertia(sc):
    """Regression: MjSpec leaves the inertial frame of a free body at its world pose, which threw the cube off the table."""
    m = SC.build_scene(sc, dynamic = True)
    for name in ("cube", "obstacle_0", "obstacle_1"):
        b = m.body(name)
        assert np.allclose(b.ipos, 0.0) and np.allclose(b.iquat, [1, 0, 0, 0])
    assert m.body("cube").mass[0] == pytest.approx(SC.CUBE_MASS)

def test_cube_rests_on_the_table_with_the_arm_away(sc, kin):
    m = SC.build_scene(sc, dynamic = True)
    d = mujoco.MjData(m)
    q = kin.solve(np.array([150.0, 0.0, 150.0]), 0.0).q
    d.qpos[:5] = q
    mujoco.mj_forward(m, d)
    cq = m.jnt_qposadr[m.body_jntadr[m.body("cube").id]]
    start = d.qpos[cq:cq + 3].copy()
    for _ in range(500):
        mujoco.mj_step(m, d)
    assert np.linalg.norm(d.qpos[cq:cq + 2] - start[:2]) < 1e-3
    assert abs(d.qpos[cq + 2] - 0.015) < 5e-4

def test_planning_scene_is_static(sc):
    m = SC.build_scene(sc, dynamic = False, clearance_mm = 8)
    assert m.nq == 7                                   # 5 joints and the two fingers, nothing free
    assert m.geom("obstacle_0").margin[0] == pytest.approx(0.008)

def contact_geoms(chk):
    d, m = chk.data, chk.model
    return {m.geom(g).name for c in d.contact[:d.ncon] for g in (c.geom1, c.geom2)}

def test_ready_and_pick_poses_are_free_and_a_body_in_the_way_is_found(sc, kin):
    chk = P.CollisionChecker(sc)
    ready = kin.solve(np.array([150.0, 0.0, 150.0]), 0.0).q
    assert not chk.collides(ready, 0.0)
    pick_hi = kin.solve(np.array([*sc.pick_xy, 75.0]), sc.yaw).q
    assert not chk.collides(pick_hi, 0.0) and not chk.collides(pick_hi, 0.0163)
    # an obstacle standing at the tool point must be found
    blocked = SCN.Scenario(0, "S2", sc.pick_xy, sc.yaw, sc.place_xy, (tuple(sc.pick_xy), (150.0, 90.0)))
    assert P.CollisionChecker(blocked).collides(pick_hi, 0.0)

def test_carried_cube_is_checked_against_table_and_obstacles(sc, kin):
    """Regression: a geom compiled with contype = conaffinity = 0 is left out of the collision tree and could not be enabled."""
    chk = P.CollisionChecker(sc)
    chk.set_carrying(True)
    x, y = sc.place_xy
    assert not chk.collides(kin.solve(np.array([x, y, 15.0]), sc.yaw).q, 0.005)     # stands on the table
    assert chk.collides(kin.solve(np.array([x, y, 9.0]), sc.yaw).q, 0.005)          # pushed into it
    assert "cube_carried" in contact_geoms(chk)
    ob = SCN.Scenario(0, "S2", sc.pick_xy, sc.yaw, sc.place_xy, ((x + 14.0, y), (x, y + 90.0)))
    c2 = P.CollisionChecker(ob)
    q = kin.solve(np.array([x, y, 60.0]), sc.yaw).q
    c2.set_carrying(True)
    assert c2.collides(q, 0.005) and "cube_carried" in contact_geoms(c2)
    c2.set_carrying(False)
    c2.collides(q, 0.005)
    assert "cube_carried" not in contact_geoms(c2)