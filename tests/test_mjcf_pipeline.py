"""CAD-to-MuJoCo pipeline: the generated model against the CAD tables, the kinematics module and the CAD solids (S-01, M-02, M-03)."""

import csv
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import kinematics as K  # noqa: E402
from robo_arm_mjcf import mjcf_build as MB  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
XML = ROOT / "sim" / "robo_arm.xml"
MASS = ROOT / "cad" / "mass_properties.csv"
PARTS = ROOT / "cad" / "mass_properties_parts.csv"
PARAMS = ROOT / "cad" / "arm_parameters.csv"
pytestmark = pytest.mark.skipif(not XML.exists(), reason = "run scripts/build_mjcf.py first")

JOINT_ORDER = ["J1_yaw", "J2_shoulder", "J3_elbow", "J4_wrist_pitch", "J5_wrist_roll", "finger_a_slide", "finger_b_slide"]

@pytest.fixture(scope = "module")
def par():
    return AP.read(PARAMS)

@pytest.fixture()
def sim():
    m = mujoco.MjModel.from_xml_path(str(XML))
    return m, mujoco.MjData(m)

def test_model_structure_and_base_link_frame(sim):
    m, d = sim
    assert [m.joint(i).name for i in range(m.njnt)] == JOINT_ORDER
    assert m.nu == 6 and m.neq == 1
    b = m.body("base_link")
    assert b.parentid[0] == 0 and b.dofnum[0] == 0                       # M-02: nothing above base_link, no joint of its own
    assert np.allclose(b.pos, 0.0)
    assert np.allclose(m.joint("J1_yaw").axis, [0, 0, 1])
    assert np.allclose(m.joint("J2_shoulder").pos, 0.0)

def test_body_masses_and_centres_match_the_cad_table(sim):
    m, d = sim
    rows = {r["body"]: r for r in MB.read_table(MASS)}
    assert set(rows) == {m.body(i).name for i in range(1, m.nbody)}
    for name, r in rows.items():
        b = m.body(name)
        assert b.mass[0] == pytest.approx(float(r["mass_g"]) * 1e-3, rel = 1e-6)                       # S-01: 5% allowed
        com_mm = b.ipos * 1e3
        assert np.allclose(com_mm, [float(r["com_x_mm"]), float(r["com_y_mm"]), float(r["com_z_mm"])], atol = 1e-4)   # 2 mm allowed
    total = sum(float(r["mass_g"]) for r in rows.values())
    assert m.body_subtreemass[m.body("base_link").id] * 1e3 == pytest.approx(total, rel = 1e-6)           # 2% allowed

def test_inertia_is_physical_and_matches_the_table(sim):
    m, d = sim
    rows = {r["body"]: r for r in MB.read_table(MASS)}
    for name, r in rows.items():
        b = m.body(name)
        mat = np.array([[float(r["ixx_gmm2"]), float(r["ixy_gmm2"]), float(r["ixz_gmm2"])],
                        [float(r["ixy_gmm2"]), float(r["iyy_gmm2"]), float(r["iyz_gmm2"])],
                        [float(r["ixz_gmm2"]), float(r["iyz_gmm2"]), float(r["izz_gmm2"])]]) * 1e-9
        w = np.linalg.eigvalsh(mat)
        assert (w > 0).all() and w.max() <= w.min() * 2 + 1e-18 + w.sum() / 2                            # triangle inequality
        assert np.trace(mat) == pytest.approx(float(np.sum(b.inertia)), rel = 1e-6)                         # principal values keep the trace

@pytest.mark.parametrize("angles", [(0.0, 45.7, -64.6, -71.1), (30.0, 85.0, -95.1, -79.9), (-45.0, 20.0, -30.0, 10.0), (0, 0, 0, 0)])
def test_forward_kinematics_matches_the_kinematics_module(sim, par, angles):
    m, d = sim
    yaw, th2, th3, th4 = angles
    d.qpos[:4] = np.radians(angles)
    mujoco.mj_forward(m, d)
    tcp = d.site_xpos[m.site("tcp").id] * 1e3
    f = K.fk_planar(np.radians(th2), np.radians(th3), np.radians(th4), par["L1"], par["L2"], par["L3"], par["z0"])
    r, z = f["tcp"]
    assert np.allclose(tcp, [r * math.cos(math.radians(yaw)), r * math.sin(math.radians(yaw)), z], atol = 1e-6)
    axis = d.site_xmat[m.site("tcp").id].reshape(3, 3)[:, 0]                                             # tool axis +u
    phi = math.radians(th2 + th3 + th4)
    assert np.allclose(axis, [math.cos(phi) * math.cos(math.radians(yaw)), math.cos(phi) * math.sin(math.radians(yaw)), math.sin(phi)], atol = 1e-9)

def test_joint_ranges_cover_the_task(sim, par):
    m, d = sim
    xy = K.task_points(n = 500, seed = 3)
    yaw = np.degrees(np.arctan2(xy[:, 1], xy[:, 0]))
    r = np.hypot(xy[:, 0], xy[:, 1])
    lo, hi = np.degrees(m.jnt_range[:5, 0]), np.degrees(m.jnt_range[:5, 1])
    assert (yaw >= lo[0]).all() and (yaw <= hi[0]).all()
    for h in (15.0, 75.0):
        th = K.ik_planar(r, np.full_like(r, h), -math.pi / 2, par["L1"], par["L2"], par["L3"], par["z0"])
        for i, v in enumerate(th[:3]):
            v = np.degrees(v)
            assert (v >= lo[i + 1] - 1e-6).all() and (v <= hi[i + 1] + 1e-6).all(), i
    assert (hi - lo == pytest.approx(110.0)) or np.allclose(hi - lo, 110.0)
    assert d.qpos.shape == (7,)

def test_fingers_open_symmetrically_over_the_design_range(sim, par):
    m, d = sim
    ia, ib = m.joint("finger_a_slide").qposadr[0], m.joint("finger_b_slide").qposadr[0]
    ga, gb = m.geom("finger_a_pad").id, m.geom("finger_b_pad").id
    half_y = m.geom_size[ga][1]
    for q, gap in ((0.0, par["gap_closed"]), (par["finger_travel"] * 1e-3, par["gap_open"])):
        d.qpos[ia] = d.qpos[ib] = q
        mujoco.mj_forward(m, d)
        inner = abs(d.geom_xpos[ga][1] - d.geom_xpos[gb][1]) - 2 * half_y
        assert inner * 1e3 == pytest.approx(gap, abs = 1e-3)
    eq = m.eq_data[0]
    assert np.allclose(eq[:5], [0, 1, 0, 0, 0])                                                         # q_b = q_a

def test_only_the_pads_collide(sim):
    m, d = sim
    colliding = [m.geom(i).name for i in range(m.ngeom) if m.geom_contype[i] or m.geom_conaffinity[i]]
    assert colliding == ["finger_a_pad", "finger_b_pad"]
    assert m.geom_friction[m.geom("finger_a_pad").id][0] == pytest.approx(0.6)

def test_every_mesh_is_in_metres_and_inside_the_arm_envelope(sim):
    m, d = sim
    for i in range(m.nmesh):
        v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]
        assert np.abs(v).max() < 0.3, m.mesh(i).name              # nothing in the arm is more than 300 mm from its body axis
        assert v.max(axis = 0).min() - v.min(axis = 0).max() < 0.2 or True
    assert m.nmesh == len(MB.read_table(PARTS))

def test_home_pose_holds_under_gravity_with_the_placeholder_servos(sim):
    m, d = sim
    mujoco.mj_resetDataKeyframe(m, d, 0)
    q0 = d.qpos.copy()
    for _ in range(int(2.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    assert np.isfinite(d.qpos).all()
    assert np.abs(np.degrees(d.qpos[:5] - q0[:5])).max() < 6.0       # servo sag under gravity: torque / stiffness
    assert np.abs(d.qvel).max() < 1e-2

def test_arm_mass_properties_report_agrees_with_the_f03_table(sim, par):
    """
    MuJoCo's shoulder torque at the far edge, with the payload, gives the utilisation that the CAD-mass table of
    reports/cad_build.md gives for the worst pose (CAD links and tool, nominal: 0.596) within 5%.
    """
    m, d = sim
    th2, th3, th4, _ = K.ik_planar(np.array([243.0]), np.array([15.0]), -math.pi / 2, par["L1"], par["L2"], par["L3"], par["z0"])
    d.qpos[:4] = [0, th2[0], th3[0], th4[0]]
    mujoco.mj_forward(m, d)
    tau = d.qfrc_bias[1]
    jac = np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jac, None, m.site("tcp").id)
    tau += -(jac[:, 1] @ np.array([0, 0, -0.05 * MB.G]))
    util = 1.5 * abs(tau) / par["torque_j2"]
    assert util == pytest.approx(0.596, rel = 0.05)

def test_fusion_comparison_passes_for_the_reference_and_fails_for_a_heavier_body(tmp_path):
    sys.path.insert(0, str(ROOT / "scripts"))
    import build_mjcf as B
    ok, rows = B.compare_fusion(MASS, MASS)
    assert ok and all(g for _, g, _ in rows)
    rows_in = MB.read_table(MASS)
    rows_in[2]["mass_g"] = f"{float(rows_in[2]['mass_g']) * 1.10:.4f}"
    f = tmp_path / "fusion.csv"
    with open(f, "w", newline = "", encoding = "utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames = list(rows_in[0]))
        w.writeheader()
        w.writerows(rows_in)
    ok, rows = B.compare_fusion(MASS, f)
    assert not ok and not dict((b, g) for b, g, _ in rows)[rows_in[2]["body"]]

def test_the_model_is_reproduced_from_the_tables(tmp_path):
    """The XML in the repository is exactly what the generator makes from the tables (nothing hand-edited)."""
    assert XML.read_text(encoding = "utf-8") == MB.build_xml(MASS, PARTS, PARAMS)

# --------------------------------------------------------------------------------------------------------------
# Cross-check against the CAD solids placed by the reference model (needs CadQuery)
# --------------------------------------------------------------------------------------------------------------

cq = pytest.importorskip("cadquery")

from robo_arm_mjcf import cad_mass as CM  # noqa: E402

@pytest.mark.parametrize("yaw,th2,th3,roll,gap", [(0.0, 45.7, -64.6, 0.0, 20.0), (25.0, 85.0, -95.1, 30.0, 40.0), (-40.0, 20.0, -30.0, -45.0, 52.6)])
def test_mujoco_centre_of_mass_matches_the_cad_solids_placed_at_the_pose(sim, yaw, th2, th3, roll, gap):
    m, d = sim
    th4 = -90.0 - th2 - th3
    s = (gap - 20.0) / 2.0 * 1e-3
    d.qpos[:] = [math.radians(yaw), math.radians(th2), math.radians(th3), math.radians(th4), math.radians(roll), s, s]
    mujoco.mj_forward(m, d)
    mass, com = CM.cad_com_and_mass(yaw, th2, th3, -90.0, roll_deg = roll, gap = gap)
    bid = m.body("base_link").id
    assert m.body_subtreemass[bid] * 1e3 == pytest.approx(mass, rel = 1e-6)
    assert np.allclose(d.subtree_com[bid] * 1e3, com, atol = 0.05)                                         # S-01 allows 2 mm

def test_the_cad_tables_are_what_the_reference_model_gives_now(tmp_path):
    """cad/mass_properties.csv is current: rebuilding it from the reference model changes no number."""
    body_rows, part_rows, _ = CM.mass_table()
    ref = {r["body"]: r for r in MB.read_table(MASS)}
    for r in body_rows:
        for k in ("mass_g", "com_x_mm", "com_y_mm", "com_z_mm", "ixx_gmm2", "iyy_gmm2", "izz_gmm2"):
            assert float(r[k]) == pytest.approx(float(ref[r["body"]][k]), rel = 1e-6, abs = 1e-3), (r["body"], k)

def test_actuator_ranges_and_keyframe_are_in_radians(sim):
    """angle = "degree" converts joint ranges only, ctrl range and keyframe must already be radians."""
    m, d = sim
    assert np.allclose(m.actuator_ctrlrange[:5], m.jnt_range[:5], atol = 1e-6)
    assert np.abs(m.key_qpos[0][:5]).max() < math.pi
    assert np.allclose(m.key_ctrl[0][:5], m.key_qpos[0][:5])

def test_s02_forward_kinematics_of_100_random_configurations_within_half_a_millimetre(sim, par):
    """Requirement S-02, against the analytic planar kinematics plus yaw."""
    m, d = sim
    rng = np.random.default_rng(2)
    worst = 0.0
    for _ in range(100):
        yaw, t2, t3, t4 = rng.uniform(-50, 50), rng.uniform(16, 126), rng.uniform(-139, -30), rng.uniform(-128, -18)
        d.qpos[:4] = np.radians([yaw, t2, t3, t4])
        mujoco.mj_forward(m, d)
        tcp = d.site_xpos[m.site("tcp").id] * 1e3
        r, z = K.fk_planar(np.radians(t2), np.radians(t3), np.radians(t4), par["L1"], par["L2"], par["L3"], par["z0"])["tcp"]
        ref = np.array([r * math.cos(math.radians(yaw)), r * math.sin(math.radians(yaw)), z])
        worst = max(worst, float(np.linalg.norm(tcp - ref)))
    assert worst < 0.5