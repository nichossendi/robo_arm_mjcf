"""Plane-stress FE, SIMP and print-aware evaluation (src/robo_arm_mjcf/topopt.py, topo_problems.py)."""

import math

import numpy as np
import pytest

pytest.importorskip("scipy")

from robo_arm_mjcf import cad_params as P  # noqa: E402
from robo_arm_mjcf import topo_problems as TP  # noqa: E402
from robo_arm_mjcf import topopt as T  # noqa: E402

def cantilever(L = 100.0, H = 10.0, t = 10.0, h = 1.0, P_tip = 10.0):
    g = T.make_grid(0, L, -H / 2, H / 2, h)
    x, z = g.node_xz
    fixed_nodes = g.node(*np.nonzero(x <= 1e-9))
    fixed = np.concatenate([2 * fixed_nodes, 2 * fixed_nodes + 1])
    f = np.zeros((2 * g.n_nodes, 1))
    tip = g.node(*np.nonzero(np.abs(x - L) < 1e-9))
    f[2 * tip + 1, 0] = -P_tip / len(tip)
    m = np.ones((g.nx, g.nz), bool)
    return T.Problem("cantilever", g, t, m, ~m, ~m, fixed, f, np.zeros_like(m)), tip

def test_cantilever_tip_deflection_matches_timoshenko_beam_theory():
    L, H, t, Pt = 100.0, 10.0, 10.0, 10.0
    p, tip = cantilever(L, H, t, 1.0, Pt)
    U = T.solve(p, T.E_SOLID * np.ones((p.grid.nx, p.grid.nz)))
    E, I, A = T.E_SOLID, t * H ** 3 / 12, t * H
    G = E / (2 * (1 + T.NU))
    expected = Pt * L ** 3 / (3 * E * I) + Pt * L / (5 / 6 * G * A)
    assert -U[2 * tip + 1, 0].mean() == pytest.approx(expected, rel = 0.02)

def test_cantilever_first_frequency_matches_euler_bernoulli():
    L, H, t = 100.0, 10.0, 10.0
    p, _ = cantilever(L, H, t, 1.0)
    f = T.first_frequency(p, np.ones((p.grid.nx, p.grid.nz)))
    EI = T.E_SOLID * 1e6 * (t * H ** 3 / 12) * 1e-12            # N.m2
    rho_a = T.DENSITY * t * H                                   # g/mm = kg/m
    expected = 1.875 ** 2 / (2 * math.pi) * math.sqrt(EI / (rho_a * (L / 1000) ** 4))
    assert f == pytest.approx(expected, rel = 0.02)

def test_printed_fraction_is_solid_at_edges_and_sparse_inside():
    m = np.ones((40, 40), bool)
    frac = T.printed_fraction(m, 0.5, 10.0, 1.2, 0.25)
    assert T.core_fraction(10.0, 1.2, 0.25) == pytest.approx((2.4 + 0.25 * 7.6) / 10)
    assert frac[20, 20] == pytest.approx(T.core_fraction(10.0, 1.2, 0.25))
    assert frac[0, 20] == 1.0
    thin = np.zeros((40, 40), bool)
    thin[:, 18:22] = True                                       # a 2 mm member prints solid
    assert T.printed_fraction(thin, 0.5, 10.0, 1.2, 0.25)[thin].min() == 1.0

def test_simp_meets_the_volume_target_and_beats_a_uniform_plate():
    p, _ = cantilever(60.0, 20.0, 10.0, 1.0)
    p.design = np.ones_like(p.solid)
    p.solid = np.zeros_like(p.solid)
    p.void = np.zeros_like(p.solid)
    x, info = T.simp(p, 0.4, iters = 40)
    assert x.mean() == pytest.approx(0.4, abs = 0.01)
    uniform = 0.4 ** 3 * T.E_SOLID * np.ones_like(x)
    u_uni = T.solve(p, uniform)
    c_uniform = float((p.loads * u_uni).sum())
    assert info["compliance_solid"] < 0.5 * c_uniform

def test_averaged_stress_never_exceeds_the_peak():
    rng = np.random.default_rng(0)
    vm = rng.random((30, 30))
    m = np.ones_like(vm, bool)
    avg = T.averaged_stress(vm, m, 0.25, 0.5)
    assert avg.max() <= vm.max() + 1e-12
    assert avg.mean() == pytest.approx(vm.mean(), rel = 0.05)

def test_elbow_wrench_matches_the_statics_model():
    from robo_arm_mjcf.study import evaluate_design, task_points
    worst = max(abs(TP.joint_wrench(*pose, "upper_arm")[2]) for pose in TP.extreme_poses().values())
    tau_elbow = evaluate_design(P.CHOSEN, task_points(2000, seed = 0)).tau_elbow       # N.m, static
    assert worst / 1000 == pytest.approx(tau_elbow, rel = 0.03)

def test_cheek_carries_half_the_arm_and_one_servo():
    from robo_arm_mjcf.statics import mass_points
    pts = mass_points(P.CHOSEN)
    arm = sum(m.mass_kg for m in pts if m.link >= 1) * 1000
    servo = next(m.mass_kg for m in pts if m.label.startswith("shoulder servo")) * 1000
    _, fz, _, m = TP.joint_wrench(*TP.extreme_poses()["far_low"], "cheek")
    assert m == pytest.approx(arm / 2 + servo)
    assert fz == pytest.approx(-m * TP.G)

def test_junction_fillet_geometry_is_tangent():
    for w in P.junction_webs("upper_arm", 4.0):
        cx, cz = w["centre"]
        for px, pz in (w["tri"][0], w["tri"][2]):
            assert math.hypot(px - cx, pz - cz) == pytest.approx(4.0)
        if w["where"] == "hub":
            assert math.hypot(cx, cz) == pytest.approx(P.HUB_D / 2 + 4.0)

def test_adopted_upper_arm_is_stiffer_and_less_stressed_than_the_day3_design():
    p3, m3 = TP.upper_arm(h = 0.5, **TP.DAY3["upper_arm"])
    pa, ma = TP.upper_arm(h = 0.5)
    e3, ea = T.analyse(p3, m3, "day3", with_frequency = False), T.analyse(pa, ma, "adopted", with_frequency = False)
    assert ea.compliance < 0.75 * e3.compliance
    assert ea.notch_stress_mpa < 0.8 * e3.notch_stress_mpa
    assert ea.printed_mass_g < 1.1 * e3.printed_mass_g
    assert ea.n_holes == e3.n_holes                                  # no new features to print or model

def test_study_script_reports_the_elbow_joint_mode():
    import importlib.util
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location("topology_study", root / "scripts" / "topology_study.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert mod.joint_mode_hz() == pytest.approx(5.7, abs = 0.3)