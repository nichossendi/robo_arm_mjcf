"""The helpers of scripts/run_error_analysis.py. No held-out episode is run."""

import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("run_error_analysis", ROOT / "scripts" / "run_error_analysis.py")
EA = importlib.util.module_from_spec(spec)
sys.modules["run_error_analysis"] = EA
spec.loader.exec_module(EA)

from robo_arm_mjcf import randomisation as RD  # noqa: E402

def test_auc_known_values_and_ties():
    assert EA.auc([1, 2, 3, 4], [False, False, True, True]) == 1.0
    assert EA.auc([4, 3, 2, 1], [False, False, True, True]) == 0.0
    assert EA.auc([1, 1, 1, 1], [False, True, False, True]) == 0.5
    assert EA.auc([1, 2, 3], [True, True, True]) != EA.auc([1, 2, 3], [True, True, True])      # NaN: no negatives
    rng = np.random.default_rng(0)
    x = rng.normal(size = 400)
    assert EA.auc(x, rng.random(400) < 0.5) == pytest.approx(0.5, abs = 0.08)

def test_logistic_fit_recovers_known_coefficients():
    rng = np.random.default_rng(1)
    X = rng.normal(size = (6000, 3)) * [1.0, 2.0, 0.5] + [0.0, 5.0, 1.0]
    true = np.array([1.0, -0.5, 0.0])                      # per standard deviation
    z = (X - X.mean(0)) / X.std(0)
    y = (rng.random(6000) < 1 / (1 + np.exp(-(z @ true - 0.3)))).astype(int)
    coef, se, b0 = EA.logistic_fit(X, y)
    assert coef == pytest.approx(true, abs = 3.5 * se.max()) and b0 == pytest.approx(-0.3, abs = 0.1)
    assert np.all(se > 0)

def test_spearman():
    a = np.arange(50.0)
    assert EA.spearman(a, a ** 3) == pytest.approx(1.0) and EA.spearman(a, -a) == pytest.approx(-1.0)

def test_ofat_draw_keeps_the_full_draws_value_for_the_chosen_assumption_only():
    full = RD.draw(7, 1, 2.0)
    one = EA.ofat_draw(("A-07",), 7, 1, 2.0)
    assert one["A-07"] == full["A-07"]
    for a in RD.ORDER:
        if a != "A-07":
            assert one[a] == RD.RANGES[a][1]
    assert EA.ofat_draw((), 7, 1, 2.0).values == {a: RD.RANGES[a][1] for a in RD.ORDER}
    assert EA.ofat_draw(tuple(RD.ORDER), 7, 1, 2.0).values == full.values

def test_group_settings():
    assert EA.group_settings("none") == (0.0, (), False, False)
    assert EA.group_settings("A-15") == (2.0, ("A-15",), False, False)
    assert EA.group_settings("camera") == (2.0, (), True, False)
    k, only, cam, ff = EA.group_settings("plant_ff_true")
    assert len(only) == 13 and not cam and ff
    assert EA.group_settings("all")[2] is True
    assert len(EA.OFAT_GROUPS) == 18 and len(set(EA.OFAT_GROUPS)) == 18

def test_recomputed_predictors_equal_those_the_episode_used():
    pytest.importorskip("mujoco")
    from robo_arm_mjcf import arm_parameters as AP, ik as IK, scene as SC, system as SY, trajectory as T
    import mujoco
    par = AP.read(ROOT / "cad" / "arm_parameters.csv")
    model = mujoco.MjModel.from_xml_path(str(SC.XML))
    kin, lim = IK.ArmKinematics(par), T.limits_from_model(model, par)
    q0 = np.append(model.key_qpos[2][:5], 0.0)
    for cfg, fam, seed in (("R3", "S1", 10007), ("R4", "S2", 10250)):
        res = SY.run_system_episode(seed, fam, par, kin, lim, q0, par["finger_travel"] * 1e-3, perception = "truth", k = EA.K_OF[cfg],
                                    execute = False)
        p = EA.recompute_predictors(cfg, fam, seed)
        assert res.randomisation.values == {a: p[a] for a in RD.ORDER}
        assert p["noise_sigma"] == res.noise_sigma
        assert p["cam_translation_mm"] == pytest.approx(float(np.linalg.norm(res.camera_error.translation_mm)))

def test_protocol_register_has_all_fifteen_assumptions():
    reg = EA.protocol_register()
    assert sorted(reg) == [f"A-{i:02d}" for i in range(1, 16)]
    assert reg["A-07"][1] == "0.6" and reg["A-07"][3]

def test_first_sentence_and_wilson_text():
    assert EA.first_sentence("Lever arm and kitchen scale at the servo horn. More text.") == "Lever arm and kitchen scale at the servo horn."
    assert EA.wilson_text(50, 100).startswith("50 %")

def test_ofat_runner_resumes_and_refuses_held_out_seeds(tmp_path):
    calls = []

    def worker(job):
        calls.append(job)
        return dict(group = job[0], family = job[1], seed = job[2], success = 1, category = "", failed_criteria = "", episode_wall_s = 1.0)

    out = tmp_path / "o.csv"
    assert EA.run_ofat(2, 1, out = out, worker = worker, log = lambda *a, **k: None) == 2 * 2 * 18
    calls.clear()
    assert EA.run_ofat(3, 1, out = out, worker = worker, log = lambda *a, **k: None) == 1 * 2 * 18 and {c[2] for c in calls} == {2}
    with pytest.raises(SystemExit):
        EA.run_ofat(10000, 1, out = tmp_path / "x.csv", worker = worker)
    rows = EA.load_ofat(out)
    table, disc = EA.ofat_summary(rows)
    assert table["A-07"]["S1"] == (3, 3) and disc["A-07"]["S2"] == (0, 0)

def test_curve_data_counts():
    rows = [dict(config = c, family = "S1", success = 1) for c in ("C0", "R1", "R2", "R3", "R4") for _ in range(4)]
    rows += [dict(config = "R4", family = "S1", success = 0)]
    assert EA.curve_data(rows)["S1"][-1] == (2.0, 4, 5)