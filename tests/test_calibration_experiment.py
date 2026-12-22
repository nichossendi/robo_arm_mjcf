"""The helpers of scripts/run_calibration_experiment.py. No held-out episode is run."""

import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("run_calibration_experiment", ROOT / "scripts" / "run_calibration_experiment.py")
CE = importlib.util.module_from_spec(spec)
sys.modules["run_calibration_experiment"] = CE
spec.loader.exec_module(CE)

from robo_arm_mjcf import randomisation as RD  # noqa: E402

def test_measured_stiffness_is_reproducible_and_exact_at_zero_error():
    kp = np.array([4.9, 7.9, 4.9, 2.0, 1.0, 3.0])
    assert np.array_equal(CE.measured_stiffness(kp, 0.25, 3, 1), CE.measured_stiffness(kp, 0.25, 3, 1))
    assert np.array_equal(CE.measured_stiffness(kp, 0.0, 3, 1), kp)
    assert not np.array_equal(CE.measured_stiffness(kp, 0.25, 3, 1), CE.measured_stiffness(kp, 0.25, 4, 1))
    assert not np.array_equal(CE.measured_stiffness(kp, 0.25, 3, 1), CE.measured_stiffness(kp, 0.25, 3, 2))

def test_measurement_error_scales_with_sigma_and_has_unit_median_ratio():
    kp = np.ones(6)
    r = np.array([CE.measured_stiffness(kp, 0.25, s, 1) for s in range(2000)])
    assert np.median(r) == pytest.approx(1.0, abs = 0.02)
    assert np.log(r).std() == pytest.approx(0.25, abs = 0.02)
    r2 = np.array([CE.measured_stiffness(kp, 0.5, s, 1) for s in range(2000)])
    assert np.log(r2).std() == pytest.approx(2 * np.log(r).std(), rel = 1e-6)          # the same z, scaled

def test_variants_and_cells_follow_the_protocol():
    assert list(CE.VARIANTS) == ["nominal", "bench_50", "bench_25", "bench_10", "exact"]
    assert CE.VARIANTS["nominal"] is None and CE.VARIANTS["exact"] == 0.0
    assert dict(CE.CELLS) == {"R2": 1.0, "R4": 2.0}
    assert set(CE.VARIANT_TEXT) == set(CE.VARIANTS)

def test_runner_resumes_and_refuses_held_out_seeds(tmp_path):
    calls = []

    def work(job):
        calls.append(job)
        return dict(variant = job[0], cell = job[1], family = job[2], seed = job[3], success = int(job[3] % 2 == 0 or job[0] != "nominal"),
                    category = "" if job[3] % 2 == 0 or job[0] != "nominal" else "grasp_failure", failed_criteria = "", episode_wall_s = 1.0)

    out = tmp_path / "c.csv"
    quiet = dict(log = lambda *a, **k: None)
    per_seed = len(CE.VARIANTS) * len(CE.CELLS) * 2
    assert CE.run(2, 1, out = out, work = work, **quiet) == 2 * per_seed
    calls.clear()
    assert CE.run(3, 1, out = out, work = work, **quiet) == per_seed and {c[3] for c in calls} == {2}
    assert CE.run(3, 1, out = out, work = work, **quiet) == 0
    with pytest.raises(SystemExit):
        CE.run(10000, 1, out = tmp_path / "x.csv", work = work)
    with pytest.raises(SystemExit):
        CE.run(0, 1, out = tmp_path / "y.csv", work = work)
    rows = CE.load(out)
    summ = CE.summarise(rows)
    assert set(summ) == {(c, f) for c in ("R2", "R4") for f in ("S1", "S2")}
    k, n, lost, gained = summ[("R2", "S1")]["nominal"]
    assert (k, n, lost, gained) == (2, 3, 0, 0)                          # seeds 0 and 2 succeed, seed 1 fails
    k, n, lost, gained = summ[("R2", "S1")]["exact"]
    assert (k, n, lost, gained) == (3, 3, 0, 1)                          # the failed seed is gained, none lost
    assert CE.category_counts(rows, "R4", "S2", "nominal") == {"grasp_failure": 1}

def test_worker_restores_the_library_stiffness_and_uses_the_plants_value(monkeypatch):
    """One real episode (development seed 0): the patch is undone afterwards and the feed-forward sees the plant's stiffness."""
    seen = {}
    real = CE.SY.run_system_episode

    def spy(*a, **kw):
        seen["kp"] = RD.nominal_stiffness(CE.SY.SC.build_scene(CE.SY.make_scenario(a[0], a[1]), True))
        return real(*a, **kw)

    orig = RD.nominal_stiffness
    monkeypatch.setattr(CE.SY, "run_system_episode", spy)
    row = CE.worker(("exact", "R4", "S1", 0))
    assert RD.nominal_stiffness is orig
    nominal = orig(CE.SY.SC.build_scene(CE.SY.make_scenario(0, "S1"), True))
    assert not np.allclose(seen["kp"], nominal)                           # randomised at k = 2: the plant's value, not the table's
    assert row["variant"] == "exact" and row["success"] in (0, 1) and row["seed"] == 0
    row_n = CE.worker(("nominal", "R4", "S1", 0))
    assert RD.nominal_stiffness is orig and row_n["cell"] == "R4"

def test_sign_test_and_p_text():
    assert CE.sign_test_p(0, 0) == 1.0 and CE.sign_test_p(5, 5) == pytest.approx(1.0)
    assert CE.sign_test_p(8, 1) == pytest.approx(0.0391, abs = 1e-4)          # 2 * (1 + 9) / 512
    assert CE.p_text(CE.sign_test_p(25, 5)) == "< 0.001" and CE.p_text(0.0391) == "0.039"