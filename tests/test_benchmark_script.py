"""The guards, the resumption and the report of scripts/run_benchmark.py. No held-out episode is ever run here."""

import importlib.util
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("run_benchmark", ROOT / "scripts" / "run_benchmark.py")
RB = importlib.util.module_from_spec(spec)
sys.modules["run_benchmark"] = RB
spec.loader.exec_module(RB)

from robo_arm_mjcf import results as RS  # noqa: E402

def fake_row(job, fail = lambda j: False):
    name, family, seed = job
    ok = not fail(job)
    r = dict.fromkeys(RS.FIELDS, 0)
    r.update(seed = seed, family = family, config = name, config_hash = "x" * 16, success = int(ok), category = "" if ok else "collision",
             failed_criteria = "" if ok else "5", stage = "executed", cycle_s = 7.5, place_err_mm = 2.0, tilt_deg = 0.0, saturation = 0.0,
             carry_mm = 5.0, pad_table_mm = 3.5, grasped = 1, detected = 1, perception_err_mm = 0.1, yaw_err_deg = 0.1, max_lag_mm = 10.0,
             state_hash = "ab", perception_s = 0.3, planning_s = 0.1, episode_wall_s = 1.5)
    return r

def test_fifteen_cells_and_7500_heldout_episodes_as_in_the_protocol():
    assert len(RB.CELLS) == 15 and len(set(RB.CELLS)) == 15
    assert len(RB.cell_jobs(RB.HELDOUT_SEEDS)) == 7500
    assert (RB.HELDOUT_SEEDS.start, RB.HELDOUT_SEEDS.stop - 1) == (10000, 10499)
    assert ("A3", "S1") not in RB.CELLS and sum(1 for n, _ in RB.CELLS if n == "A3") == 1
    assert {n for n, _ in RB.CELLS} == {"C0", "A1", "A2", "A3", "R1", "R2", "R3", "R4"}

def test_seed_sets_never_mix():
    assert list(RB.seeds_for("dev", 7)) == list(range(7))
    for bad in (0, 1001, 10000):
        with pytest.raises(SystemExit):
            RB.seeds_for("dev", bad)
    with pytest.raises(SystemExit):
        RB.seeds_for("heldout", 20)
    assert RB.seeds_for("heldout", None) == RB.HELDOUT_SEEDS
    with pytest.raises(SystemExit):
        RB.main(["--set", "dev", "--seeds", "5000"])

def test_heldout_needs_confirm_freeze_and_matching_code(tmp_path):
    with pytest.raises(SystemExit, match = "--confirm"):
        RB.check_heldout(tmp_path, False)
    with pytest.raises(SystemExit, match = "FREEZE"):
        RB.check_heldout(tmp_path, True)
    rec = RB.write_freeze(tmp_path)
    assert rec["protocol_tag"] == "protocol-v1" and len(rec["cells"]) == 15 and len(rec["code_sha256"]) == 64
    assert RB.check_heldout(tmp_path, True)["code_sha256"] == rec["code_sha256"]
    with pytest.raises(SystemExit, match = "written once"):
        RB.write_freeze(tmp_path)

def test_a_change_after_the_freeze_is_refused(tmp_path, monkeypatch):
    RB.write_freeze(tmp_path)
    monkeypatch.setattr(RB, "code_hash", lambda root = RB.REPO_ROOT: "0" * 64)
    with pytest.raises(SystemExit, match = "differ from the frozen record"):
        RB.check_heldout(tmp_path, True)

def test_changed_cell_definition_is_refused(tmp_path, monkeypatch):
    RB.write_freeze(tmp_path)
    monkeypatch.setattr(RB, "cell_hashes", lambda: {"C0 S1": "0" * 16})
    with pytest.raises(SystemExit, match = "cell definitions"):
        RB.check_heldout(tmp_path, True)

def test_a_finished_run_cannot_be_run_again(tmp_path):
    RB.write_freeze(tmp_path)
    (tmp_path / "DONE.json").write_text("{}")
    with pytest.raises(SystemExit, match = "each cell runs once"):
        RB.check_heldout(tmp_path, True)

def test_code_hash_covers_the_library_parameters_and_protocol():
    names = {p.name for p in RB.code_files()}
    assert {"episode.py", "randomisation.py", "failure.py", "arm_parameters.csv", "robo_arm.xml", "PROTOCOL.md", "run_benchmark.py"} <= names
    assert RB.code_hash() == RB.code_hash()

def test_run_writes_validated_rows_and_resumes_without_rerunning(tmp_path):
    jobs = RB.cell_jobs(range(3))
    calls = []

    def worker(job):
        calls.append(job)
        return fake_row(job)

    done = RB.run(jobs[:20], tmp_path, worker = worker, n_jobs = 1, log = lambda *a, **k: None)
    assert done == 20 and len(RS.read_rows(tmp_path / "episodes.csv")) == 20
    calls.clear()
    done = RB.run(jobs, tmp_path, worker = worker, n_jobs = 1, log = lambda *a, **k: None)
    assert done == len(jobs) - 20 and not set(calls) & set(jobs[:20])
    assert len(RS.read_rows(tmp_path / "episodes.csv")) == len(jobs) == 45
    assert RB.run(jobs, tmp_path, worker = worker, n_jobs = 1, log = lambda *a, **k: None) == 0

def test_run_rejects_a_row_that_breaks_the_schema(tmp_path):
    def worker(job):
        r = fake_row(job)
        r["category"] = "nonsense"
        r["success"] = 0
        return r
    with pytest.raises(ValueError):
        RB.run(RB.cell_jobs(range(1)), tmp_path, worker = worker, n_jobs = 1, log = lambda *a, **k: None)

def test_report_covers_every_cell_and_the_prespecified_comparisons(tmp_path):
    jobs = RB.cell_jobs(range(10))
    RB.run(jobs, tmp_path, worker = lambda j: fake_row(j, fail = lambda x: x[0] == "A3" and x[2] % 2 == 0), n_jobs = 1,
           log = lambda *a, **k: None)
    rows = RB.load_rows(tmp_path / "episodes.csv")
    out = tmp_path / "B.md"
    RB.report(out, rows, "dev", None, 0.1)
    text = out.read_text()
    for name, family in RB.CELLS:
        assert f"| {name} {family} |" in text
    assert text.count(" vs C0, S") == 5 and "-50.0 points" in text
    assert "Unclassified failures: 0 of 5" in text and "none" in text
    assert "a dry run, not a result" in text

def test_report_flags_instability_above_one_percent(tmp_path):
    jobs = RB.cell_jobs(range(10))

    def worker(j):
        r = fake_row(j, fail = lambda x: x[0] == "R4" and x[1] == "S1" and x[2] == 0)
        if r["success"] == 0:
            r["category"] = "sim_instability"
        return r

    RB.run(jobs, tmp_path, worker = worker, n_jobs = 1, log = lambda *a, **k: None)
    rows = RB.load_rows(tmp_path / "episodes.csv")
    RB.report(tmp_path / "B.md", rows, "dev", None, 0.1)
    text = (tmp_path / "B.md").read_text()
    assert "above 1 %" in text and "R4 S1" in text