"""The tables of scripts/run_integration.py, on synthetic episode records (no simulation)."""

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("run_integration", ROOT / "scripts" / "run_integration.py")
RI = importlib.util.module_from_spec(spec)
sys.modules["run_integration"] = RI
spec.loader.exec_module(RI)

def row(config, family, seed, success, category = "", **kw):
    r = dict(config = config, family = family, seed = seed, success = int(success), category = category, stage = "executed", cycle_s = 7.5,
             place_err_mm = 2.0, planning_s = 0.1, saturation = 0.0, detected = 1, perception_err_mm = 0.1, yaw_err_deg = 0.2, carry_mm = 5.0,
             pad_table_mm = 3.5, grasped = 1, episode_wall_s = 1.5)
    r.update(kw)
    return r

def synthetic(n = 10):
    rows = []
    for name, family in RI.CELLS:
        for s in range(n):
            ok = not (name == "A3" and s % 2 == 0)
            rows.append(row(name, family, s, ok, "" if ok else "collision"))
    return rows

def test_every_protocol_cell_is_in_the_table_and_the_counts_add_up():
    rows = synthetic()
    t = RI.success_table(rows)
    for name, family in RI.CELLS:
        assert f"| {name} {family} | 10 |" in t
    assert "| A3 S2 | 10 | 5 | 50.0 %" in t
    cats = RI.category_table(rows).splitlines()
    a3 = [l for l in cats if l.startswith("| A3 S2")][0].split("|")
    assert a3[3 + 3].strip() == "5" and a3[-2].strip() == "0"         # collision count 5, unclassified 0

def test_paired_table_uses_the_five_prespecified_comparisons():
    t = RI.paired_table(synthetic())
    assert t.count("vs C0") == 5 and "A3 vs C0, S2" in t and "-50.0 points" in t

def test_paired_table_rejects_mismatched_seeds():
    rows = [r for r in synthetic() if not (r["config"] == "A1" and r["family"] == "S1" and r["seed"] == 3)]
    with pytest.raises(AssertionError):
        RI.paired_table(rows)

def test_secondary_table_has_a_value_for_each_metric_and_marks_a2():
    t = RI.secondary_table(synthetic())
    assert "n/a (true poses)" in t and t.count("\n") == len(RI.CELLS) + 1
    assert "7.5 (7.5 to 7.5) / 7.5" in t

def test_nan_handling_in_summaries():
    assert RI.med_iqr_p95([float("nan")]) == "n/a"
    assert RI.fmt(float("nan")) == "n/a"