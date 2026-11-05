"""docs/TOPOLOGY_STUDY.md quotes results/topology/summary.csv: every table row must match the study output."""

import csv
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DOC = (ROOT / "docs" / "TOPOLOGY_STUDY.md").read_text(encoding = "utf-8")
CSV = ROOT / "results" / "topology" / "summary.csv"

def _fmt_pct(v: str) -> str:
    x = float(v)
    return f"{'+' if x > 0 else ''}{x}%" if x != 0 else "0.0%"

def _table_rows():
    rows = []
    for line in DOC.splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) == 10 and cells[0] in ("upper arm", "forearm", "cheek", "finger"):
            rows.append(cells)
    return rows

@pytest.mark.skipif(not CSV.exists(), reason = "run scripts/topology_study.py first")
def test_table_1_matches_the_study_output():
    data = {(r["part"].replace("_", " "), r["design"]): r for r in csv.DictReader(open(CSV, encoding = "utf-8"))}
    rows = _table_rows()
    assert len(rows) >= 14
    for part, design, mass, stiff, margin, freq, edge, holes, member, util in rows:
        key = (part, design.replace(" (adopted)", ""))
        r = data[key]
        assert mass == r["printed_mass_g"], key
        assert stiff == _fmt_pct(r["stiffness_change_pct"]), key
        assert margin == r["fatigue_margin"], key
        assert freq == r["first_freq_hz"], key
        assert edge == _fmt_pct(r["perimeter_change_pct"]), key
        assert holes == r["holes"], key
        assert member == r["min_member_mm"], key
        assert float(util) == pytest.approx(float(r["shoulder_util_change"])), key

@pytest.mark.skipif(not CSV.exists(), reason = "run scripts/topology_study.py first")
def test_adopted_rows_are_the_design_in_cad_params():
    data = {(r["part"], r["design"]): r for r in csv.DictReader(open(CSV, encoding = "utf-8"))}
    assert data[("upper_arm", "adopted (cad_params)")]["notch_stress_mpa"] == data[("upper_arm", "pocket wall 6 + fillets R4")]["notch_stress_mpa"]
    assert float(data[("upper_arm", "adopted (cad_params)")]["fatigue_margin"]) >= 1.5          # P-06
    assert float(data[("forearm", "adopted (cad_params)")]["fatigue_margin"]) >= 1.5
    assert float(data[("cheek", "adopted (cad_params)")]["fatigue_margin"]) >= 1.5
    assert float(data[("finger", "adopted (cad_params)")]["fatigue_margin"]) >= 1.5
    assert float(data[("finger", "blade 6 thick")]["fatigue_margin"]) < 1.5         # why the blade is 8 mm