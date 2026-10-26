import csv
import importlib.util
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]

def _load_runner():
    spec = importlib.util.spec_from_file_location("design_study", REPO_ROOT / "scripts" / "design_study.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

def test_runner_smoke_writes_csv_and_report(tmp_path):
    mod = _load_runner()
    report = tmp_path / "report.md"
    rc = mod.main(["--small", "--n", "40", "--out-dir", str(tmp_path / "out"), "--report", str(report)])
    assert rc == 0
    text = report.read_text()
    assert "Design study (generated)" in text and "Gripper checks" in text
    assert "Robustness of the selected designs" in text and "links up to 170 mm" in text
    assert (tmp_path / "out" / "sweep_x180_long_links.csv").exists()
    for xc in ("180", "165", "150"):
        with open(tmp_path / "out" / f"sweep_x{xc}.csv") as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == 24 and float(rows[0]["x_centre"]) == float(xc)

def test_runner_is_deterministic(tmp_path):
    mod = _load_runner()
    a, b = tmp_path / "a.md", tmp_path / "b.md"
    mod.main(["--small", "--n", "40", "--out-dir", str(tmp_path / "oa"), "--report", str(a)])
    mod.main(["--small", "--n", "40", "--out-dir", str(tmp_path / "ob"), "--report", str(b)])
    strip = lambda s: "\n".join(l for l in s.splitlines() if "Sweep took" not in l)
    assert strip(a.read_text()) == strip(b.read_text())