import importlib.util
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]

def _load():
    spec = importlib.util.spec_from_file_location("check_design", REPO_ROOT / "scripts" / "check_design.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

ARGS = ["--L1", "140", "--L2", "140", "--L3", "100", "--z0", "60", "--x-centre", "150", "--n", "400"]

def test_dual_shoulder_design_passes(capsys):
    assert _load().main(["--topology", "dual_shoulder", *ARGS]) == 0
    assert "[PASS] F-03" in capsys.readouterr().out

def test_baseline_fails_f03_but_reaches(capsys):
    assert _load().main(["--topology", "baseline", *ARGS]) == 1
    out = capsys.readouterr().out
    assert "[PASS] F-02" in out and "[FAIL] F-03" in out

def test_too_short_arm_fails_f02(capsys):
    assert _load().main(["--topology", "dual_shoulder", "--L1", "80", "--L2", "80", "--L3", "100", "--z0", "60",
                         "--x-centre", "150", "--n", "400"]) == 1
    assert "[FAIL] F-02" in capsys.readouterr().out

def test_same_seed_same_output(capsys):
    m = _load()
    m.main(["--topology", "remote_elbow", *ARGS]); a = capsys.readouterr().out
    m.main(["--topology", "remote_elbow", *ARGS]); b = capsys.readouterr().out
    assert a == b

def test_check_reports_yaw_range_and_fails_when_it_is_too_large(capsys):
    m = _load()
    assert m.main(["--topology", "dual_shoulder", *ARGS]) == 0
    assert "[PASS] base-yaw range 99.5 deg <= 110 deg" in capsys.readouterr().out
    far_in = ["--L1", "140", "--L2", "140", "--L3", "100", "--z0", "60", "--x-centre", "100", "--n", "400"]
    m.main(["--topology", "dual_shoulder", *far_in])
    assert "[FAIL] base-yaw range" in capsys.readouterr().out