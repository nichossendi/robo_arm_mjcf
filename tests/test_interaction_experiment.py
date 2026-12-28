"""The helpers of scripts/run_interaction_experiment.py. No held-out episode is run."""

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("run_interaction_experiment", ROOT / "scripts" / "run_interaction_experiment.py")
IE = importlib.util.module_from_spec(spec)
sys.modules["run_interaction_experiment"] = IE
spec.loader.exec_module(IE)

from robo_arm_mjcf import randomisation as RD  # noqa: E402

def test_design_has_15_pairs_3_controls_and_6_key_pairs():
    assert len(IE.PAIRS) == 15 and len(set(IE.ALL_PAIRS)) == 18 and len(IE.KEY_PAIRS) == 6
    assert set(IE.KEY) <= set(IE.PLAYERS) and set(IE.KEY_PAIRS) <= set(IE.PAIRS)
    for c in IE.CONTROL_PAIRS:                                  # the controls are assumptions that lost nothing alone
        assert not set(c.split("+")) & set(IE.PLAYERS)
    assert IE.parts("A-04+camera") == (("A-04",), True) and IE.parts("A-01+A-15") == (("A-01", "A-15"), False)
    assert len(IE.PREDICTION_HASH) == 16 and [p for p, _ in IE.PREDICTIONS] == ["P1", "P2", "P3", "P4"]

def _rows(single, pair):
    s = [dict(group = "none", family = "S1", seed = i, success = 1) for i in range(10)]
    for g, lost in single.items():
        s += [dict(group = g, family = "S1", seed = i, success = 0 if i in lost else 1) for i in range(10)]
    p = []
    for g, lost in pair.items():
        p += [dict(pair = g, family = "S1", seed = i, success = 0 if i in lost else 1) for i in range(10)]
    return s, p

def test_new_and_rescued_are_counted_against_the_union_of_the_singles():
    s, p = _rows({"A-01": {1, 2}, "A-04": {2, 3}}, {"A-01+A-04": {2, 3, 4, 5}})
    lost = IE.lost_sets(s, p)
    c = IE.compare(lost, "A-01+A-04", ("S1",))
    assert c == dict(a = 2, b = 2, union = 3, pair = 4, new = 2, rescued = 1)           # U = {1,2,3}. The pair loses {2,3,4,5}: new {4,5}, rescued {1}
    assert IE.sign_p(2, 1) == pytest.approx(1.0) and IE.sign_p(8, 0) == pytest.approx(0.0078, abs = 1e-4) and IE.sign_p(0, 0) == 1.0
    assert IE.p_text(IE.sign_p(30, 0)) == "< 0.001"

def test_episodes_that_fail_with_nothing_randomised_are_not_counted_as_lost():
    s, p = _rows({"A-01": {1}, "A-04": set()}, {"A-01+A-04": {1, 7}})
    s[7]["success"] = 0                                                      # seed 7 fails at baseline too
    lost = IE.lost_sets(s, p)
    assert lost[("A-01+A-04", "S1")] == {1}

def test_verdicts_follow_the_stated_rules():
    sets = {}
    for fam in ("S1", "S2"):
        for p in IE.ALL_PAIRS:
            a, b = p.split("+")
            sets[(a, fam)], sets[(b, fam)], sets[(p, fam)] = set(), set(), set()
    for p in IE.KEY_PAIRS[:3]:
        sets[(p, "S1")] = {1, 2}                                           # three key pairs lose episodes nobody lost alone
    sets[("A-04+A-15", "S2")] = set(range(30))                                # the largest excess, contains A-15, below the 37 of the thirteen
    v = {pid: (ok, ev) for pid, ok, ev in IE.evaluate(sets)}
    assert v["P1"][0] and v["P2"][0] and v["P3"][0] and v["P4"][0]
    sets[("A-07+A-08", "S1")] = {1, 2}
    assert not {pid: ok for pid, ok, _ in IE.evaluate(sets)}["P2"]
    sets[("A-01+A-13", "S1")] = set(range(40))
    sets[("A-01+A-13", "S2")] = set()
    v = {pid: ok for pid, ok, _ in IE.evaluate(sets)}
    assert not v["P3"] and not v["P4"]                                       # 40 >= 20 in S1 and the largest excess (40) is a pair without A-15

def test_the_thirteen_together_loss_matches_the_stored_single_runs():
    rows = IE.load(IE.OFAT)
    lost = IE.lost_sets(rows, [])
    assert len(lost[("plant", "S1")]) == IE.ALL13["S1"] and len(lost[("plant", "S2")]) == IE.ALL13["S2"]

def test_runner_resumes_and_refuses_held_out_seeds(tmp_path):
    calls = []

    def work(job):
        calls.append(job)
        return dict(pair = job[0], family = job[1], seed = job[2], success = 1, category = "", failed_criteria = "", episode_wall_s = 1.0)

    out = tmp_path / "i.csv"
    quiet = dict(log = lambda *a, **k: None)
    assert IE.run(2, 1, out = out, work = work, **quiet) == 2 * 2 * 18
    calls.clear()
    assert IE.run(3, 1, out = out, work = work, **quiet) == 2 * 18 and {c[2] for c in calls} == {2}
    with pytest.raises(SystemExit):
        IE.run(10000, 1, out = tmp_path / "x.csv", work = work)

def test_worker_restores_the_draw_and_randomises_only_the_pair():
    orig = RD.draw
    seen = {}
    real = IE.SY.run_system_episode

    def spy(seed, family, *a, **kw):
        seen["draw"] = RD.draw(seed, 1, 2.0)
        seen["kw"] = kw
        return real(seed, family, *a, **kw)

    IE.SY.run_system_episode = spy
    try:
        row = IE.worker(("A-04+A-15", "S1", 0))
    finally:
        IE.SY.run_system_episode = real
    assert RD.draw is orig and row["pair"] == "A-04+A-15" and row["success"] in (0, 1)
    full = orig(0, 1, 2.0)
    for a in RD.ORDER:
        assert seen["draw"][a] == (full[a] if a in ("A-04", "A-15") else RD.RANGES[a][1])
    assert "camera_error" in seen["kw"]                                       # the camera is nominal unless named