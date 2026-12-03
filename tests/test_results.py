"""Requirements R-02 (determinism) and R-04 (one results row per episode, schema)."""

from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from robo_arm_mjcf import arm_parameters as AP  # noqa: E402
from robo_arm_mjcf import failure as FL  # noqa: E402
from robo_arm_mjcf import ik as IK  # noqa: E402
from robo_arm_mjcf import results as RS  # noqa: E402
from robo_arm_mjcf import scene as SC  # noqa: E402
from robo_arm_mjcf import system as SY  # noqa: E402
from robo_arm_mjcf import trajectory as T  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(not SC.XML.exists(), reason = "run scripts/build_mjcf.py first")

@pytest.fixture(scope = "module")
def rig():
    par = AP.read(ROOT / "cad" / "arm_parameters.csv")
    model = mujoco.MjModel.from_xml_path(str(SC.XML))
    return par, IK.ArmKinematics(par), T.limits_from_model(model, par), np.append(model.key_qpos[2][:5], 0.0), par["finger_travel"] * 1e-3

def row(rig, name, family, seed):
    par, kin, lim, q0, fo = rig
    return RS.episode_row(SY.run_config(name, seed, family, par, kin, lim, q0, fo), name, RS.config_hash(name, par))

def comparable(r):
    return {k: v for k, v in r.items() if k not in RS.TIMING_FIELDS}

def test_same_seed_and_configuration_give_identical_outcomes_and_state_hash(rendering, rig):
    """R-02, with rendered perception, the planner and the contact physics all in the loop."""
    a, b = row(rig, "C0", "S2", 3), row(rig, "C0", "S2", 3)
    assert a["state_hash"] and a["state_hash"] == b["state_hash"]
    ka, kb = comparable(a), comparable(b)
    assert ka.keys() == kb.keys()
    for k in ka:
        assert ka[k] == kb[k] or (isinstance(ka[k], float) and np.isnan(ka[k]) and np.isnan(kb[k])), k

def test_different_seeds_give_different_state_hashes(rig):
    assert row(rig, "A2", "S1", 0)["state_hash"] != row(rig, "A2", "S1", 1)["state_hash"]

def test_row_follows_the_schema_and_round_trips_through_csv(rig, tmp_path):
    rows = [row(rig, "A2", "S1", 0), row(rig, "A3", "S2", 1)]
    for r in rows:
        RS.validate(r)
    assert list(rows[0]) == list(RS.FIELDS)
    assert RS.write_rows(tmp_path / "r.csv", rows) == 2
    back = RS.read_rows(tmp_path / "r.csv")
    assert [r["seed"] for r in back] == ["0", "1"] and [r["config"] for r in back] == ["A2", "A3"]
    assert back[0]["category"] == "" and back[1]["category"] == "collision"
    assert back[0]["config_hash"] == RS.config_hash("A2", rig[0]) and len(back[0]["config_hash"]) == 16
    assert back[1]["failed_criteria"] != ""

def test_config_hash_separates_configurations_and_parameters(rig):
    par = rig[0]
    hashes = {n: RS.config_hash(n, par) for n in SY.CONFIG_KWARGS}
    assert len(set(hashes.values())) == len(hashes)
    assert RS.config_hash("C0", par) == hashes["C0"]
    changed = dict(par)
    k = next(iter(changed))
    changed[k] = changed[k] + 1.0
    assert RS.config_hash("C0", changed) != hashes["C0"]

def test_validate_rejects_bad_rows(rig):
    good = row(rig, "A2", "S1", 0)
    bad = dict(good)
    bad.pop("seed")
    with pytest.raises(ValueError):
        RS.validate(bad)
    bad = dict(good, category = "collision")                        # a success with a category
    with pytest.raises(ValueError):
        RS.validate(bad)
    bad = dict(good, success = 0, category = "nonsense")
    with pytest.raises(ValueError):
        RS.validate(bad)

def test_a_failed_row_has_a_known_category(rig):
    r = row(rig, "A3", "S2", 2)
    assert r["success"] == 0 and r["category"] in FL.CATEGORIES[:-1]