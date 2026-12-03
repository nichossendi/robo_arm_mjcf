"""Failure taxonomy of PROTOCOL section 7: one unit test per category, the earliest-event rule, the precedence of sim_instability."""

import pytest

from robo_arm_mjcf import failure as FL

def ev(**kw):
    return FL.Events(**kw)

@pytest.mark.parametrize("name", FL.CATEGORIES[:-1])
def test_each_category_alone(name):
    t = FL.PERCEPTION_TIME if name == "perception_failure" else FL.PLANNING_TIME if name == "planning_failure" else 4.2
    assert FL.classify(ev(**{name: t})) == name

def test_no_event_is_unclassified():
    assert FL.classify(ev()) == "unclassified"

def test_categories_match_the_protocol_table():
    """The categories appear in the section 7 table of the protocol in the order of `CATEGORIES`."""
    from pathlib import Path
    text = (Path(__file__).resolve().parents[1] / "docs" / "PROTOCOL.md").read_text()
    sec = text.split("## 7. Failure taxonomy")[1].split("\n## ")[0]
    rows = [line.split("|")[1].strip() for line in sec.splitlines() if line.startswith("| ") and not line.startswith("| Category")]
    assert rows == list(FL.CATEGORIES)

def test_earliest_event_wins():
    assert FL.classify(ev(collision = 3.0, grasp_failure = 5.0, placement_error = 20.0)) == "collision"
    assert FL.classify(ev(collision = 6.0, grasp_failure = 5.0)) == "grasp_failure"
    assert FL.classify(ev(drop_in_transit = 9.0, placement_error = 20.0, timeout = 30.0)) == "drop_in_transit"
    assert FL.classify(ev(placement_error = 20.0, timeout = 30.0)) == "placement_error"

def test_perception_and_planning_precede_physics():
    assert FL.classify(ev(perception_failure = FL.PERCEPTION_TIME, collision = 0.1)) == "perception_failure"
    assert FL.classify(ev(planning_failure = FL.PLANNING_TIME, collision = 0.1)) == "planning_failure"
    assert FL.classify(ev(perception_failure = FL.PERCEPTION_TIME, planning_failure = FL.PLANNING_TIME)) == "perception_failure"

def test_sim_instability_takes_precedence_even_when_later():
    assert FL.classify(ev(sim_instability = 25.0, perception_failure = FL.PERCEPTION_TIME, collision = 0.2)) == "sim_instability"

def test_ties_follow_table_order():
    assert FL.classify(ev(collision = 5.0, grasp_failure = 5.0)) == "collision"
    assert FL.classify(ev(drop_in_transit = 7.0, placement_error = 7.0, timeout = 7.0)) == "drop_in_transit"

def test_merge_keeps_earlier_times():
    a, b = ev(collision = 3.0, timeout = 30.0), ev(collision = 2.0, grasp_failure = 5.0)
    m = a.merged(b)
    assert (m.collision, m.grasp_failure, m.timeout, m.drop_in_transit) == (2.0, 5.0, 30.0, None)

def test_count_includes_zero_categories_in_table_order():
    c = FL.count(["collision", "collision", "timeout"])
    assert list(c) == list(FL.CATEGORIES)
    assert c["collision"] == 2 and c["timeout"] == 1 and c["unclassified"] == 0 and sum(c.values()) == 3