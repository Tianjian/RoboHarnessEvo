"""Walking asks different questions from grasping, through the same contract."""

from pathlib import Path

import pytest

from roboharness_evo.body.capability import Obstacle, TraverseTask, assess
from roboharness_evo.body.profile import load
from roboharness_evo.eval.verdict import Verdict

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def g1():
    return load(EXAMPLES / "g1_humanoid" / "body_profile.json")


def test_the_humanoid_declares_locomotion():
    walk = g1().locomotion
    assert walk is not None
    assert walk.max_step_height_m == 0.10
    assert walk.measured is False


def test_an_arm_has_no_locomotion_and_is_refused():
    arm = load(EXAMPLES / "dofbot_se" / "body_profile.json")
    report = assess(TraverseTask("walk", (0.0, 1.0)), arm)
    assert report.verdict is Verdict.INFEASIBLE
    assert "not a walking body" in report.reason


def test_a_short_flat_walk_on_datasheet_numbers_is_unassessable():
    report = assess(TraverseTask("walk", (0.0, 8.0)), g1())
    assert report.feasible
    assert report.verdict is Verdict.UNASSESSABLE


def test_a_step_taller_than_the_body_can_clear_is_refused():
    report = assess(TraverseTask("walk", (0.0, 8.0), obstacles=[Obstacle((0.0, 4.0), 0.18)]), g1())
    assert report.verdict is Verdict.INFEASIBLE
    assert "exceeds the 100 mm step height" in report.reason


def test_a_step_it_can_clear_is_not_a_reason_to_refuse():
    report = assess(TraverseTask("walk", (0.0, 8.0), obstacles=[Obstacle((0.0, 4.0), 0.08)]), g1())
    assert report.feasible


def test_the_camera_must_see_further_than_it_can():
    """The observation window, widened to a corridor: it has to see far enough to react."""
    report = assess(TraverseTask("walk", (0.0, 8.0), lookahead_m=3.0), g1())
    assert report.verdict is Verdict.INFEASIBLE
    assert "less than the 3.00 m needed to react" in report.reason


def test_a_corridor_wider_than_the_camera_is_refused():
    report = assess(TraverseTask("walk", (0.0, 8.0), corridor_half_width_m=1.5), g1())
    assert report.verdict is Verdict.INFEASIBLE
    assert "narrower than the" in report.reason


def test_the_time_budget_is_a_capability_check_not_a_wish():
    report = assess(TraverseTask("walk", (0.0, 8.0), time_budget_s=2.0), g1())
    assert report.verdict is Verdict.INFEASIBLE
    assert "over the 2 s budget" in report.reason


def test_beyond_the_walking_range_is_refused():
    report = assess(TraverseTask("walk", (0.0, 2500.0)), g1())
    assert report.verdict is Verdict.INFEASIBLE
    assert "exceeds the 2000.0 m walking range" in report.reason


@pytest.mark.parametrize("name", ["g1_humanoid"])
def test_the_report_carries_the_numbers_behind_the_answer(name):
    report = assess(TraverseTask("walk", (0.0, 8.0)), load(EXAMPLES / name / "body_profile.json"))
    assert report.details["distance_m"] == 8.0
    assert report.details["see_window_m"] > 2.0
