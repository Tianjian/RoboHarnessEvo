"""The capability layer must reproduce the two findings the real robot produced."""

from pathlib import Path

from roboharness_evo.body.capability import TaskSpec, assess, see_window
from roboharness_evo.body.profile import load

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "dofbot_se" / "body_profile.json"


def test_the_observation_window_is_70_mm():
    """149 mm of camera height through a 26.6 degree lens covers 70 mm of desk."""
    assert see_window(26.6, 0.149) == 0.0704 or abs(see_window(26.6, 0.149) - 0.0704) < 1e-3


def test_a_target_inside_the_window_at_a_reachable_radius_is_feasible():
    body = load(EXAMPLE)
    # the arm observes from where it parks, not from above the target
    task = TaskSpec(
        "grasp",
        target_xy_m=(0.0, 0.141),
        grasp_height_m=0.010,
        approach_height_m=0.030,
        observe_height_m=0.149,
        observe_tool_xy_m=(0.0, 0.104),
    )
    report = assess(task, body)
    assert report.feasible, report.reason
    assert report.regions is not None and abs(report.regions.see_window_m - 0.0704) < 1e-3


def test_the_pre_grasp_can_be_out_of_reach_while_the_grasp_is_inside():
    """The measured inversion: at 165 mm the grasp at 10 mm is reachable, the ascent at 65 mm is not."""
    body = load(EXAMPLE)
    task = TaskSpec(
        "grasp",
        target_xy_m=(0.0, 0.165),
        grasp_height_m=0.010,
        approach_height_m=0.065,
        observe_height_m=0.149,
        observe_tool_xy_m=(0.0, 0.104),
    )
    report = assess(task, body)
    assert not report.feasible
    assert "approach" in report.reason
    assert "vertical approach is not available" in report.reason


def test_a_target_beyond_reach_is_refused_with_a_reason():
    body = load(EXAMPLE)
    task = TaskSpec(
        "grasp",
        target_xy_m=(0.0, 0.200),
        grasp_height_m=0.010,
        approach_height_m=0.030,
        observe_height_m=0.149,
        observe_tool_xy_m=(0.0, 0.104),
    )
    report = assess(task, body)
    assert not report.feasible
    assert "exceeds reach" in report.reason


def test_the_parallel_linkage_derives_a_grasp_height_bias():
    body = load(EXAMPLE)
    report = assess(TaskSpec("grasp", (0.0, 0.141), observe_tool_xy_m=(0.0, 0.104)), body)
    assert report.derived_parameters["grasp_height_bias_m"] == 0.020
    assert any("parallel linkage" in note for note in report.notes)


def test_repeatability_sets_a_tolerance_floor():
    body = load(EXAMPLE)
    report = assess(TaskSpec("grasp", (0.0, 0.141), observe_tool_xy_m=(0.0, 0.104)), body)
    assert report.derived_parameters["repeatability_mm"] == 15.0
