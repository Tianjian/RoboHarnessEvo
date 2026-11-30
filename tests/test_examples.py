"""Three bodies from different worlds, one contract.

A measured hobby arm, a datasheet humanoid, and a one-degree-of-freedom fixture. The capability
layer asks about windows and radii, not joint counts, so all three are the same kind of object to
it -- and the verdicts differ for the right reasons.
"""

from pathlib import Path

import pytest

from roboharness_evo.body.capability import TaskSpec, assess
from roboharness_evo.body.profile import load
from roboharness_evo.eval.verdict import Verdict

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def body(name: str):
    return load(EXAMPLES / name / "body_profile.json")


def run(name: str, *, y: float, camera: str, tool_y: float = 0.0, observe_height: float = 0.149):
    return assess(
        TaskSpec(
            "grasp",
            (0.0, y),
            observe_camera=camera,
            observe_tool_xy_m=(0.0, tool_y),
            observe_height_m=observe_height,
        ),
        body(name),
    )


def test_the_measured_arm_passes_where_it_can_work():
    report = run("dofbot_se", y=0.141, camera="wrist", tool_y=0.104)
    assert report.verdict is Verdict.PASS
    assert report.confidence == "measured"


def test_the_measured_arm_refuses_where_the_approach_is_out_of_reach():
    report = run("dofbot_se", y=0.165, camera="wrist", tool_y=0.104)
    assert report.verdict is Verdict.INFEASIBLE
    assert "vertical approach is not available" in report.reason


def test_a_datasheet_body_is_unassessable_not_passing():
    """The G1 can almost certainly do it. Nobody measured it, so it does not get a pass."""
    report = run("g1_humanoid", y=0.40, camera="overhead", observe_height=1.5)
    assert report.feasible
    assert report.verdict is Verdict.UNASSESSABLE
    assert any("probe" in note for note in report.notes)


def test_a_datasheet_body_is_still_refused_when_it_cannot():
    report = run("g1_humanoid", y=0.90, camera="overhead", observe_height=1.5)
    assert report.verdict is Verdict.INFEASIBLE
    assert "exceeds reach" in report.reason


def test_a_one_dof_body_goes_through_the_same_contract():
    """A gantry and a humanoid are the same kind of object to the capability layer."""
    under = run("slide_gantry", y=0.0, camera="top")
    assert under.feasible and under.verdict is Verdict.UNASSESSABLE

    away = run("slide_gantry", y=0.140, camera="top")
    assert away.verdict is Verdict.INFEASIBLE
    assert "observation window" in away.reason


def test_a_one_dof_body_reaches_only_straight_down():
    report = run("slide_gantry", y=0.0, camera="top")
    assert report.regions is not None
    assert report.regions.reach_radius_grasp_m == 0.0


@pytest.mark.parametrize("name", ["dofbot_se", "g1_humanoid", "slide_gantry"])
def test_every_example_loads_and_answers(name):
    profile = body(name)
    assert profile.id
    report = assess(TaskSpec("grasp", (0.0, 0.05), observe_camera=profile.cameras[0].name), profile)
    assert isinstance(report.feasible, bool)
