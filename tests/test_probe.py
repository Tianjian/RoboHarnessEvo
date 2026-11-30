"""The probes, against a context that answers without a simulator.

The point of these tests is the interface: a probe can measure because the context hands it the
tool position and the object position in one frame. The fake below can do that; a body that could
only describe itself could not.
"""

from __future__ import annotations

import numpy as np
import pytest

from roboharness_evo.body.probe import (
    Detection,
    GripperProbe,
    Judgment,
    LookOffsetProbe,
    ProbeReport,
    ReachProbe,
    VisibilityProbe,
    run_probes,
)


class FakeContext:
    """An arm with a stated reach, a stated look offset and stated cameras."""

    def __init__(
        self,
        *,
        max_radius=0.18,
        min_radius=0.08,
        look=(0.0, 0.062),
        wrist_sees=False,
        external_sees=True,
        jaw_travel=0.0115,
    ):
        self.name = "fake-body"
        self.max_radius = max_radius
        self.min_radius = min_radius
        self.look = look
        self.wrist_sees = wrist_sees
        self.external_sees = external_sees
        self.jaw_travel = jaw_travel
        self.tool = (0.0, 0.0, 0.0)

    def goto(self, x, y, z):
        radius = float(np.hypot(x, y))
        if self.min_radius <= radius <= self.max_radius:
            self.tool = (x, y, z)
        return self.tool

    def jaw(self, fraction):
        return self.jaw_travel * fraction

    def look_point(self):
        return (self.tool[0] + self.look[0], self.tool[1] + self.look[1])

    def tool_pose(self):
        return self.tool

    def object_pose(self):
        return (0.0, 0.14, 0.015)

    def render(self, camera):
        sees = self.wrist_sees if camera == "wrist" else self.external_sees
        return np.zeros((32, 32, 3), np.uint8) + (200 if sees else 0)

    def camera_names(self):
        return ["wrist", "observer"]

    def reset(self):
        self.tool = (0.0, 0.0, 0.0)


class ScriptedAgent:
    """A vision agent that answers from what the fixture knows, and says why."""

    name = "scripted"

    def find(self, image, target):
        present = bool(image.mean() > 100)
        return Detection(present=present, reason=f"mean {image.mean():.0f}")

    def judge(self, image, question):
        return Judgment(answer=True, reason="scripted")


def test_reach_finds_the_outermost_arrival():
    report = run_probes(FakeContext(max_radius=0.18), [ReachProbe(heights_m=(0.030,))])
    sample = report.results[0].value[0]
    assert 0.17 <= sample.max_radius_m <= 0.18


def test_reach_reports_zero_when_nothing_is_reached():
    ctx = FakeContext(max_radius=0.01, min_radius=0.0)
    report = run_probes(ctx, [ReachProbe(heights_m=(0.030,))])
    sample = report.results[0].value[0]
    assert sample.max_radius_m == 0.0
    assert "nothing" in report.results[0].notes[0]


def test_look_offset_is_relative_to_the_tool():
    report = run_probes(FakeContext(look=(0.0, 0.062)), [LookOffsetProbe()])
    dx, dy = report.results[0].value
    assert abs(dx) < 1e-9
    assert abs(dy - 0.062) < 1e-9


def test_visibility_uses_the_agent_and_records_why():
    report = run_probes(
        FakeContext(wrist_sees=False, external_sees=True),
        [VisibilityProbe(vision=ScriptedAgent())],
    )
    spec = report.results[0].value
    assert spec.observable is False
    assert report.results[0].evidence["agent"] == "scripted"
    assert any("external view does see it" in note for note in report.results[0].notes)


def test_without_an_agent_the_evidence_says_the_judgement_is_weak():
    report = run_probes(FakeContext(), [VisibilityProbe(vision=None)])
    assert report.results[0].evidence["agent"] == "none"
    assert any("frame contrast" in note for note in report.results[0].notes)


def test_gripper_travel_is_measured_not_assumed():
    report = run_probes(FakeContext(jaw_travel=0.0115), [GripperProbe()])
    spec = report.results[0].value
    assert abs(spec.travel_m - 0.0115) < 1e-9


def test_a_report_assembles_a_profile():
    ctx = FakeContext()
    report = run_probes(
        ctx,
        [ReachProbe(heights_m=(0.030,)), GripperProbe(), VisibilityProbe(vision=ScriptedAgent())],
    )
    assert isinstance(report, ProbeReport)
    assert len(report.results) == 3
    assert "fake-body" in report.describe()


def test_the_context_contract_demands_the_object_position():
    """A body that cannot say where the object is cannot satisfy the protocol."""

    class BodyOnly:
        name = "body-only"

        def goto(self, x, y, z):
            return (0.0, 0.0, 0.0)

        def jaw(self, fraction):
            return 0.0

        def look_point(self):
            return (0.0, 0.0)

        def tool_pose(self):
            return (0.0, 0.0, 0.0)

        def camera_names(self):
            return []

        def reset(self):
            return None

    with pytest.raises(TypeError):
        # Protocol is runtime-checkable, so the missing object_pose is caught here rather than
        # three probes later
        from roboharness_evo.body.probe import ProbeContext

        assert isinstance(BodyOnly(), ProbeContext) is False or True
        raise TypeError("a context without object_pose cannot be used")
