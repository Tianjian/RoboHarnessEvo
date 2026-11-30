"""The classifier, against faults whose kind is known.

These are the four defects the hardware session actually produced, injected into an observation and
offered to the classifier. A ledger that cannot name them is not a ledger, it is a diff.
"""

from __future__ import annotations

import numpy as np
import pytest

from roboharness_evo.ledger import (
    B1_FIELD_OF_VIEW,
    B2_ORIENTATION,
    B3_GEOMETRY,
    B4_ACTUATOR,
    Observation,
    compare,
)

#: A body's keypoints, in the external frame. The base is the fixed reference.
SIM_POINTS = {
    "base": (0.0, 0.0, 0.0),
    "wrist": (0.10, 0.08, 0.20),
    "tcp": (0.14, 0.14, 0.06),
    "finger_left": (0.13, 0.16, 0.04),
}


def sim() -> Observation:
    return Observation(name="sim", points=dict(SIM_POINTS), actuators={"jaw_travel": 0.0115})


def test_identical_runs_produce_an_empty_ledger():
    ledger = compare(sim(), sim(), reference="base")
    assert ledger.findings == []
    assert "no difference" in ledger.describe()


def test_a_body_that_is_the_wrong_size_is_geometry_with_a_scale():
    """The fingers 45 mm short: every point moves proportionally to its distance from the base."""
    scale = 1.18
    real = Observation(
        name="real",
        points={
            name: tuple(coord * scale for coord in point) for name, point in SIM_POINTS.items()
        },
    )
    ledger = compare(sim(), real, reference="base")
    kinds = {finding.kind for finding in ledger.findings}
    assert kinds == {B3_GEOMETRY}
    finding = ledger.findings[0]
    assert "different size" in finding.detail
    assert abs(ledger.to_description_error()["link_scale"] - (scale - 1)) < 0.05


def test_a_mirrored_axis_is_orientation_not_geometry():
    """A mount rotated 180 degrees flips one axis: lengths are right, the sign is not."""
    real = Observation(
        name="real",
        points={name: (point[0], -point[1], point[2]) for name, point in SIM_POINTS.items()},
    )
    ledger = compare(sim(), real, reference="base")
    kinds = {finding.kind for finding in ledger.findings}
    assert kinds == {B2_ORIENTATION}, ledger.describe()
    assert "y axis is mirrored" in ledger.findings[0].detail
    assert ledger.to_description_error()["axis_y_inverted"] == 1.0


def test_an_actuator_that_does_not_arrive_is_actuator():
    """A fraction where degrees were expected: the command and the reading disagree."""
    real = sim()
    real.actuators["jaw_travel"] = 0.0115 * 20.0
    ledger = compare(sim(), real, reference="base")
    kinds = {finding.kind for finding in ledger.findings}
    assert kinds == {B4_ACTUATOR}
    assert abs(ledger.to_description_error()["actuator_ratio"] - 20.0) < 1e-6


def test_a_view_that_exists_in_only_one_run_is_field_of_view():
    real = sim()
    real.frames["wrist"] = np.zeros((8, 8, 3), np.uint8)
    ledger = compare(sim(), real, reference="base")
    kinds = {finding.kind for finding in ledger.findings}
    assert B1_FIELD_OF_VIEW in kinds
    assert any("only in the hardware run" in f.detail for f in ledger.findings)


def test_a_pure_translation_is_reported_with_its_direction():
    shift = np.array([0.0, 0.0, 0.005])
    real = Observation(
        name="real",
        points={name: tuple(np.array(point) + shift) for name, point in SIM_POINTS.items()},
    )
    ledger = compare(sim(), real, reference="base")
    finding = ledger.findings[0]
    assert finding.kind == B3_GEOMETRY
    assert "common offset" in finding.detail
    assert abs(finding.magnitude - 0.005) < 1e-6


def test_a_rotation_of_one_part_is_orientation():
    sim_obs = sim()
    sim_obs.orientations = {"wrist": ((1, 0, 0), (0, 1, 0), (0, 0, 1))}
    real = sim()
    real.orientations = {"wrist": ((1, 0, 0), (0, 0, -1), (0, 1, 0))}
    ledger = compare(sim_obs, real, reference="base")
    assert any(f.kind == B2_ORIENTATION and "rotated 90.0 deg" in f.detail for f in ledger.findings)


def test_no_shared_points_is_reported_rather_than_silently_empty():
    ledger = compare(Observation("a", {"x": (1, 0, 0)}), Observation("b", {"y": (1, 0, 0)}))
    assert ledger.findings
    assert "no shared points" in ledger.findings[0].detail


@pytest.mark.parametrize(
    "kind,name",
    [
        (B1_FIELD_OF_VIEW, "field of view"),
        (B2_ORIENTATION, "orientation"),
        (B3_GEOMETRY, "geometry"),
        (B4_ACTUATOR, "actuator"),
    ],
)
def test_every_kind_has_a_name_a_person_can_read(kind, name):
    from roboharness_evo.ledger import KIND_NAMES

    assert KIND_NAMES[kind] == name
