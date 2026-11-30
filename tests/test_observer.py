"""The external camera's extrinsics, taken from the placement record rather than re-measured."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from observer_project import look_at, project  # noqa: E402

EXTRINSICS = json.loads(
    (ROOT / "examples" / "dofbot_se" / "observer_extrinsics.json").read_text())


def test_the_camera_rotation_is_right_handed():
    rotation = look_at(np.array(EXTRINSICS["position_mm"], float),
                       np.array(EXTRINSICS["aim_mm"], float),
                       np.array(EXTRINSICS["up"], float))
    assert abs(np.linalg.det(rotation) - 1.0) < 1e-9


def test_the_aim_point_projects_to_the_principal_point():
    pixels = project(np.array([EXTRINSICS["aim_mm"]], float), EXTRINSICS)
    intrinsics = EXTRINSICS["intrinsics"]
    assert abs(pixels[0][0] - intrinsics["cx"]) < 1e-6
    assert abs(pixels[0][1] - intrinsics["cy"]) < 1e-6


def test_a_point_between_camera_and_aim_is_closer_to_the_centre():
    near = project(np.array([[400.0, 160.0, 190.0]]), EXTRINSICS)[0]
    far = project(np.array([[0.0, 0.0, 0.0]]), EXTRINSICS)[0]
    centre = np.array([EXTRINSICS["intrinsics"]["cx"], EXTRINSICS["intrinsics"]["cy"]])
    assert np.linalg.norm(near - centre) < np.linalg.norm(far - centre)


def test_the_recorded_grasp_projects_into_the_image():
    """The cube the wrist camera measured must land inside the observer frame."""
    real = json.loads((ROOT / "examples" / "dofbot_se" / "real_observations.json").read_text())
    x, y = real["grasp"]["measured_cube_mm"]
    pixels = project(np.array([[x, y, 90.0]]), EXTRINSICS)[0]
    width, height = EXTRINSICS["intrinsics"]["image_size"]
    assert 0 <= pixels[0] < width
    assert 0 <= pixels[1] < height


def test_a_point_behind_the_camera_is_refused():
    behind = np.array([EXTRINSICS["position_mm"]]) + np.array([[500.0, 500.0, 500.0]])
    try:
        project(behind, EXTRINSICS)
    except ValueError as exc:
        assert "behind" in str(exc)
        return
    raise AssertionError("a point behind the camera should not project")
