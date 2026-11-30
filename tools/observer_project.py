"""Project known world points into the real observer frame, using the placement record.

The external camera is what makes identification possible at all -- a body cannot see its own mount
(see docs/identification.md). Its extrinsics were never a separate calibration problem: the arm's
previous project recorded where the camera was placed and what it was aimed at, and that fixes the
rotation up to a tripod's vertical.

So this tool answers the question that had been left open: given the world positions the wrist
camera measured, does the observer frame agree with them? It draws the projected points on the real
photograph and writes the annotated image.

    python tools/observer_project.py
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
EXTRINSICS = ROOT / "examples" / "dofbot_se" / "observer_extrinsics.json"
REAL = ROOT / "examples" / "dofbot_se" / "real_observations.json"
DEFAULT_IMAGE = Path("/home/toby/Desktop/dofbot-grasp/calib/grasp_success.png")


def look_at(position: np.ndarray, aim: np.ndarray, up: np.ndarray) -> np.ndarray:
    """Camera-from-world rotation for a camera at `position` looking at `aim`."""
    forward = aim - position
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, up)
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    return np.stack([right, down, forward])  # rows: x_cam, y_cam, z_cam in world


def project(points: np.ndarray, extrinsics: dict) -> np.ndarray:
    """World millimetres -> pixels, for a pinhole camera."""
    position = np.array(extrinsics["position_mm"], float)
    aim = np.array(extrinsics["aim_mm"], float)
    rotation = look_at(position, aim, np.array(extrinsics["up"], float))
    intrinsics = extrinsics["intrinsics"]

    camera = (points - position) @ rotation.T
    if np.any(camera[:, 2] <= 0):
        raise ValueError("a point is behind the observer; the placement record is wrong")
    x = camera[:, 0] / camera[:, 2]
    y = camera[:, 1] / camera[:, 2]
    # the observer lens is not rectilinear: k1 -0.073, k2 +0.074 moves points near the edge by
    # several pixels, and the base sits near the edge
    distortion = intrinsics.get("dist") or []
    if len(distortion) >= 2:
        k1, k2 = float(distortion[0]), float(distortion[1])
        r2 = x * x + y * y
        scale = 1.0 + k1 * r2 + k2 * r2 * r2
        x = x * scale
        y = y * scale
    u = intrinsics["fx"] * x + intrinsics["cx"]
    v = intrinsics["fy"] * y + intrinsics["cy"]
    return np.stack([u, v], axis=1)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=str(DEFAULT_IMAGE))
    ap.add_argument("--out", default=str(ROOT / "docs" / "img" / "observer_projection.png"))
    args = ap.parse_args()

    extrinsics = json.loads(EXTRINSICS.read_text())
    real = json.loads(REAL.read_text())
    grasp = real["grasp"]

    # the world points the session actually recorded, in millimetres
    points = {
        "tcp (servo read-back)": np.array(grasp["tcp_mm"], float),
        "cube (wrist camera)": np.array([*grasp["measured_cube_mm"], 90.0], float),
        "base": np.array([0.0, 0.0, 0.0], float),
    }
    names = list(points)
    pixels = project(np.stack([points[n] for n in names]), extrinsics)
    print(f"image: {args.image}")
    for name, (u, v) in zip(names, pixels, strict=True):
        print(f"  {name:24s} {points[name].round(0)} -> pixel ({u:6.1f}, {v:6.1f})")

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit(f"cannot read {args.image}")
    for name, (u, v) in zip(names, pixels, strict=True):
        point = (round(u), round(v))
        cv2.drawMarker(image, point, (0, 255, 0), cv2.MARKER_CROSS, 26, 2)
        cv2.putText(
            image,
            name.split(" ")[0],
            (point[0] + 14, point[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            1,
            cv2.LINE_AA,
        )
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(args.out, image)
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
