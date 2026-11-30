"""The gantry, and the target it cannot reach.

This body has one degree of freedom: a vertical slide. It is the fixture the original roboharness
grasp demo used, and its defining property is that its reach is a single point -- recorded in the
profile as max_radius 0. So the interesting simulation is not a grasp; it is the refusal: a target
140 mm off the slide axis is outside reach, and nothing moves.

    MUJOCO_GL=egl python examples/mujoco_gantry/run.py
"""

from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "examples" / "mujoco_gantry" / "scene.xml"
PROFILE = ROOT / "examples" / "mujoco_gantry" / "body_profile.json"
FPS = 30
TIP_Z_AT_ZERO_SLIDE = 0.254


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--target-y",
        type=float,
        default=0.140,
        help="target offset from the slide axis (default: outside its reach)",
    )
    ap.add_argument("--out", default=str(ROOT / "docs" / "img" / "mujoco_gantry.mp4"))
    ap.add_argument("--gif", default=str(ROOT / "docs" / "img" / "mujoco_gantry.gif"))
    args = ap.parse_args()

    import cv2

    from roboharness_evo.body.capability import TaskSpec, assess
    from roboharness_evo.body.profile import load

    body = load(PROFILE)
    report = assess(
        TaskSpec(
            "grasp",
            (0.0, args.target_y),
            observe_camera="top",
            observe_tool_xy_m=(0.0, 0.0),
            observe_height_m=0.149,
        ),
        body,
    )
    print(report.describe())

    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, height=360, width=480)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (960, 360))

    # Whatever the verdict, the clip shows the state the harness left the body in: untouched if it
    # refused, moving if it did not.
    accepted = report.verdict.exit_code == 0
    headline = {0: "ACCEPTED", 2: "REFUSED  infeasible", 3: "REFUSED  unverified"}[
        report.verdict.exit_code
    ]
    for step in range(90):
        if accepted and 20 < step < 70:
            data.ctrl[0] = 0.015 - TIP_Z_AT_ZERO_SLIDE
        mujoco.mj_step(model, data)
        views = []
        for camera in ("top", "observer"):
            renderer.update_scene(data, camera=camera)
            views.append(renderer.render()[:, :, ::-1])
        strip = np.hstack(views)
        cv2.putText(
            strip,
            headline,
            (10, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 220, 90) if accepted else (80, 80, 255),
            2,
            cv2.LINE_AA,
        )
        reason = report.reasons[0][:64] if report.reasons else "target inside the reachable point"
        cv2.putText(
            strip,
            reason,
            (10, 348),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (215, 215, 215),
            1,
            cv2.LINE_AA,
        )
        writer.write(strip)
    writer.release()

    import subprocess

    subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-i",
            args.out,
            "-vf",
            "fps=5,scale=460:-1:flags=lanczos,split[a][b];"
            "[a]palettegen=max_colors=32:stats_mode=diff[p];[b][p]paletteuse=dither=none",
            "-loop",
            "0",
            args.gif,
        ],
        capture_output=True,
        check=False,
    )
    print(f"wrote {args.out} and {args.gif}")
    return report.verdict.exit_code


if __name__ == "__main__":
    raise SystemExit(main())
