"""The one-degree-of-freedom gantry, using roboharness's own fixture and its own sequence.

`assets/gantry.xml` is the MJCF the original project embeds in `examples/demos/mujoco/fixture.py`,
copied verbatim. The control constants below are that file's: pre-grasp at z +0.05, approach and
grasp at -0.24, lift at -0.10, jaws from (+0.015, -0.015) open to (-0.02, +0.02) shut.

Its reach is a single point straight down, which the profile records as `max_radius 0`, so the
capability layer refuses any target that is not under it -- and this run asks first.

    MUJOCO_GL=egl python examples/mujoco_gantry/run.py
    MUJOCO_GL=egl python examples/mujoco_gantry/run.py --target-y 0.14   # refused
"""

from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / "examples" / "mujoco_gantry" / "assets" / "gantry.xml"
PROFILE = ROOT / "examples" / "mujoco_gantry" / "body_profile.json"
FPS_STEPS = 16  # one rendered frame per this many steps

#: The original fixture's scripted sequence, copied from `build_grasp_phases`.
LEFT_OPEN, LEFT_CLOSED = 0.015, -0.02
RIGHT_OPEN, RIGHT_CLOSED = -0.015, 0.02
PHASES = [
    ("PRE_GRASP", 0.05, LEFT_OPEN, RIGHT_OPEN, 500),
    ("APPROACH", -0.24, LEFT_OPEN, RIGHT_OPEN, 500),
    ("GRASP", -0.24, LEFT_CLOSED, RIGHT_CLOSED, 800),
    ("LIFT", -0.10, LEFT_CLOSED, RIGHT_CLOSED, 800),
]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--target-y",
        type=float,
        default=0.0,
        help="target offset from the slide axis; anything but 0 is refused",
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
    if report.verdict.exit_code != 0:
        print(f"refusing to run the sequence: {report.reason}")
        return report.verdict.exit_code

    model = mujoco.MjModel.from_xml_path(str(MODEL))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    cube = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "cube")
    renderer = mujoco.Renderer(model, height=480, width=640)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), 12, (640, 480))
    stage = {"text": "PRE_GRASP"}

    def frame() -> None:
        renderer.update_scene(data, camera="side")
        img = np.ascontiguousarray(renderer.render()[:, :, ::-1])
        cv2.rectangle(img, (0, 0), (640, 44), (18, 20, 24), -1)
        cv2.putText(
            img,
            stage["text"],
            (12, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        writer.write(img)

    before = float(data.xpos[cube][2])
    try:
        for name, z, left, right, steps in PHASES:
            stage["text"] = name
            data.ctrl[:] = [z, left, right]
            for i in range(steps):
                mujoco.mj_step(model, data)
                if i % FPS_STEPS == 0:
                    frame()
        rose = (float(data.xpos[cube][2]) - before) * 1000
        stage["text"] = f"LIFT  {rose:+.0f} mm"
        for _ in range(24):
            mujoco.mj_step(model, data)
            frame()
    finally:
        writer.release()

    import subprocess

    subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-i",
            args.out,
            "-vf",
            "fps=6,scale=460:-1:flags=lanczos,split[a][b];"
            "[a]palettegen=max_colors=32:stats_mode=diff[p];[b][p]paletteuse=dither=none",
            "-loop",
            "0",
            args.gif,
        ],
        capture_output=True,
        check=False,
    )
    print(f"cube rose {rose:.1f} mm")
    print(f"wrote {args.out} and {args.gif}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
