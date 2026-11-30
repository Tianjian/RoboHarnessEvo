"""Walk the stepper to a goal, and refuse the step it cannot clear.

The capability layer is asked two questions before anything moves: is the obstacle within the
body's step height, and does it have enough range and sight for the run. If either answer is no,
the body stays where it is.

    MUJOCO_GL=egl python examples/mujoco_walk/run.py --step-height 0.05
    MUJOCO_GL=egl python examples/mujoco_walk/run.py --step-height 0.12 --out ... --gif ...
"""

from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "examples" / "mujoco_walk" / "scene.xml"
PROFILE = ROOT / "examples" / "mujoco_walk" / "body_profile.json"
FPS = 30


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--step-height", type=float, default=0.050)
    ap.add_argument("--goal", type=float, default=2.2)
    ap.add_argument("--out", default=str(ROOT / "docs" / "img" / "mujoco_walk.mp4"))
    ap.add_argument("--gif", default=str(ROOT / "docs" / "img" / "mujoco_walk.gif"))
    args = ap.parse_args()

    import cv2

    from roboharness_evo.body.capability import Obstacle, TraverseTask, assess
    from roboharness_evo.body.profile import load

    body = load(PROFILE)
    report = assess(
        TraverseTask(
            "walk",
            (0.0, args.goal),
            lookahead_m=0.70,
            time_budget_s=60.0,
            obstacles=[Obstacle((0.0, 1.2), args.step_height)],
            observe_camera="observer",
            observe_height_m=1.0,
        ),
        body,
    )
    print(report.describe())
    accepted = report.verdict.exit_code == 0
    if not accepted:
        print(f"refusing to move: {report.reason}")

    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    # stretch the step to the requested height so the picture matches the verdict
    # build the step to the height being asked about, so the picture matches the verdict
    box = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "step_box")
    model.geom_size[box][2] = max(args.step_height / 2, 1e-3)
    model.geom_pos[box][2] = max(args.step_height / 2, 1e-3)
    mujoco.mj_forward(model, data)

    renderer = mujoco.Renderer(model, height=360, width=480)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (480, 360))
    headline = {
        0: "ACCEPTED  step within capability",
        2: "REFUSED  step above capability",
        3: "REFUSED  unverified",
    }[report.verdict.exit_code]
    colour = (0, 220, 90) if accepted else (80, 80, 255)

    for i in range(150):
        if accepted:
            phase = i / 150.0
            # walk: advance, lifting each leg in turn as the step approaches
            data.ctrl[0] = min(args.goal, phase * (args.goal + 0.2))
            near_step = 0.9 < data.qpos[0] < 1.5
            data.ctrl[1] = -0.05 if (near_step and int(phase * 12) % 2 == 0) else 0.0
            data.ctrl[2] = -0.05 if (near_step and int(phase * 12) % 2 == 1) else 0.0
        mujoco.mj_step(model, data)
        # follow the body, or it walks out of a static camera
        camera = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "observer")
        model.cam_pos[camera][1] = float(data.xpos[1][1]) - 0.95
        renderer.update_scene(data, camera="observer")
        frame = np.ascontiguousarray(renderer.render()[:, :, ::-1])
        cv2.putText(
            frame, headline, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 2, cv2.LINE_AA
        )
        reason = report.reasons[0][:46] if report.reasons else f"walked {(args.goal):.1f} m"
        cv2.putText(
            frame, reason, (8, 350), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1, cv2.LINE_AA
        )
        writer.write(frame)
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
