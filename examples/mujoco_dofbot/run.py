"""Run the DOFBOT SE's real grasp flow, in its own model, gated by the capability layer.

This does not reimplement the flow. `dofbot_grasp.controller.grasp_task` is the sequence the arm
runs on hardware, and `SimRobot` is the simulator backend it runs through -- so the clip shows the
shipped controller, not a copy of it that can drift.

The model is the URDF-derived one from the same project, and the numbers the capability layer
checks are the ones measured on the arm. Three things therefore hold at once: one controller, one
body, one set of numbers.

    MUJOCO_GL=egl python examples/mujoco_dofbot/run.py
    DOFBOT_GRASP=/path/to/dofbot-grasp MUJOCO_GL=egl python ...   # if not a sibling checkout
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "examples" / "dofbot_se" / "body_profile.json"
SCENE = ROOT / "examples" / "mujoco_dofbot" / "scene.xml"
MODEL = ROOT / "examples" / "mujoco_dofbot" / "assets" / "dofbot_se.xml"
RECORD_SCENE = ROOT / "examples" / "mujoco_dofbot" / "assets" / "scene_run.xml"
DEFAULT_GRASP = Path("/home/toby/Desktop/dofbot-grasp")
#: Seeds the shipped trial uses: all inside the observation window, all confirmed visible.
SEEDS = [(0.000, 0.141), (-0.020, 0.140), (0.010, 0.160)]


def grasp_checkout() -> Path:
    """Where the dofbot-grasp project is, so its controller can be imported rather than copied."""
    candidate = (
        Path(os.environ["DOFBOT_GRASP"]) if os.environ.get("DOFBOT_GRASP") else DEFAULT_GRASP
    )
    if not (candidate / "src" / "dofbot_grasp" / "controller.py").exists():
        raise SystemExit(
            f"the dofbot-grasp checkout is not at {candidate}. Set DOFBOT_GRASP to it, or run "
            f"`dofbot_grasp.controller` from an installed environment."
        )
    return candidate


def detector():
    """GPU segmentation where it exists, the rendered-frame colour rule otherwise."""
    try:
        from dofbot_grasp.tracker import make_detector

        return make_detector(prefer_gpu=True)
    except Exception:  # pragma: no cover - depends on the machine
        sys.path.insert(0, str(grasp_checkout() / "sim"))
        from sim_detector import detect_cube  # type: ignore[import-not-found]

        return detect_cube


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=float, nargs=2, default=SEEDS[0], metavar=("X", "Y"))
    ap.add_argument("--out", default=str(ROOT / "docs" / "img" / "mujoco_dofbot.mp4"))
    ap.add_argument("--gif", default=str(ROOT / "docs" / "img" / "mujoco_dofbot.gif"))
    ap.add_argument("--hold", type=float, default=2.0, help="seconds to hold after the lift")
    args = ap.parse_args()

    import cv2
    import mujoco

    checkout = grasp_checkout()
    sys.path.insert(0, str(checkout / "src"))

    from dofbot_grasp.controller import grasp_task
    from dofbot_grasp.hardware import SimRobot

    from roboharness_evo.body.capability import TaskSpec, assess
    from roboharness_evo.body.profile import load

    # 1. The contract first: can this body see and reach the target at all?
    body = load(PROFILE)
    look = body.camera("wrist").look_offset_xy_m
    report = assess(
        TaskSpec(
            "grasp",
            tuple(args.seed),
            observe_camera="wrist",
            observe_tool_xy_m=(args.seed[0] - look[0], args.seed[1] - look[1]),
            observe_height_m=0.149,
        ),
        body,
    )
    print(report.describe())
    if report.verdict.exit_code != 0:
        print(f"refusing to run the flow: {report.reason}")
        return report.verdict.exit_code

    # 2. The shipped controller, through the shipped simulator backend, on the shipped model.
    # the wrapper scene includes the vendored model and adds the recording cameras
    model = mujoco.MjModel.from_xml_path(str(RECORD_SCENE))
    data = mujoco.MjData(model)
    cube = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "cube_free")]
    data.qpos[cube : cube + 3] = [args.seed[0], args.seed[1], 0.015]
    mujoco.mj_forward(model, data)

    intrinsics = checkout / "calib" / "intrinsics_wrist.json"
    real_cameras = {}
    if intrinsics.exists():
        sys.path.insert(0, str(checkout / "sim"))
        from real_camera import RealCamera  # type: ignore[import-not-found]

        real_cameras["wrist_cam"] = RealCamera(intrinsics)

    io = SimRobot(model, data, img_w=640, img_h=480, real_cameras=real_cameras or None)
    # One view, composed to hold the whole cell at GIF size: the arm's full height, the cube and
    # the table's edge. The model's own `overview` is calibrated against the real bench and is kept
    # as the reference frame, but it crops the arm; the wrist lens is deliberately not shown,
    # because at the grasp height it sees the jaws and nothing else -- which is exactly why the
    # controller verifies with jaw travel instead.
    renderer = mujoco.Renderer(model, height=480, width=640)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), 12, (640, 480))
    stage = {"text": "PARK", "note": ""}

    def frame() -> None:
        renderer.update_scene(data, camera="view")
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
        if stage["note"]:
            cv2.rectangle(img, (0, 444), (640, 480), (18, 20, 24), -1)
            cv2.putText(
                img,
                stage["note"],
                (12, 470),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (220, 220, 220),
                1,
                cv2.LINE_AA,
            )
        writer.write(img)

    original_command = io.command
    staged: list[str] = []

    def on_stage(tag: str) -> None:
        stage["text"] = tag
        staged.append(tag)
        for _ in range(6):
            frame()

    def recording_command(target, gripper=None):
        result = original_command(target, gripper)
        frame()
        return result

    io.command = recording_command  # type: ignore[method-assign]

    result: dict = {}

    def note(text: str) -> None:
        stage["note"] = text

    try:
        result = grasp_task(
            io, detector(), on_stage=on_stage, hold_s=args.hold, watch_timeout_s=30.0
        )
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
            "fps=6,scale=520:-1:flags=lanczos,split[a][b];"
            "[a]palettegen=max_colors=32:stats_mode=diff[p];[b][p]paletteuse=dither=none",
            "-loop",
            "0",
            args.gif,
        ],
        capture_output=True,
        check=False,
    )
    print(f"stages: {' -> '.join(staged)}")
    print(f"  ok: {result.get('ok')}")
    for key in ("reason", "cube", "yaw", "measured", "tip_z_mm"):
        if key in result:
            print(f"  {key}: {result[key]}")
    print(f"wrote {args.out} and {args.gif}")
    return 0 if result.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
