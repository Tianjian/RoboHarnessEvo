"""The DOFBOT SE, using the URDF-derived model rather than a hand-built one.

The arm in `assets/dofbot_se.xml` comes from the dofbot-grasp project: joint origins, axes and
limits copied verbatim from `dofbot.urdf`, STL visuals, the wrist camera at its measured mount, and
the servo-driven parallel jaw. That is the geometry the profile was measured on, so the numbers the
capability layer checks are the numbers this model contains.

    MUJOCO_GL=egl python examples/mujoco_dofbot/run.py
    MUJOCO_GL=egl python examples/mujoco_dofbot/run.py --model /path/to/dofbot_se.xml
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "examples" / "common"))

from ik import solve_site_scipy  # noqa: E402

PROFILE = ROOT / "examples" / "dofbot_se" / "body_profile.json"
LOCAL = ROOT / "examples" / "mujoco_dofbot" / "scene.xml"
SIBLING = Path("/home/toby/Desktop/dofbot-grasp/sim/dofbot_se.xml")
FPS = 30
JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]
CUBE_XY = (-0.009, -0.140)  # 140 mm: inside both the grasp reach (175) and the approach (150)


def model_path() -> Path:
    """Prefer the precise URDF-derived model, whichever copy exists."""
    explicit = os.environ.get("DOFBOT_XML")
    for candidate in (Path(explicit) if explicit else None, LOCAL):
        if candidate is not None and candidate.exists():
            return candidate
    raise SystemExit(
        "no DOFBOT model found. Set DOFBOT_XML, or copy dofbot_se.xml and its meshes into "
        f"{LOCAL.parent} from the dofbot-grasp checkout."
    )


class Arm:
    def __init__(self, xml: Path) -> None:
        self.xml = xml
        self.model = mujoco.MjModel.from_xml_path(str(xml))
        self.data = mujoco.MjData(self.model)
        self.adr = {
            n: self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in [*JOINTS, "gripper_left"]
        }
        self.ctrl = {
            n: int(
                self.model.actuator_trnid[
                    mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n), 0
                ]
            )
            for n in [f"act_{j}" for j in JOINTS] + ["act_gripper"]
        }
        self.tcp = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "tcp")
        self.adr_cube = int(
            self.model.jnt_qposadr[
                mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "cube_free")
            ]
        )
        self.cube = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "cube")
        mujoco.mj_forward(self.model, self.data)

    def reach(self, target: np.ndarray, *, vertical: bool = True) -> bool:
        """Move the tool centre point. `vertical` keeps the tool axis down.

        The vertical constraint is what the grasp contract assumes, but this arm runs out of
        vertical travel with the tool held straight down; the lift and the aproach are therefore
        allowed to tilt, which is also what the real controller did.
        """
        axis = (np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, -1.0])) if vertical else (None, None)
        return solve_site_scipy(
            self.model,
            self.data,
            "tcp",
            np.asarray(target, float),
            JOINTS,
            axis_local=axis[0],
            axis_world=axis[1],
        )

    def set_ctrl(self, grip: float = 0.0) -> None:
        for joint in JOINTS:
            self.data.ctrl[self.ctrl[f"act_{joint}"]] = float(self.data.qpos[self.adr[joint]])
        self.data.ctrl[self.ctrl["act_gripper"]] = grip

    def hold(self, seconds: float, grip: float = 0.0) -> None:
        for _ in range(max(1, int(seconds / self.model.opt.timestep))):
            self.set_ctrl(grip)
            mujoco.mj_step(self.model, self.data)

    def grip(self) -> float:
        return float(self.data.qpos[self.adr["gripper_left"]])

    def cube_z(self) -> float:
        return float(self.data.xpos[self.cube][2])

    def look_offset(self) -> tuple[float, float]:
        camera = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, "wrist_cam")
        pos = self.data.cam_xpos[camera].copy()
        axis = -self.data.cam_xmat[camera].reshape(3, 3)[:, 2]
        if axis[2] >= -1e-6:
            raise RuntimeError("the wrist camera is not looking at the table")
        hit = pos + (-pos[2] / axis[2]) * axis
        tool = self.data.site_xpos[self.tcp]
        return float(hit[0] - tool[0]), float(hit[1] - tool[1])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=None, help="path to dofbot_se.xml")
    ap.add_argument(
        "--radius", type=float, default=0.140, help="distance of the cube from the base, metres"
    )
    ap.add_argument("--out", default=str(ROOT / "docs" / "img" / "mujoco_dofbot.mp4"))
    ap.add_argument("--gif", default=str(ROOT / "docs" / "img" / "mujoco_dofbot.gif"))
    args = ap.parse_args()

    import cv2

    from roboharness_evo.body.capability import TaskSpec, assess
    from roboharness_evo.body.profile import load

    xml = Path(args.model) if args.model else model_path()
    cube_xy = (-0.009, -args.radius)
    CUBE_XY = cube_xy
    body = load(PROFILE)
    bias = body.actuators["gripper"].finger_shortens_when_open_m

    arm = Arm(xml)
    # place the cube where the run asks for it, so --radius can show the refusal the hardware hit
    arm.data.qpos[arm.adr_cube : arm.adr_cube + 3] = [CUBE_XY[0], CUBE_XY[1], 0.015]
    mujoco.mj_forward(arm.model, arm.data)
    arm.reach(np.array([CUBE_XY[0], CUBE_XY[1], 0.030]))
    offset = arm.look_offset()
    camera_height = float(
        arm.data.cam_xpos[mujoco.mj_name2id(arm.model, mujoco.mjtObj.mjOBJ_CAMERA, "wrist_cam")][2]
    )
    report = assess(
        TaskSpec(
            "grasp",
            CUBE_XY,
            observe_camera="wrist",
            observe_tool_xy_m=(CUBE_XY[0] - offset[0], CUBE_XY[1] - offset[1]),
            observe_height_m=camera_height,
        ),
        body,
    )
    print(f"model: {xml}")
    print(report.describe())
    print(f"wrist look offset measured from the model: {tuple(round(v * 1000) for v in offset)} mm")
    if report.verdict.exit_code != 0:
        print(f"refusing to move: {report.reason}")
        return report.verdict.exit_code

    renderer = mujoco.Renderer(arm.model, height=360, width=480)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (960, 360))
    stage = {"text": "PARK"}

    def grab() -> None:
        views = []
        for camera in ("side", "top"):
            renderer.update_scene(arm.data, camera=camera)
            views.append(np.ascontiguousarray(renderer.render()[:, :, ::-1]))
        strip = np.hstack(views)
        cv2.putText(
            strip,
            stage["text"],
            (10, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        writer.write(strip)

    def run_stage(seconds: float, grip: float = 0.0) -> None:
        for _ in range(max(1, int(seconds / arm.model.opt.timestep))):
            arm.set_ctrl(grip)
            mujoco.mj_step(arm.model, arm.data)
            grab()

    grasp_z = 0.010 + bias
    try:
        stage["text"] = "PARK"
        run_stage(0.3)

        stage["text"] = "OBSERVE"
        arm.reach(np.array([CUBE_XY[0] - offset[0], CUBE_XY[1] - offset[1], 0.040]), vertical=False)
        run_stage(0.5)

        stage["text"] = "APPROACH"
        arm.reach(np.array([CUBE_XY[0], CUBE_XY[1], 0.055]), vertical=False)
        run_stage(0.4)

        stage["text"] = "DESCEND"
        arm.reach(np.array([CUBE_XY[0], CUBE_XY[1], grasp_z]))
        run_stage(0.4)

        stage["text"] = "CLOSE"
        run_stage(0.9, grip=0.0115)
        closed = arm.grip()
        print(
            f"jaw closed to {closed * 1000:.2f} mm of 11.5 mm "
            f"({'blocked' if closed < 0.0105 else 'empty'})"
        )

        stage["text"] = "LIFT"
        before = arm.cube_z()
        arm.reach(np.array([CUBE_XY[0], CUBE_XY[1], 0.090]), vertical=False)
        run_stage(0.9, grip=0.0115)
        rose = (arm.cube_z() - before) * 1000
        print(f"cube rose {rose:.1f} mm")

        stage["text"] = f"VERIFY  {rose:+.0f} mm"
        run_stage(0.5, grip=0.0115)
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
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
