"""The DOFBOT SE's own stages, in MuJoCo, gated by the profile measured on the real arm.

Same profile, same stages, same numbers as the hardware session: observe from 62 mm off the cube
because the camera looks past the tool, descend to the modelled grasp height plus the linkage
bias, close until the cube blocks the jaws, lift, and verify from the jaws.

    MUJOCO_GL=egl python examples/mujoco_dofbot/run.py
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "examples" / "common"))

from ik import solve_ik  # noqa: E402

SCENE = ROOT / "examples" / "mujoco_dofbot" / "scene.xml"
PROFILE = ROOT / "examples" / "dofbot_se" / "body_profile.json"
FPS = 30
TOOL_SEGMENT = 0.030
FINGER_BELOW_TOOL = 0.044


class Arm:
    def __init__(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        self.adr = {
            n: self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in ("q1", "q2", "q3", "q4", "q5", "jaw_left", "jaw_right")
        }
        self.ctrl = {
            n: int(
                self.model.actuator_trnid[
                    mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n), 0
                ]
            )
            for n in ("a1", "a2", "a3", "a4", "a5", "a_jaw_l", "a_jaw_r")
        }
        self.tool = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "tool")
        self.cube = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "cube")

    def reach(self, target: np.ndarray) -> bool:
        """Vertical tool at `target`: solve the wrist, then set the wrist pitch for the tool."""
        wrist_target = np.array([target[0], target[1], target[2] + TOOL_SEGMENT])
        ok = solve_ik(self.model, self.data, "wrist", wrist_target, ["q1", "q2", "q3"])
        self.data.qpos[self.adr["q4"]] = (
            math.radians(90.0)
            - float(self.data.qpos[self.adr["q2"]])
            - float(self.data.qpos[self.adr["q3"]])
        )
        self.data.qpos[self.adr["q5"]] = 0.0
        mujoco.mj_forward(self.model, self.data)
        return ok

    def drive(self, seconds: float, jaw: float = 0.0) -> None:
        for name in ("q1", "q2", "q3", "q4", "q5"):
            self.data.ctrl[self.ctrl["a" + name[1]]] = float(self.data.qpos[self.adr[name]])
        self.data.ctrl[self.ctrl["a_jaw_l"]] = jaw
        self.data.ctrl[self.ctrl["a_jaw_r"]] = jaw
        for _ in range(int(seconds / self.model.opt.timestep)):
            for name in ("q1", "q2", "q3", "q4", "q5"):
                self.data.ctrl[self.ctrl["a" + name[1]]] = float(self.data.qpos[self.adr[name]])
            mujoco.mj_step(self.model, self.data)

    def jaw(self) -> float:
        return float(self.data.qpos[self.adr["jaw_left"]])

    def cube_z(self) -> float:
        return float(self.data.xpos[self.cube][2])

    def look_offset(self) -> tuple[float, float]:
        camera = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, "wrist")
        pos = self.data.cam_xpos[camera].copy()
        axis = -self.data.cam_xmat[camera].reshape(3, 3)[:, 2]
        to_table = -pos[2] / axis[2]
        hit = pos + to_table * axis
        tool = self.data.xpos[self.tool]
        return float(hit[0] - tool[0]), float(hit[1] - tool[1])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "img" / "mujoco_dofbot.mp4"))
    ap.add_argument("--gif", default=str(ROOT / "docs" / "img" / "mujoco_dofbot.gif"))
    args = ap.parse_args()

    import cv2

    from roboharness_evo.body.capability import TaskSpec, assess
    from roboharness_evo.body.profile import load

    body = load(PROFILE)
    bias = body.actuators["gripper"].finger_shortens_when_open_m
    cube_xy = (0.0, 0.140)
    grasp_tool_z = FINGER_BELOW_TOOL + 0.002  # fingers just straddle the table

    arm = Arm()
    mujoco.mj_forward(arm.model, arm.data)
    arm.reach(np.array([0.09, 0.0, 0.130]))
    offset = arm.look_offset()
    report = assess(
        TaskSpec(
            "grasp",
            cube_xy,
            observe_camera="wrist",
            observe_tool_xy_m=(cube_xy[0] - offset[0], cube_xy[1] - offset[1]),
            observe_height_m=0.149,
        ),
        body,
    )
    print(report.describe())
    print(
        f"measured look offset {tuple(round(v * 1000) for v in offset)} mm, "
        f"linkage bias {bias * 1000:.0f} mm"
    )
    if report.verdict.exit_code != 0:
        print(f"refusing to move: {report.reason}")
        return report.verdict.exit_code

    renderer = mujoco.Renderer(arm.model, height=360, width=480)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (960, 360))
    stage = {"text": "PARK"}

    def grab() -> None:
        views = []
        for camera in ("wrist", "observer"):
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

    def hold(seconds: float, jaw: float = 0.0) -> None:
        for _ in range(int(seconds / arm.model.opt.timestep)):
            arm.drive(0.0, jaw=jaw)
            grab()

    try:
        stage["text"] = "PARK"
        hold(0.3)

        stage["text"] = "OBSERVE"
        arm.reach(np.array([cube_xy[0] - offset[0], cube_xy[1] - offset[1], 0.130]))
        hold(0.6)

        stage["text"] = "APPROACH"
        arm.reach(np.array([cube_xy[0], cube_xy[1], grasp_tool_z + 0.050]))
        hold(0.4)

        stage["text"] = "DESCEND"
        arm.reach(np.array([cube_xy[0], cube_xy[1], grasp_tool_z]))
        hold(0.4)

        stage["text"] = "CLOSE"
        hold(0.9, jaw=0.0115)
        print(
            f"jaw closed to {arm.jaw() * 1000:.2f} mm of 11.5 mm "
            f"({'blocked' if arm.jaw() < 0.0105 else 'empty'})"
        )

        stage["text"] = "LIFT"
        before = arm.cube_z()
        arm.reach(np.array([cube_xy[0], cube_xy[1], grasp_tool_z + 0.075]))
        hold(0.8, jaw=0.0115)
        rose = (arm.cube_z() - before) * 1000
        print(f"cube rose {rose:.1f} mm")

        stage["text"] = f"VERIFY  {rose:+.0f} mm"
        hold(0.6, jaw=0.0115)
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
