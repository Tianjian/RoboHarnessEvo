"""The real Unitree G1 grasping at a table, with the pelvis welded so it can stand.

The model is the vendored MuJoCo Menagerie G1: 43 actuators, three-finger hands, the manufacturer's
`stand` keyframe. Its right arm is driven by a bounded least-squares IK and its fingers close on the
cube.

This body's profile is datasheet -- nobody measured a G1 here -- so the capability layer returns
UNASSESSABLE, not PASS. A simulation can still be run for that body, and the banner says so: the
clip shows what the plan would look like, which is exactly what a datasheet body can honestly
produce.

    MUJOCO_GL=egl python examples/mujoco_g1/run.py
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "examples" / "common"))

from ik import solve_scipy  # noqa: E402

SCENE = ROOT / "examples" / "mujoco_g1" / "scene.xml"
PROFILE = ROOT / "examples" / "g1_humanoid" / "body_profile.json"
ARM = [
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
]
FINGERS = {
    "right_hand_thumb_0_joint": -40.0,
    "right_hand_thumb_1_joint": -35.0,
    "right_hand_thumb_2_joint": -70.0,
    "right_hand_index_0_joint": 70.0,
    "right_hand_index_1_joint": 80.0,
    "right_hand_middle_0_joint": 70.0,
    "right_hand_middle_1_joint": 80.0,
}
CUBE_XY = (0.10, -0.46)
FPS = 24
#: One rendered frame per N simulation steps, so the clip plays at real speed. At 2 ms a step,
#: 12 steps is 24 ms -- one frame at 24 fps.
STEPS_PER_FRAME = 12


class G1:
    def __init__(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        key = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, "stand")
        mujoco.mj_resetDataKeyframe(self.model, self.data, key)
        mujoco.mj_forward(self.model, self.data)
        self.arm_adr = {
            n: self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in ARM
        }
        self.finger_adr = {
            n: self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in FINGERS
        }
        # the actuator *index* is the name lookup; actuator_trnid gives the joint it drives
        self.arm_act = {
            n: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in ARM
        }
        self.finger_act = {
            n: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in FINGERS
        }
        self.cube = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "cube")

    def reach(self, target) -> bool:
        return solve_scipy(
            self.model, self.data, "right_hand_thumb_0_link", np.asarray(target, float), ARM
        )

    def set_ctrl(self) -> None:
        for name, act in self.arm_act.items():
            self.data.ctrl[act] = float(self.data.qpos[self.arm_adr[name]])
        for name, act in self.finger_act.items():
            self.data.ctrl[act] = self.data.qpos[self.finger_adr[name]]

    def close_hand(self, fraction: float) -> None:
        for name, act in self.finger_act.items():
            self.data.ctrl[act] = np.radians(FINGERS[name]) * fraction

    def cube_z(self) -> float:
        return float(self.data.xpos[self.cube][2])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "img" / "mujoco_g1.mp4"))
    ap.add_argument("--gif", default=str(ROOT / "docs" / "img" / "mujoco_g1.gif"))
    args = ap.parse_args()

    import cv2

    from roboharness_evo.body.capability import TaskSpec, assess
    from roboharness_evo.body.profile import load

    body = load(PROFILE)
    report = assess(
        TaskSpec(
            "grasp",
            CUBE_XY,
            observe_camera="overhead",
            observe_tool_xy_m=CUBE_XY,
            observe_height_m=1.75,
        ),
        body,
    )
    print(report.describe())
    if report.verdict.exit_code == 2:
        print(f"refusing to run: {report.reason}")
        return 2
    banner = ""
    if report.verdict.exit_code == 3:
        banner = "UNVERIFIED  datasheet body: this is a plan, not evidence"
        print(banner)

    robot = G1()
    cube_jadr = robot.model.jnt_qposadr[
        mujoco.mj_name2id(robot.model, mujoco.mjtObj.mjOBJ_JOINT, "cube_free")
    ]
    robot.data.qpos[cube_jadr : cube_jadr + 3] = [CUBE_XY[0], CUBE_XY[1], 0.742]
    mujoco.mj_forward(robot.model, robot.data)

    renderer = mujoco.Renderer(robot.model, height=480, width=640)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (640, 480))
    stage = {"text": "STAND"}

    def frame() -> None:
        renderer.update_scene(robot.data, camera="side")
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
        if banner:
            cv2.rectangle(img, (0, 444), (640, 480), (18, 20, 24), -1)
            cv2.putText(
                img,
                banner[:58],
                (12, 470),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (120, 160, 255),
                1,
                cv2.LINE_AA,
            )
        writer.write(img)

    def hold(seconds: float, *, grip: float | None = None) -> None:
        steps = max(1, int(seconds / robot.model.opt.timestep))
        for i in range(steps):
            robot.set_ctrl()
            if grip is not None:
                robot.close_hand(grip)
            mujoco.mj_step(robot.model, robot.data)
            if i % STEPS_PER_FRAME == 0:
                frame()

    before = robot.cube_z()
    try:
        stage["text"] = "STAND"
        hold(0.5)

        stage["text"] = "REACH"
        robot.reach(np.array([CUBE_XY[0], CUBE_XY[1], 0.860]))
        hold(0.9)

        stage["text"] = "DESCEND"
        robot.reach(np.array([CUBE_XY[0], CUBE_XY[1], 0.775]))
        hold(0.8)

        stage["text"] = "CLOSE"
        hold(0.9, grip=1.0)
        print(f"hand closed; fingertips near z={robot.data.xpos[robot.cube][2]:.3f}")

        stage["text"] = "LIFT"
        robot.reach(np.array([CUBE_XY[0], CUBE_XY[1], 0.900]))
        hold(1.0, grip=1.0)
        rose = (robot.cube_z() - before) * 1000
        print(f"cube rose {rose:.1f} mm")

        stage["text"] = f"VERIFY  {rose:+.0f} mm"
        hold(0.6, grip=1.0)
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
    print(f"wrote {args.out} and {args.gif}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
