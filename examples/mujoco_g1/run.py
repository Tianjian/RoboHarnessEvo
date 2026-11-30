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
#: Full-flexion pose per finger joint, in degrees. These are the *limits* of the close, not a grip:
#: the close ramps towards them and stops at the flexion that makes the most contacts, because
#: without force control the only honest statement is "the fingers touched it here".
FINGERS = {
    "right_hand_thumb_0_joint": -45.0,
    "right_hand_thumb_1_joint": -40.0,
    "right_hand_thumb_2_joint": -80.0,
    "right_hand_index_0_joint": 85.0,
    "right_hand_index_1_joint": 95.0,
    "right_hand_middle_0_joint": 85.0,
    "right_hand_middle_1_joint": 95.0,
}
#: Where the palm goes, so the finger pads straddle the cube instead of closing above it.
DESCEND_Z = 0.905
HAND_CENTRE_BODIES = (
    "right_hand_index_0_link",
    "right_hand_middle_0_link",
    "right_hand_thumb_0_link",
)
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

    def set_ctrl(self, flexion: float = 0.0) -> None:
        for name, act in self.arm_act.items():
            self.data.ctrl[act] = float(self.data.qpos[self.arm_adr[name]])
        for name, act in self.finger_act.items():
            self.data.ctrl[act] = np.radians(FINGERS[name]) * flexion

    def contacts(self) -> int:
        """Contacts between the cube and any hand body -- the only grasp signal this model has."""
        cube = self.cube
        count = 0
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            bodies = (self.model.geom_bodyid[contact.geom1], self.model.geom_bodyid[contact.geom2])
            if (bodies[0] == cube) != (bodies[1] == cube):
                other = bodies[1] if bodies[0] == cube else bodies[0]
                name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, other) or ""
                if "hand" in name:
                    count += 1
        return count

    def hand_centre(self) -> np.ndarray:
        return np.mean(
            [
                self.data.xpos[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)]
                for name in HAND_CENTRE_BODIES
            ],
            axis=0,
        )

    def centre_on(self, target_xy, z: float, *, iters: int = 3) -> None:
        """Put the *hand* over the target, not the wrist.

        The wrist is 2-3 cm behind the palm and the fingers spread either side of it, so aiming the
        wrist at the cube lands the hand beside it. The offset is measured from the model each pass
        rather than hardcoded.
        """
        target = np.array([target_xy[0], target_xy[1], z], float)
        for _ in range(iters):
            self.reach(target)
            offset = self.hand_centre() - target
            offset[2] = 0.0
            target = target - offset
        self.reach(target)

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

    def hold(seconds: float, *, flexion: float = 0.0) -> None:
        steps = max(1, int(seconds / robot.model.opt.timestep))
        for i in range(steps):
            robot.set_ctrl(flexion)
            mujoco.mj_step(robot.model, robot.data)
            if i % STEPS_PER_FRAME == 0:
                frame()

    before = robot.cube_z()
    try:
        stage["text"] = "STAND"
        hold(0.5)

        stage["text"] = "REACH"
        robot.centre_on(CUBE_XY, 0.960)
        hold(0.9)

        stage["text"] = "DESCEND"
        robot.centre_on(CUBE_XY, DESCEND_Z)
        hold(0.8)

        # Close in steps and STOP at the first contact. Closing past it is what happened before:
        # the position-controlled fingers kept going, pushed the cube out of the hand and lost it.
        # Stopping on contact is the three-finger version of reading jaw travel.
        stage["text"] = "CLOSE"
        flexion, contacts = 0.0, 0
        for step_flexion in (0.25, 0.35, 0.45, 0.55, 0.70):
            hold(0.30, flexion=step_flexion)
            count = robot.contacts()
            print(f"  flexion {step_flexion:.2f}: {count} hand-cube contacts")
            if count:
                flexion, contacts = step_flexion, count
                break
        print(f"stopped at flexion {flexion:.2f} with {contacts} contacts")
        hold(0.40, flexion=flexion)

        stage["text"] = "LIFT"
        robot.centre_on(CUBE_XY, DESCEND_Z + 0.070)
        hold(1.0, flexion=flexion)
        rose = (robot.cube_z() - before) * 1000
        print(f"cube rose {rose:.1f} mm")

        stage["text"] = f"LIFT  flexion {flexion:.2f}, {contacts} contacts, {rose:+.0f} mm"
        hold(0.6, flexion=flexion)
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
