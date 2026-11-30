"""Execute the capability-approved plan in MuJoCo and film it.

The capability layer decides whether a body can do a task, and with which parameters. This script
runs the same stages on a simulated body built to the same geometry -- a vertical tool axis, a
26.6 degree camera 57 mm off that axis, a jaw that closes on the cube rather than above it -- so
the contract can be watched instead of read.

Every number the plan uses comes from the profile: the grasp-height bias from the parallel linkage,
the observation window from the camera's field of view, the look offset measured from this scene
rather than assumed.

    MUJOCO_GL=egl python examples/mujoco_grasp/run.py
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "examples" / "mujoco_grasp" / "scene.xml"
PROFILE = ROOT / "examples" / "mujoco_grasp" / "body_profile.json"
FPS = 30
TIP_BELOW_GRIPPER = 0.072  # finger geometry with the linkage extended (closed)
RADIUS_AT_ZERO_SLIDE = 0.090  # q2 = radius - this
TIP_Z_AT_ZERO_SLIDE = 0.178  # q3 = this - tip_z


class CylindricalArm:
    """Yaw, radial slide, vertical slide, parallel jaw. Kinematics are closed form."""

    def __init__(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        self.j = {
            name: self.model.jnt_qposadr[
                mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            ]
            for name in ("j1", "j2", "j3", "jaw_drop", "jaw_left", "jaw_right")
        }
        self.ctrl = {
            name: int(
                self.model.actuator_trnid[
                    mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name), 0
                ]
            )
            for name in ("a1", "a2", "a3", "a_drop", "a_jaw_l", "a_jaw_r")
        }
        self.cube = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "cube")
        self.gripper = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "gripper")

    # -- planning ---------------------------------------------------------
    def look_at(
        self, target_xy: tuple[float, float], tip_z: float, *, iters: int = 3
    ) -> tuple[float, float]:
        """Tool position whose camera optical axis lands on the target.

        Solved rather than computed once: the mount offset rotates with the yaw, so a single
        measurement taken at one bearing points the camera somewhere else at another.
        """
        tool = list(target_xy)
        for _ in range(iters):
            self.move((tool[0], tool[1]), tip_z, seconds=0.05)
            dx, dy = self.look_offset()
            tool[0] = target_xy[0] - dx
            tool[1] = target_xy[1] - dy
        self.move((tool[0], tool[1]), tip_z, seconds=0.05)
        return tool[0], tool[1]

    def plan(self, xy: tuple[float, float], tip_z: float) -> dict[str, float]:
        bearing = math.degrees(math.atan2(xy[1], xy[0]))
        radius = math.hypot(*xy)
        return {
            "j1": bearing,
            "j2": radius - RADIUS_AT_ZERO_SLIDE,
            "j3": TIP_Z_AT_ZERO_SLIDE - tip_z,
        }

    def move(
        self, xy: tuple[float, float], tip_z: float, *, jaw: float = 0.0, seconds: float = 0.9
    ) -> None:
        target = self.plan(xy, tip_z)
        # position actuators take the joint's own units: radians for a hinge, metres for a slide
        self.data.ctrl[self.ctrl["a1"]] = math.radians(target["j1"])
        self.data.ctrl[self.ctrl["a2"]] = target["j2"]
        self.data.ctrl[self.ctrl["a3"]] = target["j3"]
        self.data.ctrl[self.ctrl["a_jaw_l"]] = jaw
        self.data.ctrl[self.ctrl["a_jaw_r"]] = jaw
        # the fingers lengthen as the jaw closes, by the amount the profile records
        self.data.ctrl[self.ctrl["a_drop"]] = (jaw / 0.0115) * 0.020
        for _ in range(int(seconds / self.model.opt.timestep)):
            mujoco.mj_step(self.model, self.data)

    def look_offset(self) -> tuple[float, float]:
        """Where the wrist camera's optical axis lands on the table, relative to the tool."""
        camera = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, "wrist")
        pos = self.data.cam_xpos[camera].copy()
        mat = self.data.cam_xmat[camera].reshape(3, 3)
        axis = -mat[:, 2]  # MuJoCo cameras look along -z
        if axis[2] >= -1e-6:
            raise RuntimeError("the wrist camera is not looking down at the table")
        to_table = -pos[2] / axis[2]
        hit = pos + to_table * axis
        tool = self.data.xpos[self.gripper]
        return float(hit[0] - tool[0]), float(hit[1] - tool[1])

    def cube_z(self) -> float:
        return float(self.data.xpos[self.cube][2])

    def jaw(self) -> float:
        return float(self.data.qpos[self.j["jaw_left"]])

    def fingertip_z(self) -> float:
        return float(self.data.xpos[self.gripper][2]) - TIP_BELOW_GRIPPER


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "img" / "mujoco_grasp.mp4"))
    ap.add_argument("--gif", default=str(ROOT / "docs" / "img" / "mujoco_grasp.gif"))
    args = ap.parse_args()

    import cv2

    # The capability layer runs first, on this body's own profile. If it refuses, nothing moves.
    # A demo that skipped the gate would be showing a plan nobody checked.
    from roboharness_evo.body.capability import TaskSpec, assess
    from roboharness_evo.body.profile import load as load_profile

    body = load_profile(PROFILE)
    bias = body.actuators["gripper"].finger_shortens_when_open_m
    fov = body.camera("wrist").fov_deg
    cube_xy = (0.0, 0.140)
    grasp_tip_z = 0.010 + bias
    report = assess(
        TaskSpec(
            "grasp",
            cube_xy,
            observe_camera="wrist",
            observe_tool_xy_m=(0.0, 0.140 - body.camera("wrist").look_offset_xy_m[1]),
            observe_height_m=0.150,
        ),
        body,
    )
    print(report.describe())
    if report.verdict.exit_code != 0:
        print(f"refusing to move: {report.reason}")
        return report.verdict.exit_code
    print(f"bias {bias * 1000:.0f} mm, camera {fov} deg -> descent tip {grasp_tip_z * 1000:.0f} mm")

    arm = CylindricalArm()
    mujoco.mj_forward(arm.model, arm.data)
    arm.move((0.09, 0.0), 0.150, seconds=0.4)
    offset = arm.look_offset()
    window = 2 * 0.150 * math.tan(math.radians(fov) / 2)
    print(
        f"measured look offset {tuple(round(v * 1000) for v in offset)} mm, "
        f"window {window * 1000:.0f} mm"
    )

    renderer = mujoco.Renderer(arm.model, height=360, width=480)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (960, 360))
    stage = {"text": "PARK"}

    def grab() -> None:
        views = []
        for camera in ("wrist", "observer"):
            renderer.update_scene(arm.data, camera=camera)
            views.append(renderer.render()[:, :, ::-1])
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

    def hold(seconds: float) -> None:
        for _ in range(int(seconds / arm.model.opt.timestep)):
            mujoco.mj_step(arm.model, arm.data)
            grab()

    verify = ""
    try:
        stage["text"] = "PARK"
        arm.move((0.09, 0.0), 0.170, seconds=0.4)
        hold(0.4)

        stage["text"] = "OBSERVE"
        observe_xy = arm.look_at(cube_xy, 0.150)
        arm.move(observe_xy, 0.150, seconds=0.9)
        hold(0.7)

        stage["text"] = "APPROACH"
        arm.move(cube_xy, grasp_tip_z + 0.055, seconds=0.9)
        hold(0.5)

        stage["text"] = "DESCEND"
        arm.move(cube_xy, grasp_tip_z, seconds=0.7)
        hold(0.4)

        stage["text"] = "CLOSE"
        arm.move(cube_xy, grasp_tip_z, jaw=0.0115, seconds=0.6)
        blocked = arm.jaw()
        grip = "blocked" if blocked < 0.0105 else "empty"
        print(f"jaw closed to {blocked * 1000:.2f} mm of 11.5 mm -> {grip}")
        hold(0.4)

        stage["text"] = "LIFT"
        before = arm.cube_z()
        arm.move(cube_xy, grasp_tip_z + 0.070, jaw=0.0115, seconds=0.9)
        hold(0.6)
        after = arm.cube_z()
        rose = (after - before) * 1000
        print(f"cube rose {rose:.1f} mm")

        stage["text"] = f"VERIFY  {rose:+.0f} mm"
        hold(0.6)
        verify = f"jaw {blocked * 1000:.1f} mm, cube {rose:+.0f} mm"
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
    print(f"wrote {args.out} and {args.gif}  ({verify})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
