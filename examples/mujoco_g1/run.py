"""The G1's grasp stages in MuJoCo, gated by its datasheet profile.

The humanoid here is a standing body with a seven-joint right arm -- it does not walk, and the
README says so. What it does is the part the grasp contract covers: the head camera finds the
cube, the arm reaches above it, descends, closes, lifts.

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

from ik import solve_ik, solve_pose  # noqa: E402

SCENE = ROOT / "examples" / "mujoco_g1" / "scene.xml"
PROFILE = ROOT / "examples" / "g1_humanoid" / "body_profile.json"
FPS = 30
ARM = ["r0", "r1", "r2", "r3", "r4"]


class Humanoid:
    def __init__(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        self.adr = {
            n: self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in [*ARM, "jaw_left", "jaw_right"]
        }
        self.ctrl = {
            n: int(
                self.model.actuator_trnid[
                    mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n), 0
                ]
            )
            for n in ["a_r0", "a_r1", "a_r2", "a_r3", "a_r4", "a_jaw_l", "a_jaw_r"]
        }
        self.cube = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "cube")
        self.tool_vertical = True

    def reach(self, target: np.ndarray) -> bool:
        # tool attitude matters as much as position: a position-only solve leaves the fingers
        # hanging at whatever angle it found, and they close beside the cube instead of on it
        posed = solve_pose(
            self.model,
            self.data,
            "r_tool",
            np.asarray(target, float),
            np.array([0.0, 0.0, -1.0]),
            np.array([0.0, 0.0, -1.0]),
            ARM,
            orientation_weight=0.15,
        )
        if posed:
            return True
        # the vertical-tool constraint is not always satisfiable on this five-joint chain; fall
        # back to position and record that the tool attitude was not guaranteed
        self.tool_vertical = False
        return solve_ik(self.model, self.data, "r_tool", np.asarray(target, float), ARM)

    def set_ctrl(self, jaw: float = 0.0) -> None:
        """Hold the arm where the IK left it and command the jaw."""
        for i, name in enumerate(ARM):
            self.data.ctrl[self.ctrl[f"a_r{i}"]] = float(self.data.qpos[self.adr[name]])
        self.data.ctrl[self.ctrl["a_jaw_l"]] = jaw
        self.data.ctrl[self.ctrl["a_jaw_r"]] = jaw

    def drive(self, seconds: float, jaw: float = 0.0) -> None:
        steps = max(1, int(seconds / self.model.opt.timestep))
        for _ in range(steps):
            self.set_ctrl(jaw)
            mujoco.mj_step(self.model, self.data)

    def jaw(self) -> float:
        return float(self.data.qpos[self.adr["jaw_left"]])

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
            (0.0, 0.30),
            observe_camera="overhead",
            observe_tool_xy_m=(0.0, 0.30),
            observe_height_m=1.5,
        ),
        body,
    )
    print(report.describe())
    print("this body is a datasheet profile, so the verdict above is the honest one")

    robot = Humanoid()
    mujoco.mj_forward(robot.model, robot.data)
    renderer = mujoco.Renderer(robot.model, height=360, width=480)
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (960, 360))
    stage = {"text": "STAND"}

    def grab() -> None:
        views = []
        for camera in ("head", "overhead"):
            renderer.update_scene(robot.data, camera=camera)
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
        for _ in range(max(1, int(seconds / robot.model.opt.timestep))):
            robot.set_ctrl(jaw)
            mujoco.mj_step(robot.model, robot.data)
            grab()

    try:
        stage["text"] = "STAND"
        hold(0.3)

        stage["text"] = "REACH"
        robot.reach(np.array([0.0, 0.30, 0.880]))
        hold(0.5)

        stage["text"] = "DESCEND"
        robot.reach(np.array([0.0, 0.30, 0.775]))
        hold(0.4)

        stage["text"] = "CLOSE"
        hold(0.8, jaw=0.030)
        print(f"jaw closed to {robot.jaw() * 1000:.1f} mm of 30 mm")

        stage["text"] = "LIFT"
        before = robot.cube_z()
        robot.reach(np.array([0.0, 0.30, 0.900]))
        hold(0.8, jaw=0.030)
        rose = (robot.cube_z() - before) * 1000
        print(f"cube rose {rose:.1f} mm")

        stage["text"] = f"VERIFY  {rose:+.0f} mm"
        hold(0.5, jaw=0.030)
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
