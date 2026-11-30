"""A ProbeContext over a MuJoCo scene.

The package stays free of MuJoCo: it defines the protocol, and this adapter satisfies it. That split
is deliberate -- the probes are the product, the simulator is one way to run them.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from ik import solve_site_scipy


class MuJoCoContext:
    """Drive a scene and read it back, so the probes can measure it.

    `goto` and `object_pose` are both in the scene's world frame -- which is what makes the
    conventions in `docs/identification.md` checkable rather than rhetorical.
    """

    def __init__(
        self,
        scene: str | Path,
        *,
        tool_site: str,
        joints: list[str],
        wrist_camera: str,
        external_cameras: list[str],
        object_body: str = "cube",
        jaw_actuators: tuple[str, str] | None = None,
        jaw_joint: str | None = None,
        jaw_open: float = 0.0,
        jaw_closed: float = 0.0115,
    ) -> None:
        import mujoco

        self._mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.tool_site = tool_site
        self.joints = joints
        self.wrist_camera = wrist_camera
        self.external_cameras = external_cameras
        self.object_body = object_body
        self.jaw_actuators = jaw_actuators
        self.jaw_joint = jaw_joint
        self.jaw_open = jaw_open
        self.jaw_closed = jaw_closed
        self.name = Path(scene).stem
        self._renderer = None
        self._home = self.data.qpos.copy()

    # -- ProbeContext -----------------------------------------------------
    def goto(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        solve_site_scipy(
            self.model, self.data, self.tool_site, np.array([x, y, z], float), self.joints
        )
        # write the solved pose into the actuators before stepping, or they pull the arm home
        self._sync_ctrl()
        self._settle()
        return self.tool_pose()

    def jaw(self, fraction: float) -> float:
        if not self.jaw_actuators:
            return 0.0
        value = self.jaw_open + fraction * (self.jaw_closed - self.jaw_open)
        for name in self.jaw_actuators:
            act = self._mj.mj_name2id(self.model, self._mj.mjtObj.mjOBJ_ACTUATOR, name)
            if act >= 0:
                self.data.ctrl[act] = value
        self._settle(0.6)
        joint = self._mj.mj_name2id(self.model, self._mj.mjtObj.mjOBJ_JOINT, self.jaw_joint or "")
        if joint < 0:
            return 0.0
        return float(self.data.qpos[self.model.jnt_qposadr[joint]])

    def look_point(self) -> tuple[float, float]:
        cam = self._mj.mj_name2id(self.model, self._mj.mjtObj.mjOBJ_CAMERA, self.wrist_camera)
        if cam < 0:
            raise RuntimeError(f"scene has no camera {self.wrist_camera!r}")
        pos = self.data.cam_xpos[cam].copy()
        axis = -self.data.cam_xmat[cam].reshape(3, 3)[:, 2]
        if axis[2] >= -1e-6:
            raise RuntimeError(f"{self.wrist_camera} is not looking at the table here")
        hit = pos + (-pos[2] / axis[2]) * axis
        return float(hit[0]), float(hit[1])

    def tool_pose(self) -> tuple[float, float, float]:
        site = self._mj.mj_name2id(self.model, self._mj.mjtObj.mjOBJ_SITE, self.tool_site)
        return (
            float(self.data.site_xpos[site][0]),
            float(self.data.site_xpos[site][1]),
            float(self.data.site_xpos[site][2]),
        )

    def object_pose(self) -> tuple[float, float, float]:
        body = self._mj.mj_name2id(self.model, self._mj.mjtObj.mjOBJ_BODY, self.object_body)
        return (
            float(self.data.xpos[body][0]),
            float(self.data.xpos[body][1]),
            float(self.data.xpos[body][2]),
        )

    def render(self, camera: str) -> np.ndarray | None:
        cam = self._mj.mj_name2id(self.model, self._mj.mjtObj.mjOBJ_CAMERA, camera)
        if cam < 0:
            return None
        if self._renderer is None:
            self._renderer = self._mj.Renderer(self.model, height=320, width=420)
        self._renderer.update_scene(self.data, camera=camera)
        return np.asarray(self._renderer.render())

    def camera_names(self) -> list[str]:
        return [self.wrist_camera, *self.external_cameras]

    def reset(self) -> None:
        self.data.qpos[:] = self._home
        self._mj.mj_forward(self.model, self.data)

    # -- internals --------------------------------------------------------
    def _sync_ctrl(self) -> None:
        """Hold the solved joint positions with the position actuators."""
        # find the actuator by the joint it drives, not by guessing its name: scenes in this
        # repository call them a1, act_joint1 and a_j1 in different places
        for act in range(self.model.nu):
            joint = int(self.model.actuator_trnid[act][0])
            if joint < 0:
                continue
            name = self._mj.mj_id2name(self.model, self._mj.mjtObj.mjOBJ_JOINT, joint)
            if name in self.joints:
                self.data.ctrl[act] = float(self.data.qpos[self.model.jnt_qposadr[joint]])

    def _settle(self, seconds: float = 0.35) -> None:
        for _ in range(max(1, int(seconds / self.model.opt.timestep))):
            self._mj.mj_step(self.model, self.data)
        self._mj.mj_forward(self.model, self.data)
