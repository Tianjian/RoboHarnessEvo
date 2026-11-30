"""A minimal planar arm, for exercising the capability layer without hardware.

It is deliberately crude: the point of this package is the contract around the body, not the
fidelity of a simulator. A crude body that reports honest numbers is enough to show that a
capability check refuses plans that would fail, and accepts the ones that would not.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from .device import SettleGuard


@dataclass
class PlanarArm:
    """Two-link planar arm above a table, with a jaw that can be blocked by a payload."""

    name: str = "planar-sim"
    link1_m: float = 0.120
    link2_m: float = 0.080
    joint_step_deg: float = 1.0
    payload_blocked_at_m: float = 0.0040
    joints_deg: list[float] = field(default_factory=lambda: [90.0, 90.0])
    jaw_m: float = 0.0000
    connected: bool = False

    def connect(self) -> None:
        self.connected = True

    def close(self) -> None:
        self.connected = False

    def read_state(self) -> dict[str, Any]:
        return {"1": self.joints_deg[0], "2": self.joints_deg[1], "jaw": self.jaw_m}

    def forward(self, joints_deg: list[float] | None = None) -> tuple[float, float]:
        q1, q2 = joints_deg or self.joints_deg
        a1, a2 = self.link1_m, self.link2_m
        x = a1 * math.cos(math.radians(q1)) + a2 * math.cos(math.radians(q1 + q2 - 90.0))
        y = a1 * math.sin(math.radians(q1)) + a2 * math.sin(math.radians(q1 + q2 - 90.0))
        return x, y

    def command(
        self, target: dict[int, float] | None, gripper: float | None = None
    ) -> dict[str, Any]:
        if target is not None:
            self.joints_deg = [float(target[k]) for k in sorted(target)]
        if gripper is not None:
            if not 0.0 <= float(gripper) <= 1.0:
                raise ValueError(
                    f"gripper is a fraction 0..1, got {gripper}; a degree value here would be "
                    f"silently clipped and every 'open' command would close the jaws"
                )
            # The jaw travels towards closed; a payload below the block threshold stops it short.
            commanded = float(gripper) * 0.0113
            self.jaw_m = (
                min(commanded, self.payload_blocked_at_m)
                if self.payload_blocked_at_m
                else commanded
            )
        SettleGuard().wait(self.read_state)
        return self.read_state()

    def capture(self, camera: str) -> np.ndarray | None:
        return None

    def reset(self) -> dict[str, Any]:
        self.joints_deg = [90.0, 90.0]
        self.jaw_m = 0.0
        return self.read_state()
