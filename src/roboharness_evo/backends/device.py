"""The device interface a real arm can implement.

The original harness had one backend protocol, and it was shaped like a simulator: ``step``,
``save_state``, ``restore_state``. A physical arm cannot implement ``restore_state``, which is
why "run this on hardware" was not expressible rather than merely unimplemented.

This protocol is what both a simulator and an arm can honour. Anything a simulator can do that an
arm cannot lives behind the `SimulatorExtras` protocol, so a caller that needs it has to say so.
"""

from __future__ import annotations

import time
from typing import Any, Protocol, runtime_checkable

import numpy as np


@runtime_checkable
class DeviceBackend(Protocol):
    """What every backend can do, simulator or not."""

    name: str

    def connect(self) -> None: ...

    def close(self) -> None: ...

    def read_state(self) -> dict[str, Any]:
        """Current joint positions, in whatever units the profile declares."""

    def command(
        self, target: dict[int, float] | None, gripper: float | None = None
    ) -> dict[str, Any]:
        """Move, then return the settled state. Must not return before the move has settled."""

    def capture(self, camera: str) -> np.ndarray | None: ...

    def reset(self) -> dict[str, Any]: ...


@runtime_checkable
class SimulatorExtras(Protocol):
    """Only a simulator can do these; callers must opt in explicitly."""

    def save_state(self) -> dict[str, Any]: ...

    def restore_state(self, state: dict[str, Any]) -> None: ...

    def step(self, action: Any) -> dict[str, Any]: ...


class SettleGuard:
    """Wait for a body to actually stop, instead of sleeping a fixed time.

    Both halves of this came from hardware: a fixed sleep read the arm mid-move, and a settle
    test that watched only the arm joints returned while the gripper was still closing, so the
    lift began before the jaws had gripped anything. Watching every degree of freedom, and
    requiring several consecutive quiet samples, fixes both.
    """

    def __init__(
        self, *, quiet_samples: int = 5, tolerance: float = 1e-3, timeout_s: float = 5.0
    ) -> None:
        self.quiet_samples = quiet_samples
        self.tolerance = tolerance
        self.timeout_s = timeout_s

    def wait(self, read_state, watch: list[str] | None = None) -> dict[str, Any]:
        deadline = time.monotonic() + self.timeout_s
        previous = None
        quiet = 0
        state: dict[str, Any] = {}
        while time.monotonic() < deadline:
            state = read_state()
            values = [float(v) for k, v in state.items() if watch is None or k in watch]
            current = np.asarray(values, float)
            if previous is not None and current.size and previous.size == current.size:
                if float(np.abs(current - previous).max()) < self.tolerance:
                    quiet += 1
                    if quiet >= self.quiet_samples:
                        return state
                else:
                    quiet = 0
            previous = current
            time.sleep(0.02)
        return state
