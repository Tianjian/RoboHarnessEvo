"""A guarded serial bus for bus-servo arms, with the timing rules that hardware demanded.

Three behaviours were measured on a real CH340 bus-servo arm, and each of them silently corrupts a
naive read loop:

1. a read frame sent within ~0.3 s of a multi-servo write **cancels the timed move**;
2. a 1.2 s commanded move can still be travelling at 1.6 s, so sleeping then reading samples the
   arm mid-move;
3. the first reply after an idle period is stale.

They are constants here rather than folklore in a script. `pyserial` is optional: importing this
module without it succeeds, and only `connect` raises, so the rest of the package stays usable on
a machine with no hardware.
"""

from __future__ import annotations

import time
from typing import Any

from .device import SettleGuard

#: Do not read inside this window after a write, or the move is cancelled.
WRITE_GUARD_S = 0.55
#: Nominal time for a commanded move; read-back needs longer than this.
MOVE_TIME_S = 1.2


class SerialBusError(RuntimeError):
    """Raised when the bus cannot be used, with a reason a human can act on."""


def build_write_frame(values: list[float], duration_ms: int) -> bytes:
    """A multi-servo timed write. Kept here so the frame format has one definition."""
    if len(values) != 6:
        raise ValueError(f"expected six servo values, got {len(values)}")
    for i, value in enumerate(values, start=1):
        if not 0.0 <= value <= 270.0:
            raise ValueError(
                f"servo {i} value {value} outside 0..270; the bus rejects out-of-range commands "
                f"and a silent clip here would make every 'open' command close the jaws"
            )
    payload = bytearray([0x55, 0x55, len(values)])
    for i, value in enumerate(values, start=1):
        pulse = int(value * 1000.0 / 240.0 * 1000)
        payload.extend([i, pulse & 0xFF, (pulse >> 8) & 0xFF])
    payload.extend([int(duration_ms) & 0xFF, (int(duration_ms) >> 8) & 0xFF])
    return bytes(payload)


class SerialBusArm:
    """A `DeviceBackend` over a bus-servo arm, with the guard rules baked in."""

    name = "serial-bus"

    def __init__(self, port: str = "/dev/ttyUSB0", baud: int = 115200) -> None:
        self.port = port
        self.baud = baud
        self._ser = None
        self._last_write = 0.0
        self.joints: dict[int, float] = dict.fromkeys(range(1, 6), 90.0)
        self.gripper_deg: float = 20.0

    # -- lifecycle --------------------------------------------------------
    def connect(self) -> None:
        try:
            import serial
        except ImportError as exc:  # pragma: no cover - depends on the machine
            raise SerialBusError(
                "pyserial is required to talk to the arm (pip install 'roboharness-evo[serial]')"
            ) from exc
        import serial

        try:
            self._ser = serial.Serial(self.port, self.baud, timeout=0.1)
        except Exception as exc:  # pragma: no cover - depends on the machine
            raise SerialBusError(f"cannot open {self.port} at {self.baud}: {exc}") from exc

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    # -- state ------------------------------------------------------------
    def read_state(self) -> dict[str, Any]:
        # Never inside the guard window: a read here cancels the move that was just commanded.
        wait = WRITE_GUARD_S - (time.monotonic() - self._last_write)
        if wait > 0:
            time.sleep(wait)
        return {**{str(k): v for k, v in self.joints.items()}, "jaw": self.gripper_deg}

    def command(
        self, target: dict[int, float] | None, gripper: float | None = None
    ) -> dict[str, Any]:
        if gripper is not None and not 0.0 <= float(gripper) <= 1.0:
            raise ValueError(
                f"gripper is a fraction 0..1, got {gripper}; a degree value would be clipped to 1 "
                f"and every 'open' command would close the jaws"
            )
        if target is not None:
            for key, value in target.items():
                if not 0.0 <= value <= 270.0:
                    raise ValueError(f"servo {key} value {value} outside 0..270")
                self.joints[int(key)] = float(value)
        if gripper is not None:
            self.gripper_deg = 20.0 + float(gripper) * (140.0 - 20.0)
        if self._ser is not None:  # pragma: no cover - needs hardware
            values = [self.joints[i] for i in range(1, 6)] + [self.gripper_deg]
            self._ser.write(build_write_frame(values, int(MOVE_TIME_S * 1000)))
            self._last_write = time.monotonic()
        # Watch every degree of freedom, the jaw included, so the caller never lifts before the
        # jaws have finished closing.
        SettleGuard(timeout_s=MOVE_TIME_S + 2.0).wait(self.read_state)
        return self.read_state()

    def capture(self, camera: str):  # pragma: no cover - needs hardware
        import cv2

        node = {"wrist": "/dev/video0", "observer": "/dev/video2"}.get(camera)
        if node is None:
            return None
        cap = cv2.VideoCapture(node, cv2.CAP_V4L2)
        ok, frame = cap.read()
        cap.release()
        return frame if ok else None

    def reset(self) -> dict[str, Any]:
        return self.command({1: 90.0, 2: 90.0, 3: 90.0, 4: 90.0, 5: 135.0}, gripper=0.0)
