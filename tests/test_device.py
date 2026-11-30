import pytest

from roboharness_evo.backends.device import DeviceBackend, SettleGuard
from roboharness_evo.backends.serial_bus import build_write_frame
from roboharness_evo.backends.sim import PlanarArm


def test_the_sim_backend_satisfies_the_device_protocol():
    assert isinstance(PlanarArm(), DeviceBackend)


def test_gripper_is_a_fraction_and_refuses_degrees():
    arm = PlanarArm()
    with pytest.raises(ValueError) as excinfo:
        arm.command(None, gripper=20.0)
    assert "fraction" in str(excinfo.value)


def test_a_blocked_jaw_stops_short():
    arm = PlanarArm(payload_blocked_at_m=0.0040)
    state = arm.command(None, gripper=1.0)
    assert state["jaw"] == pytest.approx(0.0040)


def test_settle_guard_returns_once_the_state_stops():
    values = iter([0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    guard = SettleGuard(quiet_samples=3, tolerance=1e-6, timeout_s=0.5)
    state = guard.wait(lambda: {"1": next(values, 1.0)})
    assert state["1"] == 1.0


def test_the_write_frame_refuses_out_of_range_servos():
    with pytest.raises(ValueError) as excinfo:
        build_write_frame([90.0, 90.0, -5.0, 90.0, 135.0, 20.0], 1200)
    assert "outside 0..270" in str(excinfo.value)
