"""The hardware probe's plan and its refusal, tested without a bus.

Nothing here opens a serial port or imports the arm's driver: the module keeps every hardware
import inside a method, and these tests exercise only the planning and the no-motion path. The
machine is connected and powered, so "does not touch it" is asserted, not assumed.
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import probe_hardware  # noqa: E402


@pytest.mark.parametrize("name", sorted(probe_hardware.PLANNERS))
def test_every_probe_has_a_bounded_plan(name):
    planner = probe_hardware.PLANNERS[name]
    plan = planner(None) if name == "reach" else planner()
    assert plan.steps, f"{name} has no steps"
    assert len(plan.steps) <= probe_hardware.MAX_POSES
    assert plan.probe == name


def test_the_reach_plan_stays_inside_the_radius_bound():
    plan = probe_hardware.plan_reach(None, radii=(0.05, 0.12, 0.19, 0.40))
    radii = []
    for step in plan.steps:
        radius = float(step.target.split("r=")[1].split()[0])
        radii.append(radius)
    assert max(radii) <= probe_hardware.MAX_RADIUS_M * 1000


def test_without_yes_no_context_is_ever_constructed(monkeypatch):
    """The refusal path must not even build a context, let alone open one."""

    def explode(*_args, **_kwargs):
        raise AssertionError("a hardware context was constructed on the no-motion path")

    monkeypatch.setattr(probe_hardware, "HardwareContext", explode)
    assert probe_hardware.main(["--probe", "reach"]) == 0
    assert probe_hardware.main(["--probe", "gripper"]) == 0


def test_listing_every_plan_touches_nothing(monkeypatch):
    monkeypatch.setattr(probe_hardware, "HardwareContext",
                        lambda *a, **k: (_ for _ in ()).throw(AssertionError("built")))
    assert probe_hardware.main([]) == 0


def test_importing_the_script_does_not_import_the_arm_driver():
    """A module that pulls in the driver at import time could connect on mere import."""
    code = (
        "import sys; sys.path.insert(0, 'tools'); sys.path.insert(0, 'src');"
        "import probe_hardware;"
        "print('dofbot_grasp' in sys.modules, 'serial' in sys.modules)"
    )
    out = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True,
                         check=True).stdout.strip()
    assert out == "False False", out


def test_the_plan_names_what_it_expects_to_learn():
    """A motion without an expected reading is not a probe, it is a gesture."""
    for name, planner in probe_hardware.PLANNERS.items():
        plan = planner(None) if name == "reach" else planner()
        for step in plan.steps:
            assert step.intent.strip(), f"{name}/{step.target} has no stated intent"
