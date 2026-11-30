"""The hardware probe: the same probes, a different context.

This file is **not executed in this repository, and must not be run casually.** The DOFBOT is
connected and powered; a reach probe deliberately drives the tool until it fails to arrive, which is
exactly the trajectory where a real arm stalls, binds or hits something. The script exists to show
the interface, not to be run.

What it demonstrates: the probes in `body/probe.py` are body-agnostic. `ProbeContext` is eight
methods, and a hardware context implements them over `SerialRobot` plus the observer camera. Not a
line of the probe code changes:

    ProbeContext                          MuJoCo (examples/common)     hardware (this file)
    goto(x, y, z) -> arrived              IK + settle                  IK + servo_command + read-back
    jaw(fraction) -> reading              actuator                     servo 6, 20..140 degrees
    look_point() -> (x, y)                camera axis on the table     FK + the profile's camera pose
    tool_pose() -> (x, y, z)              site                         FK
    object_pose() -> (x, y, z)            body                         OBSERVER camera + back-projection
    render(camera) -> frame               renderer                     observer stream
    camera_names()                        scene cameras                wrist + observer nodes
    reset()                               reset qpos                   go_park

The last row is the argument of `docs/identification.md` made operational: on hardware there is no
body-mounted way to answer `object_pose`, so the context answers it from the external camera. The
type does not offer a shortcut.

Safety, in the order it applies:

1. No flag, no motion. Without `--yes` the script prints the plan it would run and exits 0.
2. The plan is bounded: a named set of poses, a maximum radius, a maximum number of moves.
3. Every move is preceded by a printed intent and followed by a read-back that must agree; the first
   disagreement aborts, because on this class of arm a move that did not arrive is information.
4. Each probe is selected explicitly (`--probe reach`), never all at once.
5. `object_pose` requires the observer frame. Without it the visibility probe cannot be assessed and
   the script says so rather than substituting the wrist camera.

    python tools/probe_hardware.py                 # prints the plan, touches nothing
    python tools/probe_hardware.py --probe reach   # still prints the plan
    python tools/probe_hardware.py --probe reach --yes   # actually moves the arm
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

PROFILE = ROOT / "examples" / "dofbot_se" / "body_profile.json"
OBSERVER = ROOT / "examples" / "dofbot_se" / "observer_extrinsics.json"

#: Bounds, so a probe cannot wander. These are deliberately smaller than the joint limits.
MAX_RADIUS_M = 0.19
MAX_POSES = 24
MAX_JAW_STEPS = 6
#: Where the arm must be before a probe is allowed to start.
PARK_TOLERANCE_DEG = 6.0


@dataclass(frozen=True)
class PlanStep:
    """One motion the probe would make, with what it expects to learn from it."""

    kind: str
    target: str
    intent: str


@dataclass
class Plan:
    """Everything a probe would do, in order, before it does any of it."""

    probe: str
    steps: list[PlanStep] = field(default_factory=list)

    def describe(self) -> str:
        lines = [f"plan for probe {self.probe!r} ({len(self.steps)} steps)"]
        for index, step in enumerate(self.steps, start=1):
            lines.append(f"  {index:2d}. [{step.kind:8s}] {step.target:22s} {step.intent}")
        return "\n".join(lines)


def plan_reach(profile, *, radii=(0.08, 0.12, 0.16, 0.19), heights=(0.010, 0.065)) -> Plan:
    """Walk outward at each height until arrival stops agreeing with the command."""
    plan = Plan("reach")
    for height in heights:
        for radius in radii:
            if radius > MAX_RADIUS_M:
                continue
            plan.steps.append(
                PlanStep(
                    "move",
                    f"tool -> r={radius * 1000:.0f} z={height * 1000:.0f}",
                    "arrival within 6 mm counts as reachable at this radius",
                )
            )
    return plan


def plan_look_offset() -> Plan:
    """One pose; the optical axis is cast onto the table from the read-back, not assumed."""
    return Plan(
        "look_offset",
        [
            PlanStep(
                "move",
                "tool -> (0, 90, 30) mm",
                "project the wrist axis to the table and subtract the tool position",
            )
        ],
    )


def plan_gripper() -> Plan:
    """Open and close on nothing: this is the free-close reference every later close is judged by."""
    plan = Plan("gripper")
    for fraction in np.linspace(0.0, 1.0, MAX_JAW_STEPS):
        plan.steps.append(
            PlanStep(
                "jaw",
                f"grip -> {fraction:.2f}",
                "read servo 6 back; the range it sweeps is the travel this body has",
            )
        )
    return plan


def plan_visibility() -> Plan:
    """One pose, no motion beyond it: the judgement is over frames, not over joints."""
    return Plan(
        "visibility",
        [
            PlanStep(
                "look",
                "tool -> (0, 140, 30) mm",
                "capture the observer frame; the wrist frame is captured too but cannot see the cube here",
            )
        ],
    )


PLANNERS = {
    "reach": plan_reach,
    "look_offset": plan_look_offset,
    "gripper": plan_gripper,
    "visibility": plan_visibility,
}


class HardwareContext:
    """A `ProbeContext` over the arm and the observer camera.

    Constructing one does **not** open the bus: every hardware import is lazy and every method is
    called only after the safety gate has passed. That is deliberate -- importing this module, or
    building a plan, must never be able to move the arm.
    """

    def __init__(self, *, profile_path: Path = PROFILE, observer_path: Path = OBSERVER) -> None:
        from roboharness_evo.body.profile import load

        self.profile = load(profile_path)
        self.observer = observer_path
        self.name = self.profile.id
        self._io = None
        self._observer_frame = None

    # -- the gate ---------------------------------------------------------
    def open(self) -> None:
        """Connect, and refuse to continue unless the arm is parked and the observer is live."""
        import json
        import sys as _sys

        grasp_src = Path("/home/toby/Desktop/dofbot-grasp/src")
        if grasp_src.exists():
            _sys.path.insert(0, str(grasp_src))
        from dofbot_grasp.hardware import SerialRobot

        self._io = SerialRobot()
        park = {1: 90.0, 2: 90.0, 3: 90.0, 4: 90.0, 5: 135.0}
        pose = self._io.read_joints()
        worst = max(abs(pose[j] - park[j]) for j in park)
        if worst > PARK_TOLERANCE_DEG:
            raise SystemExit(
                f"arm is not parked (worst joint {worst:.1f} deg from park). Park it before probing: "
                f"a probe assumes a known starting pose, and every reach measurement depends on it"
            )
        if not Path(self.observer).exists():
            raise SystemExit(
                f"no observer extrinsics at {self.observer}. object_pose comes from the external "
                f"camera, so without it this context cannot satisfy the probe protocol"
            )
        json.loads(Path(self.observer).read_text())

    # -- ProbeContext -----------------------------------------------------
    def goto(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        from dofbot_grasp import controller as C

        if math.hypot(x, y) > MAX_RADIUS_M:
            raise ValueError(f"({x:.3f}, {y:.3f}) is outside the probe's radius bound")
        ok = C._point_reachable(self._io, x, y, z)
        if not ok:
            # not a failure: an unreachable point is the measurement
            return (float("nan"), float("nan"), float("nan"))
        C._ik_to_tip(self._io, x, y, z)
        return self.tool_pose()

    def jaw(self, fraction: float) -> float:
        self._io.command(None, gripper=float(fraction))
        reading = self._io.read_gripper()
        return float(reading) if reading is not None else float("nan")

    def look_point(self) -> tuple[float, float]:
        from dofbot_grasp.controller import camera_pose

        position, rotation = camera_pose(self._io.read_joints())
        axis = rotation[:, 2]  # the optical axis in the base frame
        if axis[2] >= -1e-6:
            raise RuntimeError("the wrist camera is not looking at the table from here")
        hit = np.asarray(position) + (-float(position[2]) / float(axis[2])) * np.asarray(axis)
        return float(hit[0]), float(hit[1])

    def tool_pose(self) -> tuple[float, float, float]:
        from dofbot_grasp.controller import tip_and_axis

        tip, _ = tip_and_axis(self._io.read_joints())
        return float(tip[0]), float(tip[1]), float(tip[2])

    def object_pose(self) -> tuple[float, float, float]:
        """Where the cube is, from the observer.

        This is the method a body cannot implement for itself: it needs a frame that contains the
        object. The observer's extrinsics turn a pixel back into a base-frame point on the table.
        """
        if not Path(self.observer).exists():
            raise RuntimeError(
                "object_pose needs the external camera. A body-mounted view cannot answer it, which "
                "is the reason this protocol has the method at all"
            )
        frame = self.render("observer")
        if frame is None:
            raise RuntimeError("no observer frame")
        # the detection is the vision agent's job; here the pixel would come from it
        raise NotImplementedError(
            "the observer pipeline (detect the cube, back-project through the extrinsics) is the "
            "one piece with no previous implementation to reuse. See docs/identification.md §7"
        )

    def render(self, camera: str) -> np.ndarray | None:
        if camera != "observer":
            # the wrist frame is available through the controller; the observer needs its own node
            return None
        import cv2

        cap = cv2.VideoCapture(2)  # the observer's device index in the cell
        ok, frame = cap.read()
        cap.release()
        return frame if ok else None

    def camera_names(self) -> list[str]:
        return ["wrist_cam", "observer"]

    def reset(self) -> None:
        from dofbot_grasp.controller import go_park

        go_park(self._io)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument(
        "--probe",
        choices=sorted(PLANNERS),
        default=None,
        help="which probe's plan to print; omit to list them all",
    )
    ap.add_argument(
        "--yes", action="store_true", help="actually move the arm. Without it nothing is touched"
    )
    args = ap.parse_args(argv)

    from roboharness_evo.body.profile import load

    profile = load(PROFILE)
    probes = [args.probe] if args.probe else sorted(PLANNERS)
    for name in probes:
        planner = PLANNERS[name]
        plan = planner(profile) if name == "reach" else planner()
        print(plan.describe())
        print()

    if not args.probe:
        print("nothing was touched. pass --probe NAME to see one plan in detail.")
        return 0
    if not args.yes:
        print("dry run: no motion. Re-run with --yes to execute this plan on the arm.")
        print(
            "before you do: the probe drives the tool until it fails to arrive, and it is bounded "
            f"at {MAX_RADIUS_M * 1000:.0f} mm for that reason."
        )
        return 0

    context = HardwareContext()
    context.open()
    from roboharness_evo.body.probe import (
        GripperProbe,
        LookOffsetProbe,
        ReachProbe,
        VisibilityProbe,
        run_probes,
    )

    chosen = {
        "reach": ReachProbe(),
        "look_offset": LookOffsetProbe(),
        "gripper": GripperProbe(),
        "visibility": VisibilityProbe(),
    }[args.probe]
    report = run_probes(context, [chosen])
    print(report.describe())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
