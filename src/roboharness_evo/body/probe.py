"""Identification, as executable measurements rather than a person reading numbers off a rig.

Every field a profile needs was, in the hardware session, obtained by hand: drive the arm somewhere,
look at a picture, write down a number. This module makes each of those a probe -- a small program
with a declared input, a measurement and a recorded evidence trail -- so re-measuring a body is
running the probes rather than repeating the session.

The interface is the argument. `ProbeContext` requires the position of the *object* and the position
of the *tool* in the same frame. A body cannot supply that about itself: an arm can say where its
tool is, but "where the cube is relative to the tool" is a relation that needs a third-person view
containing both. See `docs/identification.md`.

    ctx = MuJoCoContext(scene="...", tool="tcp", joints=[...])
    profile, report = run_probes(ctx, [ReachProbe(), LookOffsetProbe(), GripperProbe(),
                                       VisibilityProbe()])
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Protocol, runtime_checkable

import numpy as np

from .profile import ActuatorSpec, BodyProfile, CameraProfile, ReachSample, SensorSpec

# ---------------------------------------------------------------------------
# Who does the looking
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Judgment:
    """An answer about a frame, with the reason a reviewer can audit."""

    answer: bool
    reason: str
    confidence: float = 1.0


@dataclass(frozen=True)
class Detection:
    """An object found (or not) in a frame.

    `pending` distinguishes "looked and it is not there" from "nobody has looked yet". Collapsing
    those is the same mistake as a gate that reports a missing metric as a pass.
    """

    present: bool
    centre_px: tuple[float, float] | None = None
    area_fraction: float = 0.0
    reason: str = ""
    pending: bool = False


class VisionAgent(Protocol):
    """The looking half of identification.

    The probes gather frames and numbers; whether a frame *shows* the object, and whether a stage
    *worked*, is a judgement over the image. That judgement is the agent's, and the type is here so
    the judgement and the reason it gave are recorded rather than assumed.

    A pixel statistic is also an implementation of this protocol -- and it is a much weaker one: it
    can say "something bright is in the middle", not "the jaws are holding the cube". The interface
    exists so the two are distinguishable in a report.
    """

    name: str

    def find(self, image: np.ndarray, target: str) -> Detection:
        """Locate `target` in the frame, with a reason."""

    def judge(self, image: np.ndarray, question: str) -> Judgment:
        """Answer a yes/no question about the frame, with a reason."""


@runtime_checkable
class ProbeContext(Protocol):
    """What a probe may ask of a body. Note what is *not* here: nothing about the body alone.

    `goto` returns where the tool actually arrived, and `object_pose` returns where the object is,
    both in one world frame. A context that cannot answer the second is not a context this module
    accepts -- and that is the point of the type.
    """

    name: str

    def goto(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        """Command the tool to a point and return the position it actually reached."""

    def jaw(self, fraction: float) -> float:
        """Command the jaws and return their travel. `fraction` 0 = open, 1 = shut."""

    def look_point(self) -> tuple[float, float]:
        """Where the wrist camera's optical axis meets the table, in world coordinates."""

    def tool_pose(self) -> tuple[float, float, float]:
        """Where the tool centre actually is, in world coordinates."""

    def object_pose(self) -> tuple[float, float, float]:
        """Where the manipulated object is. Requires a frame containing the body **and** the object."""

    def render(self, camera: str) -> np.ndarray | None:
        """One frame from a named camera, or None if that camera does not exist."""

    def camera_names(self) -> list[str]:
        """Which views this context can offer -- body-mounted and external alike."""

    def reset(self) -> None:
        """Return to the start pose."""


@dataclass(frozen=True)
class ProbeResult:
    """One measurement: the value, how it was obtained, and what went into it."""

    field_name: str
    value: object
    evidence: dict[str, object] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)

    def describe(self) -> str:
        return f"{self.field_name}: {self.value!r}"


class Probe(Protocol):
    """One measurement program."""

    name: str

    def run(self, ctx: ProbeContext) -> ProbeResult: ...


# ---------------------------------------------------------------------------
# Reach: push the tool outward until it stops arriving
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ReachProbe:
    """Measure the reachable radius at each height by walking outward until arrival fails.

    "Failed" is not a property of the arm; it is the distance between the commanded point and the
    point the tool actually reached. That comparison needs both, which is why this is a probe and
    not an introspection.
    """

    heights_m: tuple[float, ...] = (0.010, 0.035, 0.065, 0.100)
    radii_m: tuple[float, ...] = tuple(0.06 + 0.01 * i for i in range(0, 22))
    #: Must be smaller than the grid step, or "did not move" still counts as arriving at the next
    #: radius -- the measurement would then report the grid, not the arm.
    tolerance_m: float = 0.006
    bearing_deg: float = 90.0
    name: str = "reach"

    def run(self, ctx: ProbeContext) -> ProbeResult:
        samples: list[ReachSample] = []
        evidence: dict[str, object] = {}
        notes: list[str] = []
        for height in self.heights_m:
            successes: list[float] = []
            for radius in self.radii_m:
                x = radius * math.cos(math.radians(self.bearing_deg))
                y = radius * math.sin(math.radians(self.bearing_deg))
                got = np.array(ctx.goto(x, y, height))
                error = float(np.linalg.norm(got - np.array([x, y, height])))
                if error <= self.tolerance_m:
                    successes.append(radius)
            # the outermost radius the tool actually reached, not "the first one that worked":
            # an arm can have an inner limit as well, and stopping at the first failure reported
            # every body as unable to reach anything
            reached = max(successes) if successes else 0.0
            samples.append(ReachSample(height_m=height, max_radius_m=reached, measured=True))
            evidence[f"reached_at_{height * 1000:.0f}mm"] = reached
            if successes:
                notes.append(
                    f"at {height * 1000:.0f} mm the tool arrived from "
                    f"{min(successes) * 1000:.0f} to {reached * 1000:.0f} mm"
                )
            else:
                notes.append(
                    f"at {height * 1000:.0f} mm nothing in {self.radii_m[0] * 1000:.0f}-"
                    f"{self.radii_m[-1] * 1000:.0f} mm was reached; the sweep may miss this "
                    f"workspace"
                )
        return ProbeResult("reach_samples", samples, evidence, notes)


# ---------------------------------------------------------------------------
# Camera: where the optical axis lands, in the same frame the tool is in
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class LookOffsetProbe:
    """Measure where the wrist camera looks, relative to the tool.

    A camera cannot measure its own mount offset: it reports an image, and the offset is between
    two things that image does not contain -- the lens and the tool. The probe drives the tool to a
    known point and asks for the axis landing in the same world frame.
    """

    at_xy_m: tuple[float, float] = (0.0, 0.09)
    at_z_m: float = 0.030
    name: str = "look_offset"

    def run(self, ctx: ProbeContext) -> ProbeResult:
        ctx.goto(self.at_xy_m[0], self.at_xy_m[1], self.at_z_m)
        tool = np.array(ctx.tool_pose())
        look = np.array(ctx.look_point())
        offset = look[:2] - tool[:2]
        return ProbeResult(
            "cameras[].look_offset_xy_m",
            (float(offset[0]), float(offset[1])),
            {"tool": tuple(tool.round(4)), "look_point": tuple(look.round(4))},
            [f"the axis lands {1000 * float(np.linalg.norm(offset)):.0f} mm from the tool"],
        )


# ---------------------------------------------------------------------------
# Gripper: travel, and whether the fingers change length as they close
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class GripperProbe:
    """Measure jaw travel, and the finger-length change that a parallel linkage causes.

    The linkage is why the hardware needed a 20 mm grasp-height bias, and it cannot be seen from a
    camera beside the jaws: the camera watches the object, the fingers are behind it.
    """

    at_z_m: float = 0.060
    name: str = "gripper"

    def run(self, ctx: ProbeContext) -> ProbeResult:
        ctx.goto(0.0, 0.09, self.at_z_m)
        open_reading = ctx.jaw(0.0)
        closed_reading = ctx.jaw(1.0)
        travel = abs(closed_reading - open_reading)
        return ProbeResult(
            "actuators.gripper",
            ActuatorSpec(
                name="gripper",
                unit="fraction",
                open_value=0.0,
                closed_value=1.0,
                travel_m=float(travel),
                linkage="parallel" if travel > 0 else "rigid",
            ),
            {"open": open_reading, "closed": closed_reading},
            [f"jaw travel {travel * 1000:.2f} on the context's own units"],
        )


# ---------------------------------------------------------------------------
# Visibility: can the body see the object where it has to be seen
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class VisibilityProbe:
    """Test whether each camera can see the object at the pose that matters.

    This is the probe behind `sensors.grasp_vision: observable=false`. It is measured, not asserted,
    and it reports the external views alongside the body-mounted one -- because "the wrist camera
    cannot see the cube here" only means something if something else can.
    """

    at_xy_m: tuple[float, float] = (0.0, 0.14)
    at_z_m: float = 0.030
    target: str = "the 30 mm cube on the table"
    vision: VisionAgent | None = None
    name: str = "visibility"

    def run(self, ctx: ProbeContext) -> ProbeResult:
        ctx.goto(self.at_xy_m[0], self.at_xy_m[1], self.at_z_m)
        obj = np.array(ctx.object_pose())
        seen: dict[str, bool] = {}
        pending: dict[str, bool] = {}
        reasons: dict[str, str] = {}
        for camera in ctx.camera_names():
            frame = ctx.render(camera)
            if frame is None or not frame.size:
                seen[camera] = False
                reasons[camera] = "no such camera"
            elif self.vision is not None:
                found = self.vision.find(frame, self.target)
                seen[camera] = found.present
                pending[camera] = found.pending
                reasons[camera] = found.reason
            else:
                # no agent: fall back to "is this frame empty", and say so in the evidence
                seen[camera] = bool(frame.std() > 2.0)
                reasons[camera] = "no vision agent supplied; judged by frame contrast only"
        body_views = [c for c in seen if "wrist" in c or "hand" in c]
        external_views = [c for c in seen if c not in body_views]
        awaiting = any(pending.get(c, False) for c in seen)
        wrist_sees = any(seen[c] for c in body_views) if body_views else False
        external_sees = any(seen[c] for c in external_views) if external_views else False

        spec = SensorSpec(
            name="grasp_vision",
            observable=wrist_sees,
            sufficient=wrist_sees,
            why=(
                "the body-mounted view sees the object at the grasp pose"
                if wrist_sees
                else "the body-mounted view does not see the object at the grasp pose"
            ),
        )
        notes = [
            f"{c}: {'sees' if v else 'does not see'} the object -- {reasons.get(c, '')}"
            for c, v in seen.items()
        ]
        if not wrist_sees and awaiting:
            notes.append("no verdict yet: the frames are recorded, nothing has looked at them")
        if not wrist_sees and external_sees:
            notes.append(
                "an external view does see it -- so the relation exists, and the body simply "
                "cannot observe it from where it must stand"
            )
        return ProbeResult(
            "sensors.grasp_vision",
            spec,
            {
                "object": tuple(obj.round(4)),
                "visible": seen,
                "pending": pending,
                "reasons": reasons,
                "agent": self.vision.name if self.vision else "none",
            },
            notes,
        )


# ---------------------------------------------------------------------------
# Running them
# ---------------------------------------------------------------------------


@dataclass
class ProbeReport:
    """Everything the probes found, plus what each one measured."""

    body_id: str
    results: list[ProbeResult] = field(default_factory=list)

    def describe(self) -> str:
        lines = [f"probes on {self.body_id}"]
        for result in self.results:
            lines.append(f"  {result.describe()}")
            for note in result.notes:
                lines.append(f"    - {note}")
        return "\n".join(lines)

    def to_profile(
        self,
        *,
        dof: int,
        description_source: str = "measured",
        cameras: list[CameraProfile] | None = None,
    ) -> BodyProfile:
        """Assemble the measured fields into a profile. Fields no probe covered stay unset."""
        fields: dict[str, object] = {}
        for result in self.results:
            if result.field_name == "reach_samples":
                fields["reach_samples"] = result.value
            elif result.field_name == "actuators.gripper":
                fields["actuators"] = {"gripper": result.value}
        sensors: dict[str, SensorSpec] = {}
        for result in self.results:
            if result.field_name.startswith("sensors.") and isinstance(result.value, SensorSpec):
                sensors[result.value.name] = result.value
        camera_list = list(cameras or [])
        for result in self.results:
            if (
                result.field_name.startswith("cameras[].look_offset")
                and isinstance(result.value, tuple)
                and camera_list
            ):
                first = camera_list[0]
                camera_list[0] = CameraProfile(
                    name=first.name,
                    fx=first.fx,
                    fy=first.fy,
                    cx=first.cx,
                    cy=first.cy,
                    fov_deg=first.fov_deg,
                    image_size=first.image_size,
                    look_offset_xy_m=(float(result.value[0]), float(result.value[1])),
                    mount_offset_m=first.mount_offset_m,
                    roll_deg=first.roll_deg,
                    extrinsics_measured=True,
                )
        return BodyProfile(
            id="",
            dof=dof,
            description_source=description_source,
            actuators=fields.get("actuators", {}),  # type: ignore[arg-type]
            sensors=sensors,
            reach_samples=fields.get("reach_samples", []),  # type: ignore[arg-type]
            cameras=camera_list,
        )


def run_probes(ctx: ProbeContext, probes: list[Probe]) -> ProbeReport:
    """Run every probe against one context and collect the evidence."""
    report = ProbeReport(body_id=ctx.name)
    for probe in probes:
        ctx.reset()
        report.results.append(probe.run(ctx))
    return report
