"""What the body actually is, as data.

Every field is measured on the robot, never copied from a datasheet, and the ones that matter
most are the ones a datasheet cannot give you: how far the real hardware is from the model, which
sensors can support which claims, and whether the gripper's fingers change length as they open.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class CameraProfile:
    """One camera, including where it actually points relative to the tool."""

    name: str
    fx: float
    fy: float
    cx: float
    cy: float
    fov_deg: float
    image_size: tuple[int, int]
    #: Where the optical axis meets the table, relative to the tool position, in base
    #: coordinates, for a vertical tool. Measured, not derived from the mount: it is the number
    #: the planner actually needs, and it converts the mount offset into the plane the plan is
    #: written on. A camera bolted 57 mm to the side looks 62 mm past the tool on this arm.
    look_offset_xy_m: tuple[float, float] = (0.0, 0.0)
    #: The physical mount offset, kept for reference and for anyone re-deriving the look offset.
    mount_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    #: Roll about the optical axis, for when the mount is upside down.
    roll_deg: float = 0.0
    #: True when the extrinsics were measured against a target rather than assumed from a model.
    extrinsics_measured: bool = False


@dataclass(frozen=True)
class ActuatorSpec:
    """Semantics of an actuator that the software must not guess.

    The gripper's units, its travel and its linkage behaviour between them accounted for more
    wasted runs than any other single thing: a fraction and a degree value were silently
    interchangeable, and the fingers are shorter while open than the model says.
    """

    name: str
    unit: str  # "servo_deg" | "fraction" | "rad"
    open_value: float
    closed_value: float
    travel_m: float = 0.0
    #: Parallel linkage: the fingers are short when open and lengthen towards closed.
    linkage: str = "rigid"  # "rigid" | "parallel"
    finger_shortens_when_open_m: float = 0.0


@dataclass(frozen=True)
class SensorSpec:
    """Whether a signal exists, and whether it can actually support a claim."""

    name: str
    observable: bool
    #: A signal can be observable and still not sufficient: a fingertip that rose does not prove
    #: the cube came with it.
    sufficient: bool = False
    why: str = ""


@dataclass(frozen=True)
class ReachSample:
    """One measured point of the reach envelope.

    A radius-versus-height curve is not enough: on this class of arm the pre-grasp point can be
    out of reach while the grasp below it is comfortably inside. The tool orientation is part of
    the sample for that reason.
    """

    height_m: float
    max_radius_m: float
    tool_orientation: str = "vertical"
    measured: bool = True


@dataclass(frozen=True)
class LocomotionSpec:
    """What a legged body can walk over, and for how long.

    Grasping asks about reach; walking asks about what it can step over, how far it goes on a
    charge, and whether its camera covers the path far enough ahead to react.
    """

    max_step_height_m: float
    max_slope_deg: float
    range_m: float
    speed_mps: float
    measured: bool = False


@dataclass(frozen=True)
class BodyProfile:
    """The identity of the robot, as measured."""

    id: str
    dof: int
    description_source: str = "measured"  # datasheet | measured | mixed
    #: Measured minus modelled, per part. The field the original harness had no place for:
    #: a plan that is correct in the model and wrong on the body fails here, visibly.
    description_error: dict[str, float] = field(default_factory=dict)
    repeatability_mm: float = 0.0
    static_error_deg: dict[str, float] = field(default_factory=dict)
    settle_s: float = 0.0
    actuators: dict[str, ActuatorSpec] = field(default_factory=dict)
    sensors: dict[str, SensorSpec] = field(default_factory=dict)
    reach_samples: list[ReachSample] = field(default_factory=list)
    cameras: list[CameraProfile] = field(default_factory=list)
    #: Present only on bodies that walk. A five-axis arm has nothing to say here.
    locomotion: LocomotionSpec | None = None

    # -- queries the planner needs ---------------------------------------
    def camera(self, name: str) -> CameraProfile:
        for cam in self.cameras:
            if cam.name == name:
                return cam
        raise KeyError(f"no camera {name!r}; have {[c.name for c in self.cameras]}")

    def reach_at(self, height_m: float, tool_orientation: str = "vertical") -> float | None:
        """Conservative maximum radius at a height, from the measured samples.

        Conservative means: interpolate between samples using the *nearer, smaller* sample, and
        take the smallest radius among samples within the height tolerance. Guessing optimistically
        here produces a plan that fails at run time, which is what this field exists to prevent.
        """
        samples = [
            s
            for s in self.reach_samples
            if s.tool_orientation == tool_orientation and s.height_m <= height_m + 1e-9
        ]
        if not samples:
            return None
        return (
            min(s.max_radius_m for s in samples if s.measured)
            if any(s.measured for s in samples)
            else min(s.max_radius_m for s in samples)
        )

    def sensor(self, name: str) -> SensorSpec | None:
        return self.sensors.get(name)

    # -- persistence ------------------------------------------------------
    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.to_dict(), indent=2) + "\n")

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> BodyProfile:
        return cls(
            id=data["id"],
            dof=int(data["dof"]),
            description_source=data.get("description_source", "measured"),
            description_error=dict(data.get("description_error", {})),
            repeatability_mm=float(data.get("repeatability_mm", 0.0)),
            static_error_deg=dict(data.get("static_error_deg", {})),
            settle_s=float(data.get("settle_s", 0.0)),
            actuators={
                k: ActuatorSpec(
                    name=k,
                    unit=v["unit"],
                    open_value=float(v["open_value"]),
                    closed_value=float(v["closed_value"]),
                    travel_m=float(v.get("travel_m", 0.0)),
                    linkage=v.get("linkage", "rigid"),
                    finger_shortens_when_open_m=float(v.get("finger_shortens_when_open_m", 0.0)),
                )
                for k, v in data.get("actuators", {}).items()
            },
            sensors={
                k: SensorSpec(
                    name=k,
                    observable=bool(v.get("observable", False)),
                    sufficient=bool(v.get("sufficient", False)),
                    why=v.get("why", ""),
                )
                for k, v in data.get("sensors", {}).items()
            },
            reach_samples=[
                ReachSample(
                    height_m=float(s["height_m"]),
                    max_radius_m=float(s["max_radius_m"]),
                    tool_orientation=s.get("tool_orientation", "vertical"),
                    measured=bool(s.get("measured", True)),
                )
                for s in data.get("reach_samples", [])
            ],
            locomotion=(
                LocomotionSpec(
                    max_step_height_m=float(data["locomotion"]["max_step_height_m"]),
                    max_slope_deg=float(data["locomotion"]["max_slope_deg"]),
                    range_m=float(data["locomotion"]["range_m"]),
                    speed_mps=float(data["locomotion"]["speed_mps"]),
                    measured=bool(data["locomotion"].get("measured", False)),
                )
                if data.get("locomotion")
                else None
            ),
            cameras=[
                CameraProfile(
                    name=c["name"],
                    fx=float(c["fx"]),
                    fy=float(c["fy"]),
                    cx=float(c["cx"]),
                    cy=float(c["cy"]),
                    fov_deg=float(c["fov_deg"]),
                    image_size=(int(c["image_size"][0]), int(c["image_size"][1])),
                    look_offset_xy_m=(
                        float(c.get("look_offset_xy_m", (0.0, 0.0))[0]),
                        float(c.get("look_offset_xy_m", (0.0, 0.0))[1]),
                    ),
                    mount_offset_m=(
                        float(c.get("mount_offset_m", (0.0, 0.0, 0.0))[0]),
                        float(c.get("mount_offset_m", (0.0, 0.0, 0.0))[1]),
                        float(c.get("mount_offset_m", (0.0, 0.0, 0.0))[2]),
                    ),
                    roll_deg=float(c.get("roll_deg", 0.0)),
                    extrinsics_measured=bool(c.get("extrinsics_measured", False)),
                )
                for c in data.get("cameras", [])
            ],
        )


def load(path: str | Path) -> BodyProfile:
    return BodyProfile.from_dict(json.loads(Path(path).read_text()))


def save(profile: BodyProfile, path: str | Path) -> None:
    profile.save(path)
