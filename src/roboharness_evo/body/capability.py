"""Can this body do this task, and with which parameters?

This is the layer the change contract was missing. It runs before anything is executed and
answers with numbers, not opinions: the patch of desk the camera can see, the annulus the arm can
reach at each height, and the intersection of the two -- which is the only region a target may
occupy.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from ..eval.verdict import Verdict
from .profile import BodyProfile


@dataclass(frozen=True)
class TaskSpec:
    """What the task asks of the body, in base coordinates."""

    name: str
    target_xy_m: tuple[float, float]
    target_size_m: float = 0.030
    grasp_height_m: float = 0.010
    approach_height_m: float = 0.065
    observe_camera: str = "wrist"
    #: Height of the camera above the table at the observation pose, measured.
    observe_height_m: float = 0.149
    #: Where the tool sits while observing. The camera is bolted off the tool axis, so the tool
    #: is *not* over the target during observation; this is the pose the plan parks at and the
    #: window is measured from there. Default is the base, which suits a body that observes from
    #: directly above its own origin; a real observation pose should be stated, not inherited.
    observe_tool_xy_m: tuple[float, float] = (0.0, 0.0)


@dataclass(frozen=True)
class Regions:
    """The three sets, in metres, from the table plane."""

    see_window_m: float  # diameter of the visible patch
    see_centre_xy_m: tuple[float, float]
    reach_radius_grasp_m: float | None
    reach_radius_approach_m: float | None
    target_radius_m: float


@dataclass(frozen=True)
class CapabilityReport:
    """The verdict on "can this body do it", with the evidence that produced it."""

    task: str
    body: str
    feasible: bool
    #: Whether the numbers behind this answer were measured on the body or read from a datasheet.
    #: A feasible answer from datasheet values is a hypothesis, not a finding.
    confidence: str = "measured"  # "measured" | "mixed" | "datasheet"
    reasons: list[str] = field(default_factory=list)
    regions: Regions | None = None
    derived_parameters: dict[str, float] = field(default_factory=dict)
    details: dict[str, float] = field(default_factory=dict)
    notes: list[str] = field(default_factory=list)

    @property
    def reason(self) -> str:
        return "; ".join(self.reasons) if self.reasons else "feasible"

    @property
    def verdict(self) -> Verdict:
        """INFEASIBLE if the body cannot, UNASSESSABLE if nobody measured it, else PASS."""
        if not self.feasible:
            return Verdict.INFEASIBLE
        if self.confidence != "measured":
            return Verdict.UNASSESSABLE
        return Verdict.PASS

    def describe(self) -> str:
        head = {
            Verdict.PASS: "FEASIBLE",
            Verdict.INFEASIBLE: "INFEASIBLE",
            Verdict.UNASSESSABLE: "FEASIBLE (unverified)",
        }[self.verdict]
        lines = [f"{head}: {self.task} on {self.body} -- {self.reason}"]
        if self.regions is not None:
            r = self.regions
            lines.append(
                f"  see window {r.see_window_m * 1000:.0f} mm at "
                f"({r.see_centre_xy_m[0] * 1000:.0f}, {r.see_centre_xy_m[1] * 1000:.0f}) mm; "
                f"target radius {r.target_radius_m * 1000:.0f} mm; "
                f"reach {_fmt(r.reach_radius_grasp_m)} at grasp, "
                f"{_fmt(r.reach_radius_approach_m)} at approach"
            )
        for key, value in self.details.items():
            lines.append(f"  {key} = {value:g}")
        for key, value in self.derived_parameters.items():
            lines.append(f"  {key} = {value:g}")
        return "\n".join(lines)


def _fmt(value: float | None) -> str:
    return "n/a" if value is None else f"{value * 1000:.0f} mm"


def see_window(camera_fov_deg: float, height_m: float) -> float:
    """Diameter of the table patch a downward camera sees, from its field of view.

    A 26.6 degree lens 149 mm above the desk covers 70 mm. That single number decides whether a
    body can find its target by looking, and it is the first thing this layer reports.
    """
    return 2.0 * height_m * math.tan(math.radians(camera_fov_deg) / 2.0)


def see_centre(camera, tool_xy_m: tuple[float, float]) -> tuple[float, float]:
    """Where the camera's optical axis meets the table, given where the tool sits.

    The look offset is a measured table displacement, so this stays a plane problem: on this arm
    the camera looks 62 mm past the tool, which is why "centre the tool on the target" and "the
    target is in frame" are different requirements.
    """
    return (tool_xy_m[0] + camera.look_offset_xy_m[0], tool_xy_m[1] + camera.look_offset_xy_m[1])


def assess(task, body: BodyProfile) -> CapabilityReport:
    """Decide whether the body can do the task, dispatching on what kind of task it is."""
    if isinstance(task, TraverseTask):
        return assess_traverse(task, body)
    return assess_grasp(task, body)


def assess_grasp(task: TaskSpec, body: BodyProfile) -> CapabilityReport:
    """Decide whether the body can see, reach and grasp the target as asked."""
    reasons: list[str] = []
    notes: list[str] = []
    # Confidence is about the reach numbers, because that is what feasibility rests on. The
    # description being mixed is a modelling fact; the reach being measured is what makes the
    # answer a finding rather than a hypothesis.
    measured_samples = [s for s in body.reach_samples if s.measured]
    if not body.reach_samples:
        confidence = "datasheet"
    elif len(measured_samples) == len(body.reach_samples):
        confidence = "measured"
    elif measured_samples:
        confidence = "mixed"
    else:
        confidence = "datasheet"
    if confidence != "measured":
        notes.append(
            f"reach comes from {confidence} sources, not from this body: a feasible answer here "
            f"is a hypothesis until somebody runs the probe"
        )

    try:
        camera = body.camera(task.observe_camera)
    except KeyError:
        return CapabilityReport(
            task=task.name,
            body=body.id,
            feasible=False,
            confidence=confidence,
            reasons=[f"no camera {task.observe_camera!r}"],
        )

    window = see_window(camera.fov_deg, task.observe_height_m)
    # Where the camera looks is decided by where the tool sits while observing, plus the mount.
    centre = see_centre(camera, task.observe_tool_xy_m)
    target_r = math.hypot(*task.target_xy_m)

    # 1. Can it see the target at all? The window is centred where the camera looks, which is not
    #    where the tool points.
    target_in_window = (
        math.hypot(centre[0] - task.target_xy_m[0], centre[1] - task.target_xy_m[1])
        <= window / 2.0 + task.target_size_m / 2.0
    )
    if not target_in_window:
        off = math.hypot(centre[0] - task.target_xy_m[0], centre[1] - task.target_xy_m[1])
        reasons.append(
            f"target {off * 1000:.0f} mm from the centre of the {window * 1000:.0f} mm "
            f"observation window; the camera looks at "
            f"({centre[0] * 1000:.0f}, {centre[1] * 1000:.0f}) mm, the target is at "
            f"({task.target_xy_m[0] * 1000:.0f}, {task.target_xy_m[1] * 1000:.0f}) mm"
        )

    # 2. Can it reach the grasp point, and separately the approach point above it? On this class
    #    of arm those are different questions with different answers.
    reach_grasp = body.reach_at(task.grasp_height_m)
    reach_approach = body.reach_at(task.approach_height_m)
    if reach_grasp is None:
        reasons.append(f"no reach measurement at grasp height {task.grasp_height_m * 1000:.0f} mm")
    elif target_r > reach_grasp:
        reasons.append(
            f"target at radius {target_r * 1000:.0f} mm exceeds reach "
            f"{reach_grasp * 1000:.0f} mm at grasp height"
        )
    if reach_approach is None:
        notes.append(
            f"no reach measurement at approach height {task.approach_height_m * 1000:.0f} mm; "
            f"the approach is unchecked and may fail after the descent is committed"
        )
    elif target_r > reach_approach:
        reasons.append(
            f"approach point at height {task.approach_height_m * 1000:.0f} mm is outside reach "
            f"({reach_approach * 1000:.0f} mm) although the grasp below it is inside -- "
            f"a vertical approach is not available here"
        )

    # 3. Does a signal exist that could testify to the grasp?
    if body.sensor("jaw_travel") is None and body.sensor("grasp_vision") is None:
        notes.append("no grasp signal declared: a grasp claim cannot be assessed on this body")

    regions = Regions(
        see_window_m=window,
        see_centre_xy_m=centre,
        reach_radius_grasp_m=reach_grasp,
        reach_radius_approach_m=reach_approach,
        target_radius_m=target_r,
    )

    derived: dict[str, float] = {}
    gripper = body.actuators.get("gripper")
    if gripper is not None and gripper.linkage == "parallel":
        # The plan starts the descent this much higher than the model says, because the fingers
        # are shorter than the model while they are open.
        derived["grasp_height_bias_m"] = gripper.finger_shortens_when_open_m
        notes.append(
            "parallel linkage: the descent starts "
            f"{gripper.finger_shortens_when_open_m * 1000:.0f} mm above the modelled height"
        )
    if body.repeatability_mm > 0:
        derived["repeatability_mm"] = body.repeatability_mm
        notes.append(
            f"repeatability {body.repeatability_mm:.0f} mm sets the tolerance floor; "
            f"a tighter assertion than that is noise"
        )

    return CapabilityReport(
        task=task.name,
        body=body.id,
        feasible=not reasons,
        confidence=confidence,
        reasons=reasons,
        regions=regions,
        derived_parameters=derived,
        notes=notes,
    )


# ---------------------------------------------------------------------------
# Walking
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Obstacle:
    """Something on the path that has to be stepped over or around."""

    xy_m: tuple[float, float]
    height_m: float
    width_m: float = 0.0


@dataclass(frozen=True)
class TraverseTask:
    """Walk to a goal, over whatever is on the way, while seeing far enough ahead."""

    name: str
    goal_xy_m: tuple[float, float]
    obstacles: list[Obstacle] = field(default_factory=list)
    corridor_half_width_m: float = 0.30
    #: How far ahead the body must see an obstacle to react in time at its own speed.
    lookahead_m: float = 1.0
    time_budget_s: float = 60.0
    observe_camera: str = "overhead"
    observe_height_m: float = 1.5


def assess_traverse(task: TraverseTask, body: BodyProfile) -> CapabilityReport:
    """Can this body walk the path, and can it see the path while doing so?"""
    reasons: list[str] = []
    notes: list[str] = []
    details: dict[str, float] = {}

    walk = body.locomotion
    if walk is None:
        return CapabilityReport(
            task=task.name,
            body=body.id,
            feasible=False,
            confidence="datasheet",
            reasons=["this profile declares no locomotion capability; it is not a walking body"],
        )

    distance = math.hypot(*task.goal_xy_m)
    details["distance_m"] = distance
    details["range_m"] = walk.range_m
    details["speed_mps"] = walk.speed_mps

    # 1. Endurance and time.
    if distance > walk.range_m:
        reasons.append(f"goal {distance:.1f} m away exceeds the {walk.range_m:.1f} m walking range")
    if walk.speed_mps <= 0:
        reasons.append("no walking speed declared, so no arrival time can be promised")
    elif distance / walk.speed_mps > task.time_budget_s:
        reasons.append(
            f"arrival needs {distance / walk.speed_mps:.0f} s at {walk.speed_mps:.1f} m/s, "
            f"over the {task.time_budget_s:.0f} s budget"
        )

    # 2. Can it step over what is in the way? This is the walking analogue of "can it reach".
    worst = max((o.height_m for o in task.obstacles), default=0.0)
    details["tallest_obstacle_m"] = worst
    details["max_step_height_m"] = walk.max_step_height_m
    for obstacle in task.obstacles:
        if obstacle.height_m > walk.max_step_height_m:
            reasons.append(
                f"obstacle {obstacle.height_m * 1000:.0f} mm high at "
                f"({obstacle.xy_m[0]:.2f}, {obstacle.xy_m[1]:.2f}) exceeds the "
                f"{walk.max_step_height_m * 1000:.0f} mm step height"
            )
            break

    # 3. Perception: the same window idea, widened to a corridor. The camera has to see a stretch
    #    of path long enough to react to whatever is on it, and wide enough to hold the corridor.
    try:
        camera = body.camera(task.observe_camera)
    except KeyError:
        return CapabilityReport(
            task=task.name,
            body=body.id,
            feasible=False,
            confidence="datasheet",
            reasons=[f"no camera {task.observe_camera!r}"],
        )
    window = see_window(camera.fov_deg, task.observe_height_m)
    details["see_window_m"] = window
    details["lookahead_required_m"] = task.lookahead_m
    if window < task.lookahead_m:
        reasons.append(
            f"the camera covers {window:.2f} m of path, less than the {task.lookahead_m:.2f} m "
            f"needed to react at {walk.speed_mps:.1f} m/s -- it would walk blind into whatever "
            f"it cannot see"
        )
    if window < 2 * task.corridor_half_width_m:
        reasons.append(
            f"the camera covers {window:.2f} m across, narrower than the "
            f"{2 * task.corridor_half_width_m:.2f} m corridor"
        )

    confidence = (
        "measured"
        if (walk.measured and body.description_source == "measured")
        else ("mixed" if walk.measured else "datasheet")
    )
    if confidence != "measured":
        notes.append(
            "locomotion numbers come from the manufacturer; a feasible answer is a hypothesis "
            "until the probe has walked this body"
        )

    return CapabilityReport(
        task=task.name,
        body=body.id,
        feasible=not reasons,
        confidence=confidence,
        reasons=reasons,
        details=details,
        notes=notes,
    )
