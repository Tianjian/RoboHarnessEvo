"""The loop's return edge: compare what the model predicted with what the body did, by kind.

`docs/the-loop.md` says the ledger is what turns a difference into a field, and that the *kinds* of
difference repeat while the numbers do not. This module is that classification.

The four kinds are not a taxonomy invented for tidiness; each one names a different repair:

    B1 field of view   the camera sees a different slice of the world   -> intrinsics, mount, mask
    B2 orientation     an axis points somewhere else                    -> a frame convention or a roll
    B3 geometry        lengths and offsets differ                       -> the model, or the body
    B4 actuator        a commanded value is not the value achieved      -> units, range, linkage

A finding is only useful if it says which repair to make, so the classifier refuses to report "the
poses differ" without saying whether they differ by a rotation, a scale, or a translation.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

B1_FIELD_OF_VIEW = "B1"
B2_ORIENTATION = "B2"
B3_GEOMETRY = "B3"
B4_ACTUATOR = "B4"

KIND_NAMES = {
    B1_FIELD_OF_VIEW: "field of view",
    B2_ORIENTATION: "orientation",
    B3_GEOMETRY: "geometry",
    B4_ACTUATOR: "actuator",
}


@dataclass
class Observation:
    """What one run left behind: labelled points, frames, and actuator readings.

    Points are in the same frame the comparison uses -- in practice the external view's, which is
    the only frame both runs can be expressed in.
    """

    name: str
    points: dict[str, tuple[float, float, float]] = field(default_factory=dict)
    orientations: dict[str, tuple[tuple[float, ...], ...]] = field(default_factory=dict)
    frames: dict[str, np.ndarray] = field(default_factory=dict)
    actuators: dict[str, float] = field(default_factory=dict)


@dataclass(frozen=True)
class Finding:
    """One classified difference, with the magnitude that decided the class."""

    kind: str
    detail: str
    magnitude: float
    evidence: dict[str, object] = field(default_factory=dict)

    @property
    def kind_name(self) -> str:
        return KIND_NAMES.get(self.kind, self.kind)

    def describe(self) -> str:
        return f"[{self.kind} {self.kind_name}] {self.detail} (magnitude {self.magnitude:.3g})"


@dataclass
class Ledger:
    """Every finding from one comparison, plus the profile edit each one implies."""

    findings: list[Finding] = field(default_factory=list)

    def add(self, finding: Finding) -> None:
        self.findings.append(finding)

    def by_kind(self) -> dict[str, int]:
        counts: dict[str, int] = {}
        for finding in self.findings:
            counts[finding.kind] = counts.get(finding.kind, 0) + 1
        return counts

    def describe(self) -> str:
        if not self.findings:
            return "ledger: no difference between the runs"
        lines = [f"ledger: {len(self.findings)} findings {self.by_kind()}"]
        lines.extend(f"  {finding.describe()}" for finding in self.findings)
        return "\n".join(lines)

    def to_description_error(self) -> dict[str, float]:
        """The feedback edge: what to write back into the profile so the region moves.

        Only quantities this comparison can defend: a length scale, a mount rotation, an actuator
        range. Everything else stays a finding for a person to read, not a number to apply.
        """
        updates: dict[str, float] = {}
        for finding in self.findings:
            if finding.kind == B3_GEOMETRY and "scale" in finding.evidence:
                updates["link_scale"] = float(str(finding.evidence["scale"]))
            if finding.kind == B2_ORIENTATION and "axis" in finding.evidence:
                updates[f"axis_{finding.evidence['axis']}_inverted"] = 1.0
            if finding.kind == B4_ACTUATOR and "ratio" in finding.evidence:
                updates["actuator_ratio"] = float(str(finding.evidence["ratio"]))
        return updates


def _unit(v: np.ndarray) -> np.ndarray | None:
    norm = float(np.linalg.norm(v))
    return v / norm if norm > 1e-12 else None


def compare(
    sim: Observation,
    real: Observation,
    *,
    reference: str | None = None,
    position_tol: float = 0.002,
    scale_tol: float = 0.02,
) -> Ledger:
    """Classify how `real` differs from `sim`.

    `reference` names a point both runs share which is taken as fixed -- the base, normally. Without
    one, offsets are compared to the origin.
    """
    ledger = Ledger()
    shared = [name for name in sim.points if name in real.points]
    if not shared:
        ledger.add(Finding(B3_GEOMETRY, "no shared points to compare", 0.0))
        return ledger

    origin = np.zeros(3)
    if reference and reference in sim.points:
        origin = np.array(sim.points[reference], float)

    vectors: list[np.ndarray] = []
    deltas: list[np.ndarray] = []
    for name in shared:
        if name == reference:
            continue
        p_sim = np.array(sim.points[name], float)
        p_real = np.array(real.points[name], float)
        deltas.append(p_real - p_sim)
        vectors.append(p_sim - origin)

    if not deltas:
        return ledger

    deltas_arr = np.stack(deltas)
    vectors_arr = np.stack(vectors)
    sizes = np.linalg.norm(deltas_arr, axis=1)

    # B2 first: a reflection is an exact relationship, and reporting it as "geometry" would send
    # someone to check link lengths when the axis is the problem.
    for axis, index in (("x", 0), ("y", 1), ("z", 2)):
        flipped = all(
            abs(d[index] + 2.0 * v[index]) < max(position_tol, scale_tol * abs(v[index]))
            for d, v in zip(deltas_arr, vectors_arr, strict=True)
            if abs(v[index]) > 1e-6
        ) and any(abs(v[index]) > 1e-6 for v in vectors_arr)
        if flipped:
            ledger.add(
                Finding(
                    B2_ORIENTATION,
                    f"the {axis} axis is mirrored between the runs",
                    float(np.max(np.abs(deltas_arr[:, index]))),
                    {"axis": axis, "inverted": True},
                )
            )
            return ledger

    # B3: one scale for every point means the body is a different size, not that it moved.
    ratios = []
    for delta, vector in zip(deltas_arr, vectors_arr, strict=True):
        magnitude = float(np.dot(vector, vector))
        if magnitude > 1e-9:
            ratios.append(float(np.dot(vector, delta) / magnitude))
    scales = np.array(ratios) if ratios else np.array([0.0])
    if np.all(np.abs(scales - scales.mean()) < scale_tol) and abs(scales.mean()) > scale_tol:
        residual = deltas_arr - scales.mean() * vectors_arr
        if float(np.linalg.norm(residual)) < 3 * position_tol + 0.05 * float(sizes.max()):
            ledger.add(
                Finding(
                    B3_GEOMETRY,
                    f"every point is out by a factor {1 + scales.mean():.3f} of its distance "
                    f"from the reference -- the body is a different size, not in a different place",
                    float(abs(scales.mean())),
                    {"scale": float(scales.mean())},
                )
            )
            return ledger

    # Anything left that is small per point but parallel is a frame offset; report it as geometry
    # with the direction, because a pure translation in this frame is a mount, not a length.
    if float(np.max(sizes)) > position_tol:
        directions = [_unit(delta) for delta in deltas_arr if float(np.linalg.norm(delta)) > 0]
        parallel = False
        if directions and all(d is not None for d in directions):
            stacked = np.stack([d for d in directions if d is not None])
            parallel = bool(np.min(stacked @ stacked[0]) > 0.98)
        mean_delta = deltas_arr.mean(axis=0)
        direction = _unit(mean_delta)
        where = (
            "an unknown direction"
            if direction is None
            else str(tuple(round(float(v), 2) for v in direction))
        )
        ledger.add(
            Finding(
                B3_GEOMETRY,
                ("a common offset of " if parallel else "differing offsets up to ")
                + f"{np.linalg.norm(mean_delta) * 1000:.1f} mm along {where}",
                float(np.linalg.norm(mean_delta)),
                {"offset": tuple(float(v) for v in mean_delta), "parallel": parallel},
            )
        )

    # B2 by rotation, when both runs carry an orientation for the same part.
    for name in sim.orientations:
        if name not in real.orientations:
            continue
        a = np.array(sim.orientations[name], float)
        b = np.array(real.orientations[name], float)
        angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(a.T @ b) - 1) / 2))))
        if angle > 2.0:
            ledger.add(
                Finding(
                    B2_ORIENTATION,
                    f"{name} is rotated {angle:.1f} deg between the runs",
                    angle,
                    {"part": name, "degrees": angle},
                )
            )

    # B1: a view exists in one run and not the other.
    for name in set(sim.frames) | set(real.frames):
        if (name in sim.frames) != (name in real.frames):
            held = "simulation" if name in sim.frames else "hardware"
            ledger.add(
                Finding(
                    B1_FIELD_OF_VIEW,
                    f"view {name!r} exists only in the {held} run",
                    0.0,
                    {"view": name},
                )
            )

    # B4: a commanded value is not the value achieved.
    for name in sim.actuators:
        if name not in real.actuators:
            continue
        want = float(sim.actuators[name])
        got = float(real.actuators[name])
        if abs(want) < 1e-9:
            continue
        ratio = got / want
        if abs(ratio - 1.0) > 0.05:
            ledger.add(
                Finding(
                    B4_ACTUATOR,
                    f"{name}: commanded {want:.4g}, achieved {got:.4g} (ratio {ratio:.3f})",
                    abs(ratio - 1.0),
                    {"actuator": name, "ratio": ratio},
                )
            )
    return ledger
