"""Which claims the body can actually support.

A claim with no signal behind it is not a weak claim, it is not a claim. This module makes that
explicit: each claim lists its candidate signals, each candidate says whether it can be observed
and whether an observation would be sufficient, and the resolution either names one or refuses.
"""

from __future__ import annotations

from dataclasses import dataclass, field


class UnassessableClaim(RuntimeError):
    """Raised when no candidate signal can support the claim on this body."""


@dataclass(frozen=True)
class SignalSpec:
    """One way of testing a claim, and whether it is any good on this body."""

    name: str
    observable: bool
    sufficient: bool = False
    why: str = ""

    @property
    def usable(self) -> bool:
        return self.observable and self.sufficient


@dataclass(frozen=True)
class Claim:
    """A statement a plan intends to make, and the signal chosen to back it."""

    text: str
    candidates: list[SignalSpec] = field(default_factory=list)
    selected: SignalSpec | None = None

    @property
    def assessable(self) -> bool:
        return self.selected is not None

    def rejected(self) -> list[SignalSpec]:
        return [c for c in self.candidates if c is not self.selected]

    def describe(self) -> str:
        chosen = self.selected.name if self.selected else "<none>"
        lines = [f'claim "{self.text}" -> {chosen}']
        for cand in self.rejected():
            lines.append(f"  rejected {cand.name}: {cand.why or 'not usable'}")
        return "\n".join(lines)


def resolve_claim(text: str, candidates: list[SignalSpec], *, prefer: str | None = None) -> Claim:
    """Pick a signal for the claim, or raise if none can support it.

    `prefer` names a candidate to take if it is usable, which is how a body-specific choice
    (jaw travel over a camera that cannot see at grasp height) is recorded rather than inferred.
    """
    if prefer is not None:
        for cand in candidates:
            if cand.name == prefer:
                if not cand.usable:
                    raise UnassessableClaim(
                        f'claim "{text}" cannot be assessed: preferred signal {prefer!r} is not '
                        f"usable ({cand.why or 'not observable or not sufficient'})"
                    )
                return Claim(text, list(candidates), cand)
        raise KeyError(f"preferred signal {prefer!r} is not among the candidates")

    usable = [c for c in candidates if c.usable]
    if not usable:
        detail = "; ".join(f"{c.name}: {c.why or 'not usable'}" for c in candidates)
        raise UnassessableClaim(
            f'claim "{text}" cannot be assessed on this body -- no candidate signal is both '
            f"observable and sufficient ({detail})"
        )
    # Deterministic choice: the first usable candidate in declaration order.
    return Claim(text, list(candidates), usable[0])
