"""Verdicts, including the two the original harness could not express.

A robot that cannot do the task and a verdict that could not be computed are not failures. They
are different facts, and collapsing them into FAIL is how a gate ends up green over a robot whose
gripper never opened.
"""

from __future__ import annotations

import enum


class Verdict(enum.Enum):
    """Outcome of one check, a group of checks, or a whole run."""

    PASS = "pass"
    DEGRADED = "degraded"
    FAIL = "fail"
    #: The body cannot perform the task with these parameters. Not a failure: a finding.
    INFEASIBLE = "infeasible"
    #: No signal on this body can support the claim. Not a pass, and not a failure.
    UNASSESSABLE = "unassessable"

    @property
    def exit_code(self) -> int:
        """Distinct process exit codes, so a pipeline can tell them apart."""
        return {
            Verdict.PASS: 0,
            Verdict.FAIL: 1,
            Verdict.INFEASIBLE: 2,
            Verdict.UNASSESSABLE: 3,
            Verdict.DEGRADED: 4,
        }[self]

    @property
    def blocks_shipping(self) -> bool:
        return self is not Verdict.PASS


#: Precedence when folding many verdicts into one. INFEASIBLE dominates because nothing
#: downstream is meaningful if the body cannot do the task; UNASSESSABLE next, because a claim
#: that could not be tested must not be reported as tested.
_PRECEDENCE = [
    Verdict.INFEASIBLE,
    Verdict.UNASSESSABLE,
    Verdict.FAIL,
    Verdict.DEGRADED,
    Verdict.PASS,
]


def combine(verdicts: list[Verdict]) -> Verdict:
    """The single verdict for a set of checks, by the precedence above."""
    if not verdicts:
        return Verdict.PASS
    for candidate in _PRECEDENCE:
        if candidate in verdicts:
            return candidate
    return Verdict.PASS
