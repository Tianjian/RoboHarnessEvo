"""Thresholds that come from the body instead of from a human.

The original harness took `metric + operator + float`. On a robot whose repeatability is
10-20 mm and whose mechanical tolerance is +/-10 mm, a hand-written ``<= 10.0`` is not a
requirement, it is a coin flip with a comment. A threshold here records where it came from, and
the derived form says which body property produced it.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol


class Threshold(Protocol):
    """Anything that can decide whether a measured value is acceptable."""

    def accepts(self, value: float) -> bool: ...

    def describe(self) -> str: ...


@dataclass(frozen=True)
class Fixed:
    """A number someone wrote down, with an operator."""

    value: float
    operator: str = "le"  # lt, le, eq, ge, gt

    def accepts(self, value: float) -> bool:
        return {
            "lt": value < self.value,
            "le": value <= self.value,
            "eq": value == self.value,
            "ge": value >= self.value,
            "gt": value > self.value,
        }[self.operator]

    def describe(self) -> str:
        return f"{self.operator} {self.value}"


@dataclass(frozen=True)
class Derived:
    """A threshold computed from the body profile, carrying the reason with it.

    `source` is free text that lands in the report, so a reviewer can see that ``<= 20 mm`` is
    the body's repeatability and not a wish.
    """

    fn: Callable[[], float]
    source: str
    operator: str = "le"

    def accepts(self, value: float) -> bool:
        limit = self.fn()
        return {
            "lt": value < limit,
            "le": value <= limit,
            "ge": value >= limit,
            "gt": value > limit,
        }[self.operator]

    def describe(self) -> str:
        return f"{self.operator} {self.fn():.3f} (derived: {self.source})"


@dataclass(frozen=True)
class Rate:
    """A success rate requirement, for metrics that are pass/fail per trial.

    Single-trial comparison cannot express "this works most of the time", which is the only
    honest claim available when repeatability is the same size as the tolerance.
    """

    min_rate: float
    n_min: int = 10

    def accepts(self, value: float) -> bool:
        return value >= self.min_rate

    def describe(self) -> str:
        return f"rate >= {self.min_rate:.0%} over n >= {self.n_min}"
