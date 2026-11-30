"""Rates with intervals, because one trial on an imprecise body says nothing."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .verdict import Verdict


def wilson_interval(successes: int, trials: int, z: float = 1.96) -> tuple[float, float]:
    """Wilson score interval for a binomial proportion.

    Preferred over the normal approximation here because n is small (ten trials) and the rate is
    often near zero, where the normal interval collapses to a point.
    """
    if trials <= 0:
        raise ValueError("trials must be positive")
    if not 0 <= successes <= trials:
        raise ValueError(f"successes {successes} outside [0, {trials}]")
    p = successes / trials
    denom = 1.0 + z * z / trials
    centre = (p + z * z / (2 * trials)) / denom
    half = z * math.sqrt(p * (1 - p) / trials + z * z / (4 * trials * trials)) / denom
    return max(0.0, centre - half), min(1.0, centre + half)


@dataclass(frozen=True)
class DistributionVerdict:
    """The outcome of a repeated experiment, with the uncertainty kept."""

    metric: str
    trials: int
    successes: int
    min_rate: float
    n_min: int = 10

    @property
    def rate(self) -> float:
        return self.successes / self.trials if self.trials else 0.0

    @property
    def interval(self) -> tuple[float, float]:
        return wilson_interval(self.successes, self.trials) if self.trials else (0.0, 0.0)

    @property
    def verdict(self) -> Verdict:
        if self.trials < self.n_min:
            # Too few trials to claim anything: this is the UNASSESSABLE case in distribution form.
            return Verdict.UNASSESSABLE
        if self.rate >= self.min_rate:
            # Passing on the point estimate is not enough at small n; the lower bound must clear
            # a floor far enough below the requirement to be meaningful.
            return Verdict.PASS if self.interval[0] > self.min_rate * 0.6 else Verdict.DEGRADED
        return Verdict.FAIL

    def describe(self) -> str:
        lo, hi = self.interval
        return (
            f"{self.metric}: {self.successes}/{self.trials} = {self.rate:.0%} "
            f"(95% CI {lo:.0%}-{hi:.0%}), requirement {self.min_rate:.0%}, "
            f"verdict {self.verdict.value}"
        )


def rate_verdict(
    metric: str, successes: int, trials: int, min_rate: float, n_min: int = 10
) -> DistributionVerdict:
    return DistributionVerdict(metric, trials, successes, min_rate, n_min)
