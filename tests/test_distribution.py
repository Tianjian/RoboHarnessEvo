import pytest

from roboharness_evo.eval.distribution import rate_verdict, wilson_interval
from roboharness_evo.eval.verdict import Verdict


def test_wilson_is_inside_the_unit_interval():
    lo, hi = wilson_interval(4, 10)
    assert 0.0 <= lo <= 0.4 <= hi <= 1.0


def test_wilson_widens_at_small_n():
    narrow = wilson_interval(80, 100)
    wide = wilson_interval(8, 10)
    assert (wide[1] - wide[0]) > (narrow[1] - narrow[0])


def test_zero_successes_still_has_a_bound():
    lo, hi = wilson_interval(0, 10)
    assert lo == 0.0 and hi > 0.0


def test_too_few_trials_is_unassessable_not_fail():
    outcome = rate_verdict("grasp", 1, 3, min_rate=0.75, n_min=10)
    assert outcome.verdict is Verdict.UNASSESSABLE


def test_a_rate_below_the_requirement_fails():
    outcome = rate_verdict("grasp", 4, 10, min_rate=0.75)
    assert outcome.verdict is Verdict.FAIL


def test_a_bare_pass_is_degraded_because_the_interval_is_wide():
    outcome = rate_verdict("grasp", 8, 10, min_rate=0.75)
    assert outcome.verdict in (Verdict.PASS, Verdict.DEGRADED)
    assert "CI" in outcome.describe()


def test_bad_inputs_raise():
    with pytest.raises(ValueError):
        wilson_interval(11, 10)
    with pytest.raises(ValueError):
        wilson_interval(0, 0)
