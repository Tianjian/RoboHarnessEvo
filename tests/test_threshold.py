from roboharness_evo.eval.threshold import Derived, Fixed, Rate


def test_fixed_threshold():
    assert Fixed(10.0).accepts(9.9)
    assert not Fixed(10.0).accepts(10.1)


def test_derived_threshold_names_its_source():
    body_repeatability = 15.0
    threshold = Derived(lambda: 1.2 * body_repeatability, source="body.repeatability_mm")
    assert threshold.accepts(17.0)
    assert not threshold.accepts(19.0)
    assert "repeatability" in threshold.describe()


def test_rate_threshold():
    assert Rate(0.75).accepts(0.8)
    assert not Rate(0.75).accepts(0.5)
