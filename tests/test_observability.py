import pytest

from roboharness_evo.body.observability import SignalSpec, UnassessableClaim, resolve_claim


def _signals():
    return [
        SignalSpec(
            "grasp_vision", observable=False, sufficient=False, why="camera cannot see here"
        ),
        SignalSpec("fingertip_height", observable=True, sufficient=False, why="false positive"),
        SignalSpec("jaw_travel", observable=True, sufficient=True, why="blocked 2.5 deg short"),
    ]


def test_a_sufficient_signal_is_chosen():
    claim = resolve_claim("the cube is held", _signals())
    assert claim.selected is not None and claim.selected.name == "jaw_travel"
    assert {c.name for c in claim.rejected()} == {"grasp_vision", "fingertip_height"}


def test_no_usable_signal_refuses_the_claim():
    with pytest.raises(UnassessableClaim) as excinfo:
        resolve_claim("the cube is held", _signals()[:2])
    assert "cannot be assessed" in str(excinfo.value)


def test_preferring_an_unusable_signal_raises():
    with pytest.raises(UnassessableClaim):
        resolve_claim("the cube is held", _signals(), prefer="grasp_vision")


def test_preferring_a_usable_signal_selects_it():
    claim = resolve_claim("the cube is held", _signals(), prefer="jaw_travel")
    assert claim.assessable and claim.selected.name == "jaw_travel"
