import json
from pathlib import Path

from roboharness_evo.body.profile import BodyProfile, load

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "dofbot_se" / "body_profile.json"


def test_round_trip(tmp_path):
    body = load(EXAMPLE)
    out = tmp_path / "copy.json"
    body.save(out)
    again = load(out)
    assert again == body


def test_the_example_records_what_the_model_got_wrong():
    body = load(EXAMPLE)
    assert body.description_source == "mixed"
    assert body.description_error["finger_length_mm"] == -45.0
    assert body.actuators["gripper"].linkage == "parallel"


def test_reach_is_conservative_between_samples():
    body = load(EXAMPLE)
    # Between the 10 mm and 65 mm samples, the answer must not be better than the lower one.
    assert body.reach_at(0.040) == 0.175
    assert body.reach_at(0.065) == 0.150


def test_sensors_declare_why_they_cannot_support_a_claim():
    body = load(EXAMPLE)
    vision = body.sensor("grasp_vision")
    assert vision is not None and not vision.observable
    assert "26.6" in vision.why


def test_from_dict_rejects_a_profile_without_an_id():
    data = json.loads(EXAMPLE.read_text())
    data.pop("id")
    try:
        BodyProfile.from_dict(data)
    except KeyError:
        return
    raise AssertionError("a profile without an id should not load")
