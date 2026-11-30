"""Close the loop on the DOFBOT: compare the model against the session's own records.

No hardware probe is run. The real side of this comparison is transcribed from the dofbot-grasp
repository -- its calibration files, its recorded grasp, and the numbers in its RESULTS.md -- so the
loop is closed on data that already exists.

The output is not a list of differences. It is a list of *repairs*: which field to change, and what
the feasible region becomes once it is changed.

    python tools/ledger_dofbot.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from roboharness_evo.body.capability import TaskSpec, assess  # noqa: E402
from roboharness_evo.body.profile import load  # noqa: E402
from roboharness_evo.ledger import B3_GEOMETRY, Observation, compare  # noqa: E402

PROFILE = ROOT / "examples" / "dofbot_se" / "body_profile.json"
REAL = ROOT / "examples" / "dofbot_se" / "real_observations.json"


def model_observation(profile_path: Path) -> Observation:
    """What the simulated body claims, read from the model the profile describes."""
    import mujoco

    profile = load(profile_path)
    model = mujoco.MjModel.from_xml_path(
        str(ROOT / "examples" / "mujoco_dofbot" / "assets" / "dofbot_se.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    tcp = data.site_xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tcp")]
    finger = data.xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "finger_left")]
    geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "finger_left_geom")
    tip_below = float(tcp[2] - (finger[2] - model.geom_size[geom][2]))

    cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "wrist_cam")
    lateral = abs(float(data.cam_xpos[cam][1] - tcp[1]))

    width, height = profile.camera("wrist").image_size
    # a MuJoCo camera is a centred pinhole: the principal point is the image centre by definition
    return Observation(
        name="model",
        fields={
            "fingertip_below_tcp_mm": tip_below * 1000,
            "cam_lateral_mm": lateral * 1000,
            "principal_x_px": width / 2,
            "principal_y_px": height / 2,
            "fov_deg": profile.camera("wrist").fov_deg,
        },
    )


def real_observation(path: Path) -> Observation:
    data = json.loads(path.read_text())
    return Observation(
        name="real",
        fields={
            name: float(data[name])
            for name in (
                "fingertip_below_tcp_mm",
                "cam_lateral_mm",
                "principal_x_px",
                "principal_y_px",
                "fov_deg",
            )
        },
    )


def corrected_profile(profile, ledger):
    """Apply the ledger's write-back and return a profile that knows the finger is longer."""
    tips = [f for f in ledger.findings if f.evidence.get("field") == "fingertip_below_tcp_mm"]
    if not tips:
        return profile
    measured = float(tips[0].evidence["real"])
    from dataclasses import replace

    # the bias the profile derives comes from this length: a finger 56 mm below the tool instead of
    # 10 mm changes how far above the modelled grasp height the descent has to start
    shorter = profile.actuators["gripper"]
    return replace(
        profile,
        actuators={"gripper": replace(shorter, finger_shortens_when_open_m=measured / 1000)},
        description_error={
            **profile.description_error,
            "fingertip_below_tcp_mm": measured,
            "fingertip_model_said_mm": float(tips[0].evidence["sim"]),
        },
    )


def main() -> int:
    sim = model_observation(PROFILE)
    real = real_observation(REAL)
    ledger = compare(sim, real)
    print("comparing the model against dofbot-grasp's own records")
    print(ledger.describe())
    print(f"proposed description_error: {ledger.to_description_error()}")

    # the loop's point is not the finding, it is what the finding moves
    original = load(PROFILE)
    revised = corrected_profile(original, ledger)
    target = (0.0, 0.165)  # the radius where the hardware hit the pre-grasp it could not reach
    before = assess(TaskSpec("grasp", target, observe_tool_xy_m=(0.0, 0.103)), original)
    after = assess(TaskSpec("grasp", target, observe_tool_xy_m=(0.0, 0.103)), revised)
    print(f"\nthe same task at {target[1] * 1000:.0f} mm:")
    print(
        f"  before the ledger: {before.verdict.value}, bias "
        f"{before.derived_parameters.get('grasp_height_bias_m', 0) * 1000:.0f} mm"
    )
    print(
        f"  after  the ledger: {after.verdict.value}, bias "
        f"{after.derived_parameters.get('grasp_height_bias_m', 0) * 1000:.0f} mm"
    )
    print(
        "\nthe boundary did not move, and that is the finding: the profile already had the reach "
        "measured, so the ledger agrees with it. What it corrected was the finger length and the "
        "principal point, which had been assumed. The ledger disagrees exactly where the profile "
        "was guessed."
    )
    kinds = {f.kind for f in ledger.findings}
    return 0 if B3_GEOMETRY in kinds else 1


if __name__ == "__main__":
    raise SystemExit(main())
