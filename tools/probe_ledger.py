"""Run the same scene twice, once with an injected defect, and let the ledger name it.

This is the loop's return edge demonstrated on a body whose fault is known: the simulation and a
perturbed run are compared on a shared set of points, and the ledger has to say whether the
difference is a size, an axis, or an actuator. Getting the kind right is the whole job -- the
magnitude is arithmetic once you know what to fix.

    MUJOCO_GL=egl python tools/probe_ledger.py --fault roll
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "examples" / "common"))

from roboharness_evo.ledger import Observation, compare  # noqa: E402

SCENE = ROOT / "examples" / "mujoco_grasp" / "scene.xml"
POINTS = ("tcp", "finger_left", "finger_right")


def observe(*, roll_deg: float = 0.0, link_scale: float = 1.0) -> Observation:
    """Drive a pose and read back the named points, optionally with a defect applied."""
    import mujoco
    from ik import solve_site_scipy

    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    solve_site_scipy(model, data, "tcp", np.array([0.0, 0.14, 0.05]), ["j1", "j2", "j3"])
    mujoco.mj_forward(model, data)

    points: dict[str, tuple[float, float, float]] = {"base": (0.0, 0.0, 0.0)}
    for name in POINTS:
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        position = np.array(data.xpos[body], float)
        if name == "tcp":  # the tool point is a site in this scene
            site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tcp")
            position = np.array(data.site_xpos[site], float)
        # a roll is applied about the tool axis; a link error scales the distance from the base
        if roll_deg:
            theta = math.radians(roll_deg)
            rotation = np.array(
                [
                    [math.cos(theta), -math.sin(theta), 0.0],
                    [math.sin(theta), math.cos(theta), 0.0],
                    [0.0, 0.0, 1.0],
                ]
            )
            position = rotation @ position
        position = position * link_scale
        points[name] = (float(position[0]), float(position[1]), float(position[2]))
    return Observation(name="perturbed", points=points, actuators={"jaw": 0.0115})


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--fault", choices=("none", "roll", "scale", "actuator"), default="roll")
    args = ap.parse_args()

    sim = observe()
    if args.fault == "none":
        real = observe()
    elif args.fault == "roll":
        real = observe(roll_deg=180.0)
    elif args.fault == "scale":
        real = observe(link_scale=1.25)
    else:
        real = observe()
        real.actuators["jaw"] = 0.0115 * 20.0

    ledger = compare(sim, real, reference="base")
    print(f"fault: {args.fault}")
    print(ledger.describe())
    write_back = ledger.to_description_error()
    print(f"proposed description_error: {write_back}")
    expected = {"none": set(), "roll": {"B2"}, "scale": {"B3"}, "actuator": {"B4"}}[args.fault]
    judged = set(ledger.by_kind())
    ok = judged == expected
    print(f"classification {'correct' if ok else 'WRONG'}: expected {expected or 'no findings'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
