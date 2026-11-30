"""Verify the vendored G1 model and its composed scene load, and report what they contain.

The scene composes the Menagerie G1 with a table and a cube. Driving all 43 actuators through a
grasp is open work -- the seven-joint arm's IK does not converge on the table target from the
`stand` keyframe -- so this script exists to keep the asset path verified rather than to claim a
result it does not have.
"""

from __future__ import annotations

import sys
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "examples" / "mujoco_g1" / "scene.xml"


def main() -> int:
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(
        model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "stand")
    )
    mujoco.mj_forward(model, data)

    print(f"scene:  {SCENE}")
    print(f"nbody {model.nbody}  njnt {model.njnt}  nu {model.nu}  ncam {model.ncam}")
    arm = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        for i in range(model.nu)
        if "right" in str(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i))
    ]
    print(f"right side actuators: {len(arm)}")
    palm = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "right_hand_thumb_0_link")
    cube = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "cube")
    print(f"right hand thumb at {data.xpos[palm].round(3)}")
    print(f"cube at             {data.xpos[cube].round(3)}")
    print(
        "vendored model loads and stands; a scripted grasp through 43 actuators is not "
        "implemented here"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
