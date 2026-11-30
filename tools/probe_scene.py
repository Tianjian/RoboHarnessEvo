"""Run the identification probes against a MuJoCo scene and print what they measured.

The point of the run is not the numbers -- it is that the numbers came from probes rather than from
a person with a rig. `--vision pixel` records how weak the fallback judgement is; `--vision record`
writes the frames out so a VLM agent can answer them.

    MUJOCO_GL=egl python tools/probe_scene.py --scene examples/mujoco_grasp/scene.xml
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "examples" / "common"))

from roboharness_evo.body.agents import PixelAgent, RecordingAgent  # noqa: E402
from roboharness_evo.body.probe import (  # noqa: E402
    LookOffsetProbe,
    ReachProbe,
    VisibilityProbe,
    run_probes,
)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=str(ROOT / "examples/mujoco_grasp/scene.xml"))
    ap.add_argument("--tool-site", default="tcp")
    ap.add_argument("--joints", nargs="+", default=["j1", "j2", "j3"])
    ap.add_argument("--wrist-camera", default="wrist")
    ap.add_argument("--external", nargs="*", default=["observer"])
    ap.add_argument("--object", default="cube")
    ap.add_argument("--jaw-actuators", nargs="*", default=None)
    ap.add_argument("--jaw-joint", default=None)
    ap.add_argument("--vision", choices=("pixel", "record"), default="pixel")
    ap.add_argument("--frames-dir", default=str(ROOT / "logs" / "probe_frames"))
    args = ap.parse_args()

    from probe_mujoco import MuJoCoContext

    ctx = MuJoCoContext(
        args.scene,
        tool_site=args.tool_site,
        joints=args.joints,
        wrist_camera=args.wrist_camera,
        external_cameras=args.external,
        object_body=args.object,
        jaw_actuators=tuple(args.jaw_actuators or ()) or None,
        jaw_joint=args.jaw_joint,
    )
    vision = (
        PixelAgent() if args.vision == "pixel" else RecordingAgent(out_dir=Path(args.frames_dir))
    )
    report = run_probes(
        ctx,
        [
            ReachProbe(heights_m=(0.030, 0.065, 0.100)),
            LookOffsetProbe(at_xy_m=(0.0, 0.09), at_z_m=0.030),
            VisibilityProbe(at_xy_m=(0.0, 0.14), at_z_m=0.030, vision=vision),
        ],
    )
    print(report.describe())
    if isinstance(vision, RecordingAgent):
        out = Path(args.frames_dir) / "records.json"
        vision.save(out)
        print(f"\nframes and questions written to {out}; answer them and the verdicts fill in")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
