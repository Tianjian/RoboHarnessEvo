# The DOFBOT SE: the shipped controller, in its own model

This is not a reimplementation. The run imports `dofbot_grasp.controller.grasp_task` — the sequence
the arm executes on hardware — and drives it through `dofbot_grasp.hardware.SimRobot`, the
simulator backend written for that controller. The model is the URDF-derived `assets/dofbot_se.xml`
from the same project, and the numbers the capability layer checks were measured on that arm.

So three things are the same object rather than three approximations of one: **the controller, the
body, and the profile.**

```bash
DOFBOT_GRASP=/path/to/dofbot-grasp MUJOCO_GL=egl python examples/mujoco_dofbot/run.py
```

The checkout is looked for beside this project by default. It is a run-time dependency of the demo,
not of the package: `roboharness_evo` itself needs only NumPy.

## What one run produces

```
FEASIBLE: grasp on dofbot-se -- feasible
  see window 70 mm at (0, 141) mm; target radius 141 mm; reach 175 mm at grasp, 150 mm at approach
  grasp_height_bias_m = 0.02

stages: PARK -> OBSERVE -> WATCH -> CENTRE -> MEASURE -> ALIGN -> APPROACH -> DESCEND
     -> CLOSE -> LIFT -> VERIFY -> HOLD
  ok: True
  measured: {'x': 0.0015, 'y': 0.1403, 'yaw': -0.0038, 'iou': 0.957}
```

The gate comes first: if `assess()` says the target is outside the window or outside reach, the
controller is never called and the run exits 2. Move the seed to 165 mm and that is exactly what
happens — the same inversion the hardware hit, `approach point at height 65 mm is outside reach
(150 mm) although the grasp below it is inside`.

## The recording view

One camera, composed for the frame: the arm's full height, the cube and the table edge all fit at
GIF size. It is added in `assets/scene_run.xml`, which includes the vendored model unmodified.

The model ships two cameras of its own and neither is right for this:

* `overview` is calibrated against the real bench, so it is the reference frame for comparing a
  render with a photograph — but it is a low, oblique view that crops the arm at the top.
* `wrist_cam` renders **black** in a plain MuJoCo render, because the mount sits inside the palm
  geometry; the controller gets usable frames from it through the project's `RealCamera` path,
  which applies the measured intrinsics and distortion. And at the grasp height it sees the jaws
  and nothing else, which is the reason the controller verifies with jaw travel at all.

## Why the earlier scene was wrong

The first version of this demo reimplemented the flow with its own IK: a hard vertical-tool
constraint, an exact position at the approach height, 6 mm tolerance. The real controller does
none of that — `_ik_approach` asks only that the fingertip clear 35 mm and land within **45 mm**
of the target, because the descent is where the position has to be right. Reimplementing the flow
therefore replaced a working strategy with a stricter one that failed, and then blamed the body for
it.

That is the failure mode this whole package is about, committed by the demo that was supposed to
illustrate it. The fix is not a better copy; it is to stop copying.

## Assets

`assets/dofbot_se.xml` and its meshes are from the dofbot-grasp project, decimated 16 MB → 5.8 MB
for repository size; collision geometry untouched. See `assets/README.md`.

## The recording

`docs/img/mujoco_dofbot.gif` is the clip embedded above; the full-resolution video is
[`docs/img/mujoco_dofbot.mp4`](../../docs/img/mujoco_dofbot.mp4) (the shipped controller).
