# The plan, executed in MuJoCo

`scene.xml` is a cylindrical arm — yaw, a radial slide, a vertical slide, a parallel jaw — built to
the geometry the capability layer reasons about: the tool axis is vertical, the wrist camera is
**26.6°** and sits **57 mm off that axis**, and the fingers lengthen as the jaw closes, the way the
real parallel linkage does.

```bash
MUJOCO_GL=egl python examples/mujoco_grasp/run.py
```

```
FEASIBLE: grasp on cylindrical-demo -- feasible
  see window 71 mm at (0, 140) mm; target radius 140 mm; reach 250 mm at grasp, 250 mm at approach
  grasp_height_bias_m = 0.02
bias 20 mm, camera 26.6 deg -> descent tip 30 mm
measured look offset (0, -57) mm, window 71 mm
cube rose 93.8 mm
```

The run **asks the capability layer first**, on this body's own profile
(`examples/mujoco_grasp/body_profile.json`), and refuses to move if it says no. A demo that skipped
that gate would be showing a plan nobody checked.

![the stages executed](https://github.com/Tianjian/RoboHarnessEvo/raw/main/docs/img/mujoco_grasp.gif)

## What each stage shows, and where its numbers come from

| stage | what happens | the number it uses |
|---|---|---|
| PARK | arm up, jaws open | — |
| OBSERVE | the tool parks **57 mm off the cube**, because the camera looks 57 mm past it | the look offset, **solved** in the scene rather than copied |
| APPROACH | descends to 55 mm above the grasp point | — |
| DESCEND | to `0.010 + 20 mm` — the modelled height **plus the linkage bias** | `gripper.finger_shortens_when_open_m` |
| CLOSE | the fingers lengthen as they close, and the cube blocks them | `linkage: parallel` |
| LIFT | 70 mm up, jaws shut | — |
| VERIFY | the cube rose **94 mm** | — |

Two things are worth watching for:

* **The wrist view goes blank after the approach.** The camera is 57 mm off the tool axis with a
  26.6° field, so once the jaws are around the cube it is no longer in frame. That is not a
  rendering bug; it is the reason the reference robot verifies a grasp with the jaws rather than
  the camera.
* **The descent stops 20 mm above the modelled grasp height.** With the fingers short while open,
  aiming at the modelled height lands them above the cube — which is exactly what the real arm did
  before the bias existed.

## Why a cylindrical arm and not a 3R

The first attempt used a three-link planar arm with a vertical-tool constraint. That constraint
pushed the wrist joint past its limit and made the solver oscillate: a 2R chain with a fixed end
orientation is over-resolved, and the tool stops being vertical exactly where the grasp needs it.
A yaw plus two slides has the geometry the contract assumes by construction, so the demonstration
is about the plan, not about an IK accident.

Recorded to `docs/img/mujoco_grasp.mp4` and `docs/img/mujoco_grasp.gif`.
