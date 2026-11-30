# The DOFBOT SE, using the URDF-derived model

`assets/dofbot_se.xml` is the model from the **dofbot-grasp** project, derived from the arm's own
URDF: joint origins, axes and limits verbatim, STL visuals, the servo-driven parallel jaw and the
wrist camera at its measured mount. It is the same geometry the profile was measured on, so the
capability check and the simulation describe one arm rather than two approximations of it.

The hand-built scene the example started with is gone; see `assets/README.md` for what the meshes
went through on the way in (decimated 16 MB → 5.8 MB, collision geometry untouched).

```bash
MUJOCO_GL=egl python examples/mujoco_dofbot/run.py
MUJOCO_GL=egl python examples/mujoco_dofbot/run.py --radius 0.162   # what the hardware hit
```

```
FEASIBLE: grasp on dofbot-se -- feasible
  see window 70 mm at (0, 140) mm; reach 175 mm at grasp, 150 mm at approach
  grasp_height_bias_m = 0.02
measured look offset (0, 62) mm, linkage bias 20 mm
```

The look offset is **measured from the model**, not copied from the profile: the run drives the arm
to a pose, casts the wrist camera's axis onto the table and prints `(3, 57) mm` — the mirror of the
62 mm the real arm produced. That check is the cheapest way to catch a camera mounted backwards,
which is exactly the bug the hardware session spent a day on.

## The refusal the hardware produced, reproduced

Run it with the cube at 162 mm, where the real arm failed:

```
$ ... --radius 0.162
INFEASIBLE: grasp on dofbot-se -- approach point at height 65 mm is outside reach (150 mm)
although the grasp below it is inside -- a vertical approach is not available here
```

Same profile, same inversion, same exit code 2 — and this time nothing moves.

![the DOFBOT simulated to its measured profile](https://github.com/Tianjian/RoboHarnessEvo/raw/main/docs/img/mujoco_dofbot.gif)

*Left: the observer camera. Right: the same moment from above, where the jaws and the cube are
visible side by side.*

## What works, and what does not

| stage | state |
|---|---|
| OBSERVE 62 mm off the cube | works; the same geometry the real arm needed |
| APPROACH, DESCEND | works; `solve_ik` reaches the target to 0.2 mm with the tool vertical |
| CLOSE | the jaws contact the cube and stop short of full travel |
| LIFT | **does not hold.** The jaws contact the cube (closed 6.7 mm of 11.5) and it does not rise. |

The lift failure is a real result, not a bug left in. The model's jaws are prismatic slides chosen
for parallel motion, so they keep their length; the real linkage shortens while open and lengthens
as it closes. With the tool held vertical this arm also runs out of vertical travel around 60 mm, so
the approach and lift are solved without the vertical constraint. Both belong in the mismatch ledger
as B3 entries, and the honest reading is that the model is faithful to the geometry and not yet to
the grip.

The executed, verified grasp in this project is the cylindrical arm's
(`examples/mujoco_grasp`, cube rises 94 mm), where the linkage is modelled.
