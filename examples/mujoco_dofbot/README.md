# The DOFBOT SE, simulated to its own measured profile

`scene.xml` is the DOFBOT SE as `examples/dofbot_se/body_profile.json` describes it: five joints, a
parallel jaw, a 26.6° camera 57 mm off the tool axis, and link lengths chosen so the reach at grasp
height matches the measured 175 mm.

```bash
MUJOCO_GL=egl python examples/mujoco_dofbot/run.py
```

```
FEASIBLE: grasp on dofbot-se -- feasible
  see window 70 mm at (0, 140) mm; reach 175 mm at grasp, 150 mm at approach
  grasp_height_bias_m = 0.02
measured look offset (0, 62) mm, linkage bias 20 mm
```

The look offset is **measured from the scene**, not copied from the profile: the run drives the arm
to a pose, casts the wrist camera's axis onto the table, and prints `(0, 62) mm` — the same number
the real arm produced. That check is the cheapest way to catch a camera mounted backwards, which
is exactly the bug the hardware session spent a day on.

![the DOFBOT simulated to its measured profile](https://github.com/Tianjian/RoboHarnessEvo/raw/main/docs/img/mujoco_dofbot.gif)

*Left: the observer camera. Right: the same moment from above, where the jaws and the cube are
visible side by side.*

## What works, and what does not

| stage | state |
|---|---|
| OBSERVE 62 mm off the cube | works; the same geometry the real arm needed |
| APPROACH, DESCEND | works; `solve_ik` reaches the target to 0.2 mm with the tool vertical |
| CLOSE | the jaws contact the cube and stop short of full travel |
| LIFT | **does not hold.** The cube slips. |

The lift failure is a real result, not a bug left in: this scene models rigid finger blocks, while
the real gripper is a parallel linkage whose fingers lengthen as they close, with rubber pads. The
two-stage solve that made the real grasp work — start 20 mm high, let the fingers extend into the
grasp — is precisely what is missing here. That difference belongs in the mismatch ledger as a B3
entry, and the honest reading is that this scene is not yet faithful enough to reproduce the
hardware's success.

The executed, verified grasp in this project is the cylindrical arm's
(`examples/mujoco_grasp`, cube rises 94 mm), where the linkage is modelled.
