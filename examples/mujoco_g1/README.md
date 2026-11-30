# The G1: the real model, and the work it still needs

Two things live here and they are not the same thing.

**`assets/g1_with_hands.xml`** is the real Unitree G1 from MuJoCo Menagerie — 43 actuators, the
manufacturer's three-finger hands, the `stand` keyframe. It is vendored so the scene runs offline
and so the repository records which body the claims are about. `scene.xml` composes it with a table
and a 30 mm cube, welds the pelvis so the body stands while it reaches, and adds two cameras.

```bash
MUJOCO_GL=egl python examples/mujoco_g1/check_model.py
# nbody 47  njnt 45  nu 43  ncam 2
# right side actuators: 20
```

**The clip below still comes from a reduced body**, not from that model: a five-joint arm with a
parallel jaw, which is enough to show the stages and the `UNASSESSABLE` verdict. Driving all 43
actuators through a grasp is open work — the seven-joint arm's IK does not converge on the table
target from the `stand` keyframe, and the difference between the two is exactly the sort of thing
the ledger in `docs/the-loop.md` exists to record.

The reduced body does not walk either. The profile records the locomotion numbers separately, and
that capability is exercised by `examples/mujoco_walk`.

```bash
MUJOCO_GL=egl python examples/mujoco_g1/run.py
```

```
FEASIBLE (unverified): grasp on unitree-g1 -- feasible
  see window 2101 mm at (0, 300) mm; target radius 300 mm; reach 550 mm at grasp, 550 mm at approach
this body is a datasheet profile, so the verdict above is the honest one
```

The verdict is **UNASSESSABLE**, exit 3, and the run prints that line itself. The G1 can almost
certainly do this; nobody measured this body, and the harness will not lend a number it has not
earned. That is the difference between this scene and the DOFBOT one, where the numbers came from
the hardware.

![the G1 standing at a table and reaching](https://github.com/Tianjian/RoboHarnessEvo/raw/main/docs/img/mujoco_g1.gif)

*Two camera angles on the same run: the body stands at the table, the arm reaches the cube, and the
jaws close beside it rather than on it.*

## What works, and what does not

| stage | state |
|---|---|
| STAND, REACH, DESCEND | work; pose IK reaches the target with the tool vertical |
| CLOSE | the jaws close but do not find the cube |
| LIFT | **does not hold** |

Two causes, both recorded rather than hidden: a five-joint chain cannot always satisfy the
vertical-tool constraint, so the solver falls back to position only and the tool arrives tilted;
and the table was moved to 300 mm because the arm's 380 mm reach could not cross the 420 mm gap the
first layout gave it. Both are mismatches between what the datasheet promises and what the
simulated link lengths deliver — the kind of thing a datasheet profile is supposed to be checked
against, and here it was not, because there was never a real G1 to check it against.

That is the honest status of a datasheet body: **it produces plans, not evidence.**
