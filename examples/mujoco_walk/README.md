# The walking body, and the step it cannot clear

`scene.xml` is a stepper reduced to what the locomotion contract reasons about: a chassis that
advances along a rail, two legs that lift to clear a step, and an obstacle whose height is compared
against the body's step capability before anything moves. The rail stands in for balance, which is
a control problem this example is not about.

```bash
MUJOCO_GL=egl python examples/mujoco_walk/run.py --step-height 0.05    # accepted, walks 2.2 m
MUJOCO_GL=egl python examples/mujoco_walk/run.py --step-height 0.12    # refused, exit 2
```

| step height | capability | verdict |
|---|---|---|
| 50 mm | 60 mm max | **ACCEPTED**, walks the rail and clears it |
| 120 mm | 60 mm max | **REFUSED**, `obstacle 120 mm high exceeds the 60 mm step height` |

![the stepper](https://github.com/Tianjian/RoboHarnessEvo/raw/main/docs/img/mujoco_walk.gif)

The run also refuses a camera that does not see far enough ahead: with a 45° lens at 1 m the
window is 0.83 m, so a body that needs 0.70 m is accepted and one asked for 1.00 m is refused with
both numbers. That is the same check the grasp demo does with a 71 mm window, one dimension larger.

## What the demo does not claim

It does not walk. It advances on a rail, and the legs lift. Anything about gait, balance or
foot placement is outside what this example measures -- and the capability layer never asks about
those, because on this body they are not what decides whether the run is possible.
