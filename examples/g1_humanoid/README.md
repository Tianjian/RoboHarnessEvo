# G1 humanoid — the body that fully meets the task

Migrated from the original roboharness demos (`examples/demos/g1/wbc_reach.py`), where the robot
is loaded from MuJoCo Menagerie through `robot_descriptions` and driven by whole-body IK. It is
here as the control case: a commercial humanoid, described by its manufacturer, comfortably inside
its own workspace.

| | |
|---|---|
| DOF | 23 |
| reach | 0.55 m at table height (public specification) |
| repeatability | ~1 mm (public specification) |
| cameras | fixed overhead and side, full workspace |

**Everything here is `datasheet`, and `reach_samples[].measured` is `false`.** That distinction is
the point of the example:

```
$ evo capability --body examples/g1_humanoid/body_profile.json --target-x 0 --target-y 0.4 \
                 --observe-height 1.5 --camera overhead
FEASIBLE (unverified): grasp on unitree-g1 -- feasible
  note: reach comes from datasheet sources, not from this body: a feasible answer here is a
        hypothesis until somebody runs the probe
$ echo $?
3
```

Exit `3`, not `0`. The body can almost certainly do it — but nobody has measured *this* body, so
the harness reports `UNASSESSABLE` rather than lending a number it has not earned. On a
well-described platform that only means "run the probe once"; on a cheap arm it is usually the
difference between a working plan and a plausible one.

This is also why the original harness could stay green for so long: its bodies came with accurate
descriptions, so the description was never the variable.

<p align="center">
  <img src="../../docs/img/traverse_boundary.gif" alt="the lookahead requirement growing past the camera's reach" width="460">
</p>

<p align="center"><em>Walking: the lookahead it needs to react grows past the 2.1 m of path its
camera covers, and the harness refuses with both numbers.</em></p>

## The same body, walking

The locomotion demos in the original project (`examples/demos/g1/lerobot_locomotion.py`,
`examples/demos/sonic/locomotion.py`) drive this same G1 with GR00T and GEAR-SONIC controllers. On
a walking task the contract asks different questions through the same interface:

| question | grasping | walking |
|---|---|---|
| can it get there? | reach radius at the grasp height | walking range, and the time budget |
| what is in the way? | the pre-grasp point above the target | step height, against what is on the path |
| can it perceive it? | the 70 mm observation window | a corridor: how far ahead the camera sees |

```
$ evo traverse --body examples/g1_humanoid/body_profile.json --goal-x 0 --goal-y 8
FEASIBLE (unverified) ... distance 8 m, window 2.10 m, step height 100 mm -- exit 3

$ evo traverse --body examples/g1_humanoid/body_profile.json --goal-x 0 --goal-y 8 \
               --obstacle 0,4,0.18
INFEASIBLE ... obstacle 180 mm high at (0.00, 4.00) exceeds the 100 mm step height -- exit 2

$ evo traverse --body examples/g1_humanoid/body_profile.json --goal-x 0 --goal-y 8 \
               --lookahead 3.0
INFEASIBLE ... the camera covers 2.10 m of path, less than the 3.00 m needed to react at
2.0 m/s -- it would walk blind into whatever it cannot see -- exit 2
```

The last one is the generalization this example exists for. On the arm, the window was **70 mm of
desk** and the failure was "the cube is not in frame". Here the window is **2.1 m of path** and the
failure is "it cannot see far enough ahead to stop". Same question, one dimension larger:

> how much of the world does this body's sensing actually cover, and is that enough for the speed
> it moves at?

