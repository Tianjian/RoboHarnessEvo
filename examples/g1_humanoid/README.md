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
