# The MuJoCo grasp fixture — a body with one degree of freedom

Migrated from `examples/demos/mujoco/fixture.py` in the original roboharness: a vertical slide
carrying a parallel jaw over a table, with a 50 mm cube and three fixed cameras. No arm at all.

| | |
|---|---|
| DOF | 1 (a vertical slide) |
| jaw | +/-15 mm of travel per finger |
| reach | a single point, directly under the slide |
| cube | 50 mm |

Its reach is `max_radius_m = 0.0` at every height, which the annulus model expresses exactly:

```
$ evo capability --body examples/slide_gantry/body_profile.json --camera top --target-x 0 --target-y 0.14
INFEASIBLE: target at radius 140 mm exceeds reach 0 mm at grasp height
$ echo $?
2

$ evo capability --body examples/slide_gantry/body_profile.json --camera top --target-x 0 --target-y 0.0
FEASIBLE (unverified): ... target radius 0 mm
```

Two things this example is here to show:

1. **A one-DOF body goes through the same contract as a 23-DOF one.** The capability layer asks
   about windows and radii, not about joint counts, so a gantry and a humanoid are the same kind
   of object to it.
2. **"Reachable" and "useful" are different.** It can reach the point under it and nothing else,
   which is fine for a fixture and fatal for a robot — and the harness says so in one line rather
   than at run time.
