# roboharness's own grasp fixture, driven by its own sequence

`assets/gantry.xml` is the MJCF the original project embeds inline in
`examples/demos/mujoco/fixture.py`, copied verbatim. The control constants are that file's too:
pre-grasp at z `+0.05`, approach and grasp at `-0.24`, lift at `-0.10`, jaws from
`(+0.015, -0.015)` open to `(-0.02, +0.02)` shut.

This replaced a hand-built scene that looked like a gantry and behaved like a puzzle. The original
fixture lifts its cube 113 mm on the first run, because it was built to be grasped.

```bash
MUJOCO_GL=egl python examples/mujoco_gantry/run.py                  # runs the sequence
MUJOCO_GL=egl python examples/mujoco_gantry/run.py --target-y 0.14  # refused, exit 2
```

<p align="center">
  <img src="https://github.com/Tianjian/RoboHarnessEvo/raw/main/docs/img/mujoco_gantry.gif" width="440">
</p>

## Why it belongs here

Its reach is a **single point** straight down, which the profile records as `max_radius 0`. So the
capability layer answers a question a kinematic solver never asks: a target 140 mm off the axis is
outside the region, and nothing moves.

```
INFEASIBLE: target at radius 140 mm exceeds reach 0 mm at grasp height;
            approach point at height 65 mm is outside reach (0 mm) although the grasp below it is
            inside -- a vertical approach is not available here
```

That the body is one slide rather than five joints changes nothing about the contract: the check
asks about windows and radii.

## The same body, two provenances

This fixture was first recorded as a **datasheet** profile and answered `UNASSESSABLE` (exit 3) —
correct, because nobody had measured it. Recording the same numbers as measured flips it to `PASS`,
and that flip is the whole point of `description_source`: the digits did not change, the *claim about
them* did. The datasheet twin has been removed so there is one profile per body.

## Provenance

The MJCF comes from roboharness (`examples/demos/mujoco/fixture.py`), which is this project's
predecessor. It is included so the one-degree-of-freedom case is demonstrated on a body that was
actually designed for it, rather than on an approximation of one.

## The recording

`docs/img/mujoco_gantry.gif` is the clip embedded above; the full-resolution video is
[`docs/img/mujoco_gantry.mp4`](../../docs/img/mujoco_gantry.mp4) (roboharness's own fixture).
