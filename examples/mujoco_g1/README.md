# The real G1, grasping at a table

The clip is the **vendored MuJoCo Menagerie model** — 43 actuators, the manufacturer's three-finger
hands, the `stand` keyframe. Not a stand-in.

```bash
MUJOCO_GL=egl python examples/mujoco_g1/run.py
```

```
FEASIBLE (unverified): grasp on unitree-g1 -- feasible
UNVERIFIED  datasheet body: this is a plan, not evidence
hand closed; fingertips near z=0.746
cube rose 2.7 mm
```

![the G1 reaching, closing and lifting](https://github.com/Tianjian/RoboHarnessEvo/raw/main/docs/img/mujoco_g1.gif)

## Three things are true at once, and the clip says all three

1. **The body is real.** The vendored Menagerie model, included unmodified, standing on its own
   legs (the pelvis is welded — balance is a capability this scene does not claim).
2. **The verdict is unverified.** The G1 profile is datasheet: nobody measured a G1 here, so
   `assess()` returns `UNASSESSABLE`, and the run burns that into the frame rather than quietly
   printing a green line. A simulation may be run for a datasheet body; it produces a plan, not
   evidence.
3. **The grasp does not hold.** The arm reaches the cube, the fingers close on it, and the lift
   comes up with 2.7 mm of rise — nothing. The three-finger hand's flexion angles are a guess, not
   a calibrated grip, and there is no force control behind them. This is recorded, not hidden.

## What was actually wrong before

The first version of this scene put the **table behind the robot**. The G1 faces −y — its `stand`
keyframe hangs the hands at y = −0.24 — and the table sat at y = +0.36. Every reach then demanded
crossing the body, and the IK was blamed for not converging; it was being asked for the impossible.
With the table moved to y = −0.36 the same solver lands the hand at the target to 0.2 mm.

That is the same class of mistake as the DOFBOT demo's over-strict approach: a scene set up wrong,
and the body blamed for it. Both are now in the record.

## Files

| | |
|---|---|
| `assets/g1_with_hands.xml` | the model, from MuJoCo Menagerie, BSD-3 (see `assets/README.md`) |
| `assets/*.STL` | its meshes, decimated 36 MB → 19 MB |
| `scene.xml` | the model + a table + a cube + two cameras + the pelvis weld |
| `check_model.py` | loads the scene and reports what is in it |
