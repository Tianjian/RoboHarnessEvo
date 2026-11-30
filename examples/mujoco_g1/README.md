# The real G1, grasping at a table

The clip is the **vendored MuJoCo Menagerie model** — 43 actuators, the manufacturer's three-finger
hands, the `stand` keyframe. Not a stand-in.

```bash
MUJOCO_GL=egl python examples/mujoco_g1/run.py
```

```
FEASIBLE (unverified): grasp on unitree-g1 -- feasible
UNVERIFIED  datasheet body: this is a plan, not evidence
  flexion 0.25: 0 hand-cube contacts
  flexion 0.35: 2 hand-cube contacts
stopped at flexion 0.35 with 2 contacts
cube rose 1.9 mm
```

![the G1 reaching, closing and lifting](https://github.com/Tianjian/RoboHarnessEvo/raw/main/docs/img/mujoco_g1.gif)

## Three things are true at once, and the clip says all three

1. **The body is real.** The vendored Menagerie model, included unmodified, standing on its own
   legs (the pelvis is welded — balance is a capability this scene does not claim).
2. **The verdict is unverified.** The G1 profile is datasheet: nobody measured a G1 here, so
   `assess()` returns `UNASSESSABLE`, and the run burns that into the frame rather than quietly
   printing a green line. A simulation may be run for a datasheet body; it produces a plan, not
   evidence.
3. **The grasp does not hold.** The fingers find the cube at flexion 0.35 with two contacts, the
   close stops there, and the lift comes up with 1.9 mm of rise — nothing. Two contacts on a 30 mm
   cube from a three-finger hand is a pinch, not a grip, and there is no force control behind the
   position actuators to turn it into one. Recorded, not hidden.

## Bringing the close to contact, and where it stops

The first version guessed a set of flexion angles and closed to them. Two improvements came out of
trying to do better, and both are in the code:

* **The hand is centred, not the wrist.** The wrist sits 2–3 cm behind the palm and the fingers
  spread either side of it, so aiming the wrist at the cube landed the hand beside it. The run now
  measures the hand centre from the model, offsets the target by it, and iterates — so the pads
  straddle the cube.
* **The close stops at the first contact.** Closing to a fixed flexion drove the
  position-controlled fingers *through* the cube and pushed it out of the hand; the contacts
  appeared at 0.45 and were gone by 0.60. Stopping on contact is the three-finger version of
  reading jaw travel, and it is what makes the reported numbers mean something.

What that leaves is honest and unfinished: contact is found at 0.35 with two fingers, and the lift
still slips. A real three-finger grasp of a 30 mm cube needs the thumb to oppose the other two
across opposite faces, which is a grasp-planning problem — not another parameter. Naming it is
better than tuning until a number looks right.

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

## The recording

`docs/img/mujoco_g1.gif` is the clip embedded above; the full-resolution video is
[`docs/img/mujoco_g1.mp4`](../../docs/img/mujoco_g1.mp4) (the real Menagerie model).
