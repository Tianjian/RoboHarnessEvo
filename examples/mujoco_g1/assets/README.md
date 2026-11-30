# The Unitree G1 model

`g1_with_hands.xml` and its meshes are the **MuJoCo Menagerie** model of the Unitree G1 — 43
actuators, the manufacturer's three-finger hands, and the `stand` keyframe the Menagerie ships.

This is the same model the original roboharness demos load through `robot_descriptions`, which
fetches it from Menagerie at run time. It is vendored here so the scene runs offline and so the
repository records exactly which body the claims are about.

## What changed on the way in

* The visual meshes were decimated to 12 000 triangles each, 36 MB → 19 MB. Collision meshes and
  the kinematic tree are untouched.
* `file="assets/…"` became `file="…"` and the scene sets `meshdir="assets"`, because MuJoCo resolves
  mesh paths relative to the including file.

## Licence

BSD-3-Clause, Copyright (c) 2016-2023 HangZhou YuShu TECHNOLOGY CO.,LTD. (Unitree Robotics), via
MuJoCo Menagerie. The original `LICENSE` is kept beside the model as `LICENSE.unitree`.
