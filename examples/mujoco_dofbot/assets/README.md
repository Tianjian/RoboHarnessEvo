# The DOFBOT SE model

`dofbot_se.xml` comes from the **dofbot-grasp** project (`sim/dofbot_se.xml`), where it was derived
from `dofbot.urdf`: joint origins, axes and limits copied verbatim, STL visuals, the servo-driven
parallel jaw, and the wrist camera at its measured mount.

That matters here more than in most demos: **this is the geometry the profile was measured on.**
The 26.6° field of view, the 57 mm mount offset and the 175 mm reach at grasp height are properties
of this file, so the capability check and the simulation are talking about the same arm.

## What changed on the way in

The visual meshes were decimated to keep the repository a sensible size — 20 000 triangles per
link, down from 19 000–94 000. Collision geometry is primitives and was not touched, so the
physics is identical; only the shading is coarser.

| mesh | before | after |
|---|---|---|
| `link4.STL` | 94 434 tris, 4.7 MB | 20 000 tris, 1.0 MB |
| `link2.STL` | 63 556 tris, 3.2 MB | 20 000 tris, 1.0 MB |
| `base_link.STL` | 64 072 tris, 3.2 MB | 20 000 tris, 1.0 MB |

Total 16 MB → 5.8 MB.

## Licence

Derived from the DOFBOT URDF shipped with the arm's own support material, via the dofbot-grasp
project. The model is included here for reproducibility of the measurements it is compared against.
