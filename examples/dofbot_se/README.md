# The reference body

This profile is the measured identity of a Yahboom DOFBOT SE, the robot the capability layer was
derived from. Every number traces to a measurement on that arm.

| field | value | how it was measured | assumption it killed |
|---|---|---|---|
| `cameras.wrist.fov_deg` | 26.6 | chessboard calibration, RMS 1.06 px | the 90° lens the simulation used |
| `cameras.wrist.roll_deg` | 180 | the cube's image position against FK | the mount being upright |
| `cameras.wrist.look_offset_xy_m` | (0, 62) mm | the camera's axis landing on the table at a vertical pose | "the tool is looking at the cube" |
| `reach_samples` | 175 mm at 10 mm, 150 mm at 65 mm | sweeping a vertical-tool pose until it stops arriving | reach being a single radius, and the pre-grasp being inside it |
| `static_error_deg.j2` | 1.4 | settled pose against commanded pose | commanding a pose reaches it |
| `repeatability_mm` | 15 | repeated moves to the same target | a ±10 mm tolerance being meaningful |
| `actuators.gripper` | 20° open, 140° shut, 11.3 mm travel | servo reads, clamped on the cube | the jaw argument being degrees |
| `actuators.gripper.linkage` | parallel, shortens 20 mm when open | the jaws closing above the cube at the modelled height | the fingers being the length the model says |
| `sensors.grasp_vision` | not observable | the cube fills or leaves the 26.6° field at the grasp height | vision being able to verify a grasp |
| `sensors.fingertip_height` | observable, insufficient | reported success while the cube stayed on the table | height being evidence of a grasp |
| `sensors.jaw_travel` | sufficient | free close 139.66°, blocked 137.13° | position feedback being absent |

<p align="center">
  <img src="../../docs/img/grasp_boundary.gif" alt="this body's capability boundary" width="460">
</p>

<p align="center"><em>This body's boundary: the window band, the reach at the grasp height, and —
dashed — the reach at the approach height, which is the one that fails first.</em></p>

## What this profile makes the planner do

```
grasp_height_bias_m = 0.020        the descent starts 20 mm above the modelled height
see window          = 70 mm        where the cube must be placed
observe_tool_xy     = (0, 104)     the observation pose, because the camera looks 62 mm past it
```

And with a target at 165 mm it refuses:

```
approach point at height 65 mm is outside reach (150 mm) although the grasp below it is inside
```

which is exactly what the hardware did.
