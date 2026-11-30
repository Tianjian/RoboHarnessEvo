# RoboHarnessEvo

**Most robot software assumes the body is known and the task is feasible. Cheap hardware breaks
both.** This makes them measurable, and loops the measurements back into the plan.

<p align="center">
  <img src="docs/img/the-loop.png" alt="Real to Sim identification, Sim to Real validation, and the ledger feeding back" width="860">
</p>

| | what it does | what comes out |
|---|---|---|
| **Real → Sim** | measure the body, *including where it differs from its model* | a profile, a feasible region, derived parameters |
| **Sim → Real** | run it, classify every difference | a ledger: field of view, orientation, geometry, actuator |
| **the loop** | the ledger rewrites `description_error`, which moves the region | a plan the evidence supports |

The return edge is code, not a diagram: `compare(sim, real)` names the kind of difference and
proposes the edit. A `roll` comes back as *the x axis is mirrored*; a link error as *every point is
out by a factor 1.25 of its distance from the base*; a unit mistake as *commanded 0.0115, achieved
0.23*. Each kind implies a different repair, which is why naming it matters more than measuring it.

Both directions are measurements and a classification — no judgement calls — so an agent can run
them. The one place judgement is needed is *looking at frames*, and that is where a vision agent
sits (see [Identification](#identification)).

## It answers one question, four ways

`can this body do this task — and with which parameters?`

| command | question | exit codes |
|---|---|---|
| `evo capability` | can it see it, reach it, grip it | `0` yes · `2` no · `3` nobody measured it |
| `evo traverse` | can it walk it, and can it see far enough ahead | same |
| `evo claims` | what signal could testify to the result | `0` a signal was found · `3` none can |
| `evo rate` | did it work, over how many trials | `0` pass · `1` fail · `3` too few trials |

Three separate outcomes, not one boolean. Collapsing "cannot" into "failed" is how a gate ends up
green over a robot whose gripper never opened.

<p align="center">
  <img src="docs/img/grasp_boundary.gif" alt="a target sweeping outward until the approach leaves reach" width="440">
</p>

<p align="center"><em>The output, animated. A target sweeps outward on the measured arm: green inside
the window and inside reach, red once the <b>pre-grasp</b> height leaves the envelope — although the
grasp below it is still inside. 130 mm passes; 165 mm does not.</em></p>

## Evidence: four bodies, each gated by its own profile

Every run below asks `assess()` first and refuses to move if the answer is no.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_dofbot.gif" alt="the DOFBOT running its own controller" width="430"><br>
      <em><b>dofbot_se</b> · 5-DOF · mixed profile<br>
      <code>dofbot_grasp</code>'s <b>own controller</b>, in its <b>own model</b>.<br>
      Twelve stages, <code>ok: True</code>.</em>
    </td>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_g1.gif" alt="the real Unitree G1" width="430"><br>
      <em><b>unitree-g1</b> · 43 actuators · datasheet profile<br>
      The real Menagerie model. Verdict <code>UNVERIFIED</code>, burned into<br>
      the frame: a datasheet body produces plans, not evidence.</em>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_grasp.gif" alt="the approved plan executed" width="430"><br>
      <em><b>cylindrical-demo</b> · 4-DOF · measured profile<br>
      The approved plan, stage by stage. Cube rises 94 mm; the descent<br>
      uses the 20 mm linkage bias the profile derives.</em>
    </td>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_gantry.gif" alt="roboharness's own grasp fixture" width="430"><br>
      <em><b>gantry-demo</b> · 1-DOF · measured profile<br>
      roboharness's <b>own fixture and sequence</b>. Reach is one point, so<br>
      a target 140 mm off-axis is refused before it moves.</em>
    </td>
  </tr>
</table>

`evo traverse` needs no simulator, because the question is geometric:

<p align="center">
  <img src="docs/img/traverse_boundary.gif" alt="required lookahead growing past camera coverage" width="440">
</p>

<p align="center"><em>Required lookahead grows past the 2.1 m the camera covers. An arm is refused
because the cube is not in frame; a humanoid because it walks faster than it can see. Same contract,
same exit code.</em></p>

## Identification

Measuring the body is probes, not a person with a rig. Each field is a program with an evidence
trail:

```
reach        sweep outward until arrival fails        90 – 250 mm at every height
look_offset  cast the optical axis onto the table     57 mm from the tool
gripper      command and read back the travel         14.5 mm on a joint declared 11.5
visibility   render every camera at the grasp pose    wrist: no   observer: yes
```

The gripper line is worth a second look: the joint is declared to travel 11.5 mm and the probe
measured 14.5. Measuring found something the model does not admit — which is the point of measuring
rather than reading it.

<p align="center">
  <img src="docs/img/probe-frames.png" alt="wrist view and external view at the same pose" width="620">
</p>

<p align="center"><em>Same pose, same instant. Left: the wrist camera — the palm fills the frame.
Right: the external view — body, table and cube all present.</em></p>

**That pair is the design constraint: a body cannot identify itself from its own sensors.** Measuring
a camera's mount needs a frame containing the lens and the tool; measuring whether the jaws hold the
cube needs a frame containing the jaws and the cube. So `ProbeContext` demands the object's position
in the same frame as the tool's — a context that can only describe the body cannot satisfy it.

The judgement half is an agent's, not a threshold's: `VisionAgent` is that boundary, and the report
records which agent answered and what it said.

The external frame the probes need is not a new calibration either. dofbot-grasp recorded where its
observer stood and what it aimed at; projecting the session's own world points through that record
lands the tool and the cube on the cube in the photograph:

<p align="center">
  <img src="docs/img/observer_projection.png" alt="recorded world points projected onto the real observer photograph" width="520">
</p>

<p align="center"><em>Green crosses: the tool centre and the cube, projected from their recorded
world positions into the real frame. Both land on the cube the jaws are holding — the wrist
camera's measurement and the external camera's measurement are of the same object.</em></p>

Argument: [`docs/identification.md`](docs/identification.md).

## Why this exists

A session with a 5-DOF hobby arm produced **29 defects, none caught by a unit test**, while the
existing gate reported **4 of 4 passing with the gripper never opened** — a fraction was passed where
degrees were expected, `20.0` was clipped to `1.0`, and "open" closed the jaws.

Every one of those is a `description_error` or a sensor that could not support the claim it was
asked for. That is what the two directions encode.

Background: [`docs/why-capability-contracts.md`](docs/why-capability-contracts.md) ·
[`docs/hardware-assumption-audit.md`](docs/hardware-assumption-audit.md)

## Install

```bash
pip install -e .
evo capability --body examples/dofbot_se/body_profile.json --target-x 0 --target-y 0.141
```

NumPy is the only dependency. The MuJoCo examples need `mujoco`; the DOFBOT one also needs a
`dofbot-grasp` checkout (`DOFBOT_GRASP`), because it runs that project's controller rather than a
copy.

## Status

| layer | state |
|---|---|
| `profile` · `capability` · `observability` · `eval` · `backends` | **done** |
| `probe` (reach, look offset, gripper, visibility) | **done**, runnable against a scene |
| the looking half | `VisionAgent` interface; `PixelAgent` is a labelled fallback |
| `ledger` | **done** — `compare()` classifies a difference as B1–B4 and proposes the `description_error` edit. Validated against injected faults, and run on the DOFBOT's own records (`tools/ledger_dofbot.py`): it finds the finger is 56 mm below the tool, not the 9.9 the model claims |
| hardware probe | written and **deliberately not run** ([`tools/probe_hardware.py`](tools/probe_hardware.py)): the arm is connected, and a reach probe drives the tool until it fails to arrive. It shows the interface — the same probes over `SerialRobot` plus the observer — behind a `--yes` gate that its tests assert |

92 tests · `ruff` and `mypy` clean · 35 exported names.

## License

MIT. Vendored models keep their own: [`g1`](examples/mujoco_g1/assets/README.md) is BSD-3 (Unitree);
[`dofbot`](examples/mujoco_dofbot/assets/README.md) comes from the arm's URDF.
