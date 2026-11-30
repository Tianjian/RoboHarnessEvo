# RoboHarnessEvo — capability contracts for robots that do not fully meet the task

**The harness this grew out of judges a change: it compares a run against a blessed baseline and
asks whether anything got worse. That question presumes the robot already satisfies the task.
Most cheap robots do not.**

For them the first question is different, and until it has an answer every green gate is
decoration:

```
can this body do this task at all -- and with which parameters?
```

RoboHarnessEvo answers that before anything is executed, and refuses to score a claim the body's
sensors cannot support.

```
evo capability  →  pass | infeasible | unassessable   can it see it, reach it, grip it
evo claims      →  selected signal                    what could testify to the result
evo rate        →  verdict with interval              did it work, over how many trials
evo traverse    →  the same, for a walking body       can it walk it, and can it see enough
```

Every one of those exits with a distinct code — `0` pass, `1` fail, `2` infeasible, `3` could not
be assessed — so a pipeline can tell "the body cannot do this" from "it tried and failed" from
"nobody measured it".

<p align="center">
  <img src="docs/img/grasp_boundary.gif" alt="the target sweeping outward until the approach is out of reach" width="460">
</p>

<p align="center"><em>A target sweeping outward on the measured arm. Green inside everything,
red once the <b>pre-grasp</b> height leaves the reach envelope — even though the grasp below it is
still inside. 130 mm passes; 165 mm does not.</em></p>

## Why this exists

A real session with a 5-DOF hobby arm produced **29 defects, and not one of them was caught by a
unit test.** Every one came from looking at an image, measuring a number on the body, or a
parameter check that refused a value instead of clamping it. Meanwhile the existing gate reported
**4 of 4 passing while the gripper never opened** — a fraction was passed where degrees were
expected, `20.0` was silently clipped to `1.0`, and "open" closed the jaws.

Three things that session proved, and that this package encodes:

1. **"Cannot do it" is a first-class result.** Not a failure, not an error: a finding, with a
   reason and a region. It exits `2`, distinctly from `1` (failed) and `3` (could not assess).
2. **A threshold that does not come from the body is a coin flip with a comment.** On a robot
   with 15 mm repeatability and a ±10 mm mechanical tolerance, `<= 10.0` decides nothing. Here a
   threshold records its source, and a rate carries a confidence interval.
3. **A claim with no signal behind it is not a claim.** A fingertip that rose 98 mm reported
   success while the cube sat on the table. Jaw travel — free close 139.66°, blocked 137.13° —
   was the only signal that could testify.

## Quick start

```bash
pip install -e .
python -m roboharness_evo.cli capability \
    --body examples/dofbot_se/body_profile.json --observe-tool-y 0.104 --target-x 0 --target-y 0.141
```

```
FEASIBLE: grasp on dofbot-se -- feasible
  see window 70 mm at (0, 166) mm; target radius 141 mm; reach 175 mm at grasp, 150 mm at approach
  grasp_height_bias_m = 0.02
  repeatability_mm = 15
  note: parallel linkage: the descent starts 20 mm above the modelled height
  note: repeatability 15 mm sets the tolerance floor; a tighter assertion than that is noise
```

Move the target to 165 mm and it refuses, with the reason the hardware actually produced:

```
INFEASIBLE: grasp on dofbot-se -- approach point at height 65 mm is outside reach (150 mm)
although the grasp below it is inside -- a vertical approach is not available here
$ echo $?
2
```

That inversion — *the grasp is reachable, the pre-grasp above it is not* — is the kind of fact a
kinematic solver never reports and a capability check must.

## Three bodies, one contract

| body | DOF | described by | verdict at a workable target | why |
|---|---|---|---|---|
| `dofbot_se` | 5 | **measured** | `PASS` (exit 0) | reach and camera measured on the arm |
| `unitree-g1` | 23 | datasheet | `UNASSESSABLE` (exit 3) | nobody ran the probe on *this* body |
| `mujoco-grasp-fixture` | 1 | datasheet | `UNASSESSABLE` (exit 3) | reaches one point, directly under the slide |

The humanoid and the gantry come from the original roboharness demos
(`examples/demos/g1/wbc_reach.py`, `examples/demos/mujoco/fixture.py`). They are here to show the
contract does not assume a 5-DOF arm: it asks about observation windows and reach radii, so a
humanoid and a one-axis slide are the same kind of object to it. What separates them is not their
size, it is whether anybody measured them.

```bash
# the measured arm, at a target it can work with
evo capability --body examples/dofbot_se/body_profile.json --observe-tool-y 0.104 --target-x 0 --target-y 0.141
#   FEASIBLE ... exit 0

# the same arm, 24 mm further out: the grasp is reachable, the ascent above it is not
evo capability --body examples/dofbot_se/body_profile.json --observe-tool-y 0.104 --target-x 0 --target-y 0.165
#   INFEASIBLE ... exit 2

# the humanoid, from datasheet numbers only
evo capability --body examples/g1_humanoid/body_profile.json --camera overhead \
               --observe-height 1.5 --target-x 0 --target-y 0.40
#   FEASIBLE (unverified) ... exit 3
```

## The idea: a loop an agent can run

Robots are usually programmed by changing the controller and re-running until it works. That
assumes two things that cheap hardware breaks: **the body is known**, and **the task is feasible**.
This project makes both of them measurable instead of assumed.

<p align="center">
  <img src="docs/img/the-loop.png" alt="Real to Sim identification, Sim to Real validation, and the ledger that feeds back" width="780">
</p>

* **Real → Sim (identification).** Measurements become a `BodyProfile`, including
  `description_error` — how far the hardware is from its model — and `sensors`, which say whether a
  signal can support a claim at all.
* **Sim → Real (validation).** The capability layer decides what the body can do and derives the
  parameters; the plan runs in simulation, then on the body; a ledger records the mismatch by class
  (field of view, orientation, geometry, actuator).
* **The loop closes** when the ledger is written back into `description_error`, which moves the
  capability region, which changes which scenarios are worth programming.

The agent's role is to drive both loops: write the probes, read the failures, classify them, update
the profile, and **generate the task scenarios from the feasible region** rather than from a wish.
"Automatic programming" here means something specific — a plan is only generated inside the region
the evidence supports.

Full argument: [`docs/the-loop.md`](docs/the-loop.md).

## One simulation per configuration

Each example body has a MuJoCo scene for the stages that body actually has, and each run asks the
capability layer before it moves.

| body | scene | stages | what the clip shows |
|---|---|---|---|
| `cylindrical-demo` (4 DOF) | `examples/mujoco_grasp` | PARK → OBSERVE → APPROACH → DESCEND → CLOSE → LIFT → VERIFY | the approved plan executed; the cube rises 94 mm |
| `gantry-demo` (1 DOF) | `examples/mujoco_gantry` | — | the **refusal**: a target 140 mm off a slide that reaches one point |
| `stepper-demo` (walking) | `examples/mujoco_walk` | STAND → WALK → STEP → GOAL | a 50 mm step cleared, a 120 mm step refused |
| `dofbot_se` (5 DOF) | `examples/mujoco_dofbot` | the shipped flow: PARK → … → HOLD | **runs `dofbot_grasp`'s own controller** in its own model; `ok: True` |
| `unitree-g1` (43 actuators) | `examples/mujoco_g1` | STAND → REACH → DESCEND → CLOSE → LIFT | the **real Menagerie model**; contact-driven close, grip still slips |

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_dofbot.gif" alt="the DOFBOT simulated to its measured profile" width="440"><br>
      <em><b>dofbot_se</b> — simulated to its own measured profile.<br>
      Observe 62 mm off the cube, approach, descend, close.<br>
      The lift slips: this scene models rigid fingers.</em>
    </td>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_g1.gif" alt="the G1 standing at a table and reaching" width="440"><br>
      <em><b>unitree-g1</b> — the real Menagerie model, 43 actuators.<br>
      Its datasheet profile is <code>UNASSESSABLE</code>, and the frame says so.<br>
      It reaches and closes; the grip does not hold.</em>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_gantry.gif" alt="the gantry refusing a target off its axis" width="440"><br>
      <em><b>gantry-demo</b> — one degree of freedom, so its reach is a point.<br>
      A target 140 mm off the axis is refused and nothing moves.</em>
    </td>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_walk.gif" alt="the stepper clearing a step within its capability" width="440"><br>
      <em><b>stepper-demo</b> — a 50 mm step against a 60 mm capability is cleared;<br>
      120 mm is refused with both numbers on screen.</em>
    </td>
  </tr>
</table>

## The plan, executed

The capability layer says what a body can do. `examples/mujoco_grasp/` runs the plan it approves on
a simulated body built to the same geometry — vertical tool axis, 26.6° camera 57 mm off that axis,
fingers that lengthen as the jaw closes:

<p align="center">
  <img src="docs/img/mujoco_grasp.gif" alt="the plan executed in MuJoCo, stage by stage" width="720">
</p>

<p align="center"><em>PARK → OBSERVE → APPROACH → DESCEND (+20 mm linkage bias) → CLOSE → LIFT →
VERIFY. The cube rises 94 mm. The wrist view goes blank once the jaws are around it, which is why
the grasp is verified from the jaws.</em></p>

The numbers in that run are the profile's: the 20 mm bias is
`gripper.finger_shortens_when_open_m`, the 57 mm parking offset is solved from the scene, and the
verification is the jaw travel. Nothing is tuned for the demo.

## Walking, through the same contract

The G1 also carries locomotion numbers, because the original project drove it walking (GR00T and
GEAR-SONIC demos). The contract asks the same kind of question one dimension larger:

| | grasping | walking |
|---|---|---|
| can it get there | reach radius at the grasp height | range and time budget |
| what is in the way | the pre-grasp point above the target | step height against the path |
| can it perceive | a **70 mm** observation window | a **2.1 m** corridor of path |

<p align="center">
  <img src="docs/img/traverse_boundary.gif" alt="the lookahead requirement growing past what the camera covers" width="460">
</p>

<p align="center"><em>The same idea one dimension larger: the lookahead a walking robot needs grows
past the 2.1 m its camera covers, and the verdict turns red.</em></p>

```bash
evo traverse --body examples/g1_humanoid/body_profile.json --goal-x 0 --goal-y 8 \
             --lookahead 3.0
# INFEASIBLE: the camera covers 2.10 m of path, less than the 3.00 m needed to react at
#             2.0 m/s -- it would walk blind into whatever it cannot see        (exit 2)
```

An arm gets `INFEASIBLE` because the cube is not in frame; a humanoid gets it because the step is
taller than its legs or the path is longer than its sight. The interface does not change.

<p align="center">
  <img src="docs/img/checks.png" alt="the four checks in order" width="720">
</p>

## The four pieces

### `body/profile.py` — what the body is

`BodyProfile` is measured data, including the two fields the original harness had no place for:

* **`description_error`** — how far the real hardware is from its model. Fingers 45 mm short, a
  palm the fingers passed through, a mount rotated 180°, a j2 that sits 1.4° low. A plan that is
  right in the model and wrong on the body fails *here*, visibly, instead of at run time.
* **`sensors`** — not "is there a camera" but "can this signal support this claim", each with a
  reason. `jaw_travel`: sufficient. `grasp_vision`: not observable at the grasp height.
  `fingertip_height`: observable and insufficient — it was a false positive.

### `body/capability.py` — can it do the task

Computes the region a target may occupy: the observation window (a 26.6° lens 149 mm up sees
**70 mm**), the reach at the grasp height and — separately — at the approach height, and the
target's place among them. Infeasible reports come with numbers, not adjectives.

### `body/observability.py` — what may be claimed

```python
claim = resolve_claim(
    "the cube is held",
    [
        SignalSpec("grasp_vision", observable=False, why="the cube fills or leaves the field here"),
        SignalSpec("fingertip_height", observable=True, sufficient=False, why="false positive"),
        SignalSpec("jaw_travel", observable=True, sufficient=True, why="blocked 2.5 deg short"),
    ],
)
```

No usable signal raises `UnassessableClaim`. The verdict is `UNASSESSABLE`, not `PASS` — the
distinction the old harness could not make.

### `eval/` — verdicts, thresholds, rates

`Verdict` gains `INFEASIBLE` and `UNASSESSABLE`, each with its own exit code.
`Threshold` is `Fixed`, `Derived` (from the profile, carrying its source) or `Rate`.
`DistributionVerdict` reports a rate with a Wilson interval, because ten trials at 15 mm
repeatability cannot support a point estimate.

## Backends

`backends/device.py` is the interface **a real arm can actually implement** —
`connect / read_state / command / capture / reset`. The simulator-only operations
(`step`, `save_state`, `restore_state`) live in a separate `SimulatorExtras` protocol, because the
old single protocol was simulator-shaped and made "run this on hardware" inexpressible rather than
merely unimplemented.

`backends/serial_bus.py` carries the three timing rules the hardware demanded: never read inside
the write guard (it cancels the move), never sleep-then-read (the arm is still moving), and
discard the first reply after idle. `SettleGuard` watches every degree of freedom including the
jaw, so a lift cannot begin while the fingers are still closing.

## What is deliberately not here

* **No general robot abstraction.** Half of those 29 defects *were* the differences. The
  abstraction belongs in a profile, not in a common denominator.
* **No simulator.** Fidelity is another project's problem; this one is about the contract around
  the body.
* **No claim of a grasp rate.** The reference body proved one verified grasp; a rate needs trials
  this package does not run.

## Status

v0.1 ships the decision layers, not the measurement ones:

| layer | state |
|---|---|
| `body/profile.py` | done — the body as data, including `description_error` and `sensors` |
| `body/capability.py` | done — grasp and traverse feasibility, with the regions that decided it |
| `body/observability.py` | done — refuses claims no signal can support |
| `eval/` | done — `INFEASIBLE`/`UNASSESSABLE` verdicts, derived thresholds, rates with intervals |
| `backends/` | done — a device protocol an arm can implement, and a guarded serial backend |
| **`body/probe.py`** | **not written.** The profiles in `examples/` were made by hand, from measurements a person took. Automating that measurement is the named next step, and the README does not pretend otherwise. |
| sim2real ledger | classification defined (B1–B4), no automatic differ |

54 tests. The MuJoCo examples are examples, not dependencies: the package itself needs only NumPy.

Background and rationale: [`docs/why-capability-contracts.md`](docs/why-capability-contracts.md),
[`docs/hardware-assumption-audit.md`](docs/hardware-assumption-audit.md).

## License

MIT.
