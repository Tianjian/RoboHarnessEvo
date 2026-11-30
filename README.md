# RoboHarnessEvo — an agent-run Real→Sim / Sim→Real loop

**Robots are usually programmed by changing the controller until it works. That assumes two things
cheap hardware breaks: the body is known, and the task is feasible.**

This project makes both of them measurable, and then loops them:

<p align="center">
  <img src="docs/img/the-loop.png" alt="Real to Sim identification, Sim to Real validation, and the ledger that feeds back" width="820">
</p>

| direction | what it does | what comes out |
|---|---|---|
| **Real → Sim** | measure the body, including where it differs from its model | `body_profile.json`, a feasible region, derived parameters |
| **Sim → Real** | execute in simulation and on the body, classify every difference | a ledger of B1–B4 mismatches |
| **the loop** | the ledger is written back into `description_error`, which moves the region, which changes what is worth programming | a plan the evidence supports |

An agent can run both, because neither step is a judgement call: they are measurements, a
classification and a regenerate step.

## What the loop answers

```
evo capability  →  pass | infeasible | unassessable    can it see it, reach it, grip it
evo claims      →  selected signal                     what could testify to the result
evo rate        →  verdict with interval               did it work, over how many trials
evo traverse    →  the same for a walking body         can it walk it, and can it see enough
```

Each exits with its own code — `0` pass, `1` fail, `2` **infeasible**, `3` **could not be assessed**
— so a pipeline can tell "this body cannot do it" from "it tried and failed" from "nobody measured
it". Collapsing those three into one boolean is how a gate ends up green over a robot whose gripper
never opened.

<p align="center">
  <img src="docs/img/grasp_boundary.gif" alt="the target sweeping outward until the approach is out of reach" width="460">
</p>

<p align="center"><em>The loop's output, animated: a target sweeping outward on the measured arm.
Green inside the window and inside reach; red once the <b>pre-grasp</b> height leaves the envelope,
even though the grasp below it is still inside. 130 mm passes, 165 mm does not.</em></p>

The walking case is the same question one dimension larger, and needs no simulator to answer:

<p align="center">
  <img src="docs/img/traverse_boundary.gif" alt="the lookahead a walking body needs growing past what its camera covers" width="460">
</p>

<p align="center"><em>A walking body's required lookahead grows past the 2.1 m its camera covers.
An arm is refused because the cube is not in frame; a humanoid because it walks faster than it can
see. Same contract, same exit code.</em></p>

## Why it exists

A real session with a 5-DOF hobby arm produced **29 defects, none caught by a unit test**, while the
existing gate reported **4 of 4 passing with the gripper never opened** — a fraction was passed where
degrees were expected, `20.0` was clipped to `1.0`, and "open" closed the jaws.

That session is where the two directions came from:

* **Real → Sim** exists because the model was wrong in ways that mattered: fingers 45 mm short, a
  mount rotated 180°, a camera looking 62 mm past the tool. `description_error` is that fact written
  down, as data.
* **Sim → Real** exists because simulation always says yes. Its job is to preview the differences,
  not to prove success. The classification is four kinds — field of view, orientation, geometry,
  actuator — and the kinds repeat while the numbers do not.

Full argument: [`docs/the-loop.md`](docs/the-loop.md) (Chinese) ·
[`docs/why-capability-contracts.md`](docs/why-capability-contracts.md) ·
[`docs/hardware-assumption-audit.md`](docs/hardware-assumption-audit.md).

## The bodies

Provenance is part of the data. A profile states where its numbers came from, because a feasible
answer from a datasheet is a hypothesis and the harness will not lend it a pass.

| profile | DOF | `description_source` | what that means |
|---|---|---|---|
| `dofbot-se` | 5 | **mixed** | measured on the arm the session used |
| `unitree-g1` | 23 (+ hands) | **datasheet** | Menagerie model, never measured here |
| `cylindrical-demo` | 4 | measured | the simulated body behind the executed grasp |
| `gantry-demo` | 1 | measured | one slide, one reachable point |
| `mujoco-grasp-fixture` | 1 | datasheet | roboharness's own grasp fixture |

```bash
evo capability --body examples/dofbot_se/body_profile.json \
               --observe-tool-y 0.078 --target-x 0 --target-y 0.140     # exit 0
evo capability --body examples/dofbot_se/body_profile.json \
               --observe-tool-y 0.103 --target-x 0 --target-y 0.165     # exit 2, approach out of reach
evo capability --body examples/g1_humanoid/body_profile.json \
               --camera overhead --observe-height 1.5 --target-x 0 --target-y 0.40   # exit 3
```

## The loop, executed

The scenes are not the product; they are the loop's evidence. Each one runs the capability check
first and refuses to move if it says no.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_dofbot.gif" alt="the DOFBOT running its own controller" width="440"><br>
      <em><b>dofbot_se</b> — <code>dofbot_grasp</code>'s <b>own controller</b>, in its <b>own model</b>,
      on its <b>own measured profile</b>. The gate runs first; the flow then reaches the cube and
      verifies the grasp.</em>
    </td>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_grasp.gif" alt="the approved plan executed" width="440"><br>
      <em><b>cylindrical-demo</b> — the approved plan executed stage by stage. The cube rises
      94 mm, and the descent uses the linkage bias the profile derives.</em>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_gantry.gif" alt="roboharness's own grasp fixture" width="440"><br>
      <em><b>gantry-demo</b> — roboharness's <b>own fixture and its own sequence</b>, gated by a
      profile whose reach is a single point. A target 140 mm off the axis is refused.</em>
    </td>
    <td align="center" width="50%">
      <img src="docs/img/mujoco_g1.gif" alt="the real Unitree G1" width="440"><br>
      <em><b>unitree-g1</b> — the <b>real Menagerie model</b>, 43 actuators. The frame carries
      <code>UNVERIFIED</code> because its profile is datasheet. It reaches and closes; the grip
      does not hold, and the frame says so.</em>
    </td>
  </tr>
</table>

## Install

```bash
pip install -e .
evo capability --body examples/dofbot_se/body_profile.json --target-x 0 --target-y 0.141
```

The package needs only NumPy. The MuJoCo examples are examples: they need `mujoco`, and the DOFBOT
one additionally needs a `dofbot-grasp` checkout (`DOFBOT_GRASP`), because it runs that project's
controller rather than a copy of it.

## Status

v0.1 ships the decision layers, not the measurement ones:

| layer | state |
|---|---|
| `body/profile.py` | done — the body as data, including `description_error` and `sensors` |
| `body/capability.py` | done — grasp and traverse feasibility, with the regions that decided it |
| `body/observability.py` | done — refuses claims no signal can support |
| `eval/` | done — `INFEASIBLE`/`UNASSESSABLE` verdicts, derived thresholds, rates with intervals |
| `backends/` | done — a device protocol an arm can implement, a guarded serial backend |
| **`body/probe.py`** | **not written.** The profiles here were made by hand, from measurements a person took. Automating that is the named next step, and this README does not pretend otherwise |
| sim2real ledger | classification defined (B1–B4), no automatic differ |

54 tests. `ruff`, `mypy` clean.

## License

MIT. Vendored models keep their own licences: see `examples/mujoco_g1/assets/README.md` (BSD-3,
Unitree) and `examples/mujoco_dofbot/assets/README.md`.
