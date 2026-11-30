# Why capability contracts

A harness that judges changes assumes a working system. This document records the session that
showed what happens to that assumption on hardware that does not fully meet the task, and what the
harness needs instead.

## What the session cost

A 5-DOF hobby arm, a 26.6° webcam bolted 57 mm off the tool axis, no force sensing, ±1.5° static
error, 10-20 mm repeatability at the fingertip. 29 defects, none caught by a unit test.

| class | count | example |
|---|---|---|
| contract/unit mismatches | 6 | a `0..1` gripper fraction received `20.0` and clipped to `1.0`; "open" closed the jaws for six runs |
| physical/model mismatch | 9 | fingers 45 mm short of the model, then through the palm, then mounted backwards, then found to shorten when open |
| evidence and verification | 6 | the jaws closed on air while a kinematic check reported success |
| geometry and planning | 5 | a 70 mm observation window, and a pre-grasp the arm could not reach |
| process consistency | 3 | the gate ran a different detector from the arm |

The gate was green — 4 of 4 — over a robot whose gripper never opened.

## The four assumptions that broke

1. **Description fidelity.** A harness takes the robot's model as authoritative. On cheap hardware
   the model is approximate and wrong in ways that matter: finger length, palm interference, mount
   orientation. Nothing in a change contract can see this, because both the plan and the model are
   internally consistent.
2. **Feasibility.** IK answers "solve", not "can". At 165 mm the grasp at 10 mm was reachable and
   the ascent to 65 mm was not — an inversion a solver does not report and a phase system has no
   place for.
3. **Repeatability against tolerance.** The fingertip repeats to 10-20 mm; the jaws allow ±10 mm.
   The same code at the same point is a coin flip. A single trial compared against a blessed
   baseline therefore says nothing: "no change from baseline" may mean both failed.
4. **Observability.** The metric that would settle "is it held" does not exist on this body. The
   camera cannot see at the grasp height, and the available proxy — fingertip height — is a false
   positive generator. A harness without this concept lets a proxy impersonate evidence.

<p align="center">
  <img src="img/grasp_boundary.gif" alt="the capability boundary being crossed" width="460">
</p>

<p align="center"><em>The boundary as the plan crosses it: inside the window and inside reach at
130 mm; at 165 mm the grasp is still reachable and the ascent above it is not.</em></p>

<p align="center">
  <img src="img/checks.png" alt="the four checks in order: observe, reach at grasp, reach at approach, verdict" width="720">
</p>

<p align="center"><em>The four checks in the order they are made. Each one can pass while the next
fails, which is why a single "can it grasp" boolean was never enough.</em></p>

## What replaces them

| assumption | replacement |
|---|---|
| the model is right | `description_error`, recorded as data |
| the task is reachable | `assess()` returning feasible/infeasible with the regions that decided it |
| one trial is enough | `DistributionVerdict` with a Wilson interval and a minimum trial count |
| any metric will do | `resolve_claim()` refusing claims with no usable signal |

The verdict type follows: `INFEASIBLE` and `UNASSESSABLE` are separate from `FAIL`, with separate
exit codes, because a pipeline that cannot tell "the robot cannot do this" from "the robot failed"
will keep retrying the impossible and shipping the untested.
