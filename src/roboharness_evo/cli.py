"""Command line: probe, assess, and judge.

The order is the point. `capability` refuses a task the body cannot do, with exit code 2, before
anything is executed -- and `evaluate` refuses to call a claim assessed when no signal could
support it, with exit code 3.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .body.capability import Obstacle, TaskSpec, TraverseTask, assess
from .body.observability import Claim, SignalSpec, UnassessableClaim, resolve_claim
from .body.profile import load
from .eval.distribution import rate_verdict
from .eval.verdict import Verdict


def cmd_capability(args: argparse.Namespace) -> int:
    body = load(args.body)
    task = TaskSpec(
        name=args.task,
        target_xy_m=(args.target_x, args.target_y),
        target_size_m=args.target_size,
        grasp_height_m=args.grasp_height,
        approach_height_m=args.approach_height,
        observe_camera=args.camera,
        observe_height_m=args.observe_height,
        observe_tool_xy_m=(args.observe_tool_x, args.observe_tool_y),
    )
    report = assess(task, body)
    print(report.describe())
    for note in report.notes:
        print(f"  note: {note}")
    if args.json:
        Path(args.json).write_text(
            json.dumps(
                {
                    "task": report.task,
                    "body": report.body,
                    "feasible": report.feasible,
                    "reasons": report.reasons,
                    "derived_parameters": report.derived_parameters,
                },
                indent=2,
            )
            + "\n"
        )
    return report.verdict.exit_code


def cmd_traverse(args: argparse.Namespace) -> int:
    body = load(args.body)
    obstacles = (
        [
            Obstacle(
                (float(part.split(",")[0]), float(part.split(",")[1])), float(part.split(",")[2])
            )
            for part in args.obstacle
        ]
        if args.obstacle
        else []
    )
    task = TraverseTask(
        name=args.task,
        goal_xy_m=(args.goal_x, args.goal_y),
        obstacles=obstacles,
        corridor_half_width_m=args.corridor,
        lookahead_m=args.lookahead,
        time_budget_s=args.time_budget,
        observe_camera=args.camera,
        observe_height_m=args.observe_height,
    )
    report = assess(task, body)
    print(report.describe())
    for note in report.notes:
        print(f"  note: {note}")
    return report.verdict.exit_code


def cmd_claims(args: argparse.Namespace) -> int:
    """Resolve the signals a claim could rest on, for one body."""
    body = load(args.body)
    specs = []
    for name in args.candidate:
        spec = body.sensor(name)
        if spec is None:
            specs.append(
                SignalSpec(
                    name=name, observable=False, sufficient=False, why="not declared on this body"
                )
            )
        else:
            specs.append(SignalSpec(spec.name, spec.observable, spec.sufficient, spec.why))
    try:
        claim: Claim = resolve_claim(args.claim, specs, prefer=args.prefer)
    except UnassessableClaim as exc:
        print(f"UNASSESSABLE: {exc}")
        return Verdict.UNASSESSABLE.exit_code
    print(claim.describe())
    return Verdict.PASS.exit_code


def cmd_rate(args: argparse.Namespace) -> int:
    outcome = rate_verdict(args.metric, args.successes, args.trials, args.min_rate, args.n_min)
    print(outcome.describe())
    return outcome.verdict.exit_code


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="evo", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    cap = sub.add_parser("capability", help="can this body do this task?")
    cap.add_argument("--body", required=True, help="body_profile.json")
    cap.add_argument("--task", default="grasp")
    cap.add_argument("--target-x", type=float, required=True, help="metres")
    cap.add_argument("--target-y", type=float, required=True, help="metres")
    cap.add_argument("--target-size", type=float, default=0.030)
    cap.add_argument("--grasp-height", type=float, default=0.010)
    cap.add_argument("--approach-height", type=float, default=0.065)
    cap.add_argument("--observe-height", type=float, default=0.149)
    cap.add_argument(
        "--observe-tool-x",
        type=float,
        default=0.0,
        help="where the tool sits while observing (metres)",
    )
    cap.add_argument("--observe-tool-y", type=float, default=0.0)
    cap.add_argument("--camera", default="wrist")
    cap.add_argument("--json", default=None, help="write the report here")
    cap.set_defaults(func=cmd_capability)

    tr = sub.add_parser("traverse", help="can this body walk the path?")
    tr.add_argument("--body", required=True)
    tr.add_argument("--task", default="traverse")
    tr.add_argument("--goal-x", type=float, required=True)
    tr.add_argument("--goal-y", type=float, required=True)
    tr.add_argument(
        "--obstacle", nargs="*", default=None, help="x,y,height_m  (repeatable via repeated groups)"
    )
    tr.add_argument("--corridor", type=float, default=0.30, help="half width, metres")
    tr.add_argument("--lookahead", type=float, default=1.0, help="metres of path it must see")
    tr.add_argument("--time-budget", type=float, default=60.0)
    tr.add_argument("--observe-height", type=float, default=1.5)
    tr.add_argument("--camera", default="overhead")
    tr.set_defaults(func=cmd_traverse)

    cl = sub.add_parser("claims", help="which signal can support a claim on this body?")
    cl.add_argument("--body", required=True)
    cl.add_argument("--claim", required=True)
    cl.add_argument("--candidate", nargs="+", required=True)
    cl.add_argument("--prefer", default=None)
    cl.set_defaults(func=cmd_claims)

    rt = sub.add_parser("rate", help="turn a trial count into a verdict with an interval")
    rt.add_argument("--metric", default="grasp_success")
    rt.add_argument("--successes", type=int, required=True)
    rt.add_argument("--trials", type=int, required=True)
    rt.add_argument("--min-rate", type=float, default=0.75)
    rt.add_argument("--n-min", type=int, default=10)
    rt.set_defaults(func=cmd_rate)

    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
