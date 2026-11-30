"""Render the capability analysis as an animation a reader can follow.

This package has no simulator on purpose, so what is filmed is the check itself: the observation
window, the reach at the grasp height and -- separately -- at the approach height, and a target
sweeping outward until one of them is violated. The verdict changes in the order the real hardware
produced: inside everything, then inside reach but outside the approach, then outside the window.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import PIL.Image
from matplotlib.patches import Circle

from roboharness_evo.body.capability import (
    Obstacle,
    TaskSpec,
    TraverseTask,
    assess,
)
from roboharness_evo.body.profile import load

ROOT = Path(__file__).resolve().parents[1]
COLOURS = {0: "#3ddc84", 2: "#ff5c7a", 3: "#ffb454"}
LABELS = {0: "PASS", 2: "INFEASIBLE", 3: "UNASSESSABLE"}


def _style() -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": "#101418",
            "axes.facecolor": "#141a20",
            "axes.edgecolor": "#2a3540",
            "text.color": "#d8e2ea",
            "axes.labelcolor": "#d8e2ea",
            "xtick.color": "#7c8b99",
            "ytick.color": "#7c8b99",
            "font.size": 10,
        }
    )


def _frame(fig, ax, reason: str, out: Path) -> Path:
    fig.text(0.012, 0.012, reason[:104], fontsize=8.2, color="#a9b6c2", va="bottom")
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)
    return out


def render_grasp(body_path: Path, out_dir: Path, frames: int) -> list[Path]:
    body = load(body_path)
    cam = body.camera("wrist")
    window = 2.0 * 0.149 * math.tan(math.radians(cam.fov_deg) / 2.0)
    look_y = 104.0 + cam.look_offset_xy_m[1] * 1000
    reach_grasp = (body.reach_at(0.010) or 0.0) * 1000
    reach_approach = (body.reach_at(0.065) or 0.0) * 1000

    out: list[Path] = []
    for i in range(frames):
        y_mm = 130.0 + 80.0 * i / max(frames - 1, 1)
        report = assess(
            TaskSpec(
                "grasp",
                (0.0, y_mm / 1000.0),
                observe_camera="wrist",
                observe_tool_xy_m=(0.0, 0.104),
                observe_height_m=0.149,
            ),
            body,
        )
        code = report.verdict.exit_code
        fig, ax = plt.subplots(figsize=(6.4, 4.2), dpi=110)
        _style()
        ax.set_xlim(-240, 240)
        ax.set_ylim(60, 260)
        ax.set_aspect("equal")
        ax.set_xlabel("x (mm)")
        ax.set_ylabel("y (mm)")

        # the three regions, as bands rather than curves so the eye can see "inside" vs "outside"
        ax.axhspan(look_y - window * 500, look_y + window * 500, color="#59b0ff", alpha=0.10)
        ax.plot([], [])
        ax.add_patch(Circle((0, 0), reach_grasp, fill=False, lw=1.8, color="#3ddc84"))
        ax.add_patch(Circle((0, 0), reach_approach, fill=False, lw=1.8, color="#ffb454", ls="--"))
        ax.plot([0], [0], "o", color="#d8e2ea", ms=5)
        ax.annotate("base", (0, 0), textcoords="offset points", xytext=(7, -12), color="#7c8b99")

        # legend in the lower-left, clear of the title and of the arcs
        for row, (label, colour) in enumerate(
            (
                (f"window {window * 1000:.0f} mm at y={look_y:.0f}", "#59b0ff"),
                (f"reach: grasp {reach_grasp:.0f} mm", "#3ddc84"),
                (f"reach: approach {reach_approach:.0f} mm", "#ffb454"),
            )
        ):
            ax.text(24, 252 - row * 9, label, color=colour, fontsize=8.6)

        ax.plot(
            [0],
            [y_mm],
            "s",
            color=COLOURS[code],
            ms=13,
            markeredgecolor="white",
            markeredgewidth=1.3,
        )
        ax.set_title(
            f"target y = {y_mm:.0f} mm   ->   {LABELS[code]}",
            color=COLOURS[code],
            fontsize=13,
            loc="left",
        )
        reason = (
            report.reasons[0] if report.reasons else "feasible: inside the window and inside reach"
        )
        out.append(_frame(fig, ax, reason, out_dir / f"frame_{i:03d}.png"))
    return out


def render_traverse(body_path: Path, out_dir: Path, frames: int) -> list[Path]:
    body = load(body_path)
    cam = body.camera("overhead")
    window = 2.0 * 1.5 * math.tan(math.radians(cam.fov_deg) / 2.0)

    out: list[Path] = []
    for i in range(frames):
        lookahead = 0.6 + 2.6 * i / max(frames - 1, 1)
        report = assess(
            TraverseTask(
                "walk",
                (0.0, 8.0),
                lookahead_m=lookahead,
                obstacles=[Obstacle((0.0, 4.0), 0.08)],
                observe_height_m=1.5,
            ),
            body,
        )
        code = report.verdict.exit_code
        fig, ax = plt.subplots(figsize=(7.2, 4.0), dpi=110)
        _style()
        ax.set_xlim(-1.6, 1.6)
        ax.set_ylim(-0.6, 9.0)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")

        ax.axhspan(0, window, color="#59b0ff", alpha=0.12)
        ax.plot([-1.5, 1.5], [window, window], color="#59b0ff", ls="--", lw=1.4)
        ax.text(
            -1.55,
            window + 0.2,
            f"camera covers {window:.2f} m of path",
            color="#59b0ff",
            fontsize=9,
        )
        ax.axhline(lookahead, color=COLOURS[code], lw=1.2, ls=":")
        ax.text(
            0.15,
            lookahead + 0.15,
            f"needs {lookahead:.2f} m to react",
            color=COLOURS[code],
            fontsize=9,
        )

        ax.add_patch(plt.Rectangle((-0.25, 3.9), 0.5, 0.08, color="#ffb454", alpha=0.85))
        ax.plot([0], [0], "o", color="#d8e2ea", ms=6)
        ax.plot([0, 0], [0, 8.0], color=COLOURS[code], lw=1.4, ls=":")
        ax.plot(
            [0],
            [8.0],
            "s",
            color=COLOURS[code],
            ms=11,
            markeredgecolor="white",
            markeredgewidth=1.3,
        )

        ax.set_title(
            f"lookahead needed = {lookahead:.2f} m   ->   {LABELS[code]}",
            color=COLOURS[code],
            fontsize=13,
            loc="left",
        )
        reason = report.reasons[0] if report.reasons else "feasible on datasheet numbers"
        out.append(_frame(fig, ax, reason, out_dir / f"frame_{i:03d}.png"))
    return out


def render_stages(body_path: Path, out: Path) -> Path:
    """One panel per check, for readers who will not watch a GIF."""
    body = load(body_path)
    cam = body.camera("wrist")
    window = 2.0 * 0.149 * math.tan(math.radians(cam.fov_deg) / 2.0) * 1000
    look = 104.0 + cam.look_offset_xy_m[1] * 1000
    reach_grasp = (body.reach_at(0.010) or 0.0) * 1000
    reach_approach = (body.reach_at(0.065) or 0.0) * 1000

    inside = assess(
        TaskSpec(
            "grasp",
            (0.0, 0.140),
            observe_camera="wrist",
            observe_tool_xy_m=(0.0, 0.104),
            observe_height_m=0.149,
        ),
        body,
    )
    outside = assess(
        TaskSpec(
            "grasp",
            (0.0, 0.165),
            observe_camera="wrist",
            observe_tool_xy_m=(0.0, 0.104),
            observe_height_m=0.149,
        ),
        body,
    )
    far = assess(
        TaskSpec(
            "grasp",
            (0.0, 0.205),
            observe_camera="wrist",
            observe_tool_xy_m=(0.0, 0.104),
            observe_height_m=0.149,
        ),
        body,
    )

    checks = [
        (
            "1. observe",
            f"window {window:.0f} mm at y={look:.0f}",
            True,
            "the target must be placed inside this patch",
        ),
        (
            "2. reach (grasp)",
            f"{reach_grasp:.0f} mm at 10 mm height",
            inside.regions.target_radius_m * 1000 <= reach_grasp,
            "140 mm target: inside" if inside.regions else "",
        ),
        (
            "3. reach (approach)",
            f"{reach_approach:.0f} mm at 65 mm height",
            outside.regions.reach_radius_approach_m is not None
            and inside.regions.target_radius_m
            <= (outside.regions.reach_radius_approach_m or 0) * 1000,
            "140 mm fits; at 165 mm this is the check that fails",
        ),
        (
            "4. verdict",
            f"140 -> {inside.verdict.value}, 165 -> {outside.verdict.value}, "
            f"205 -> {far.verdict.value}",
            [inside.verdict.exit_code, outside.verdict.exit_code, far.verdict.exit_code]
            == [0, 2, 2],
            "the harness reports the sequence the hardware produced",
        ),
    ]

    fig, axes = plt.subplots(2, 2, figsize=(9.2, 4.6), dpi=120)
    _style()
    for ax, (name, detail, ok, note) in zip(axes.ravel(), checks, strict=False):
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_facecolor("#141a20")
        for spine in ax.spines.values():
            spine.set_color("#2a3540")
        mark = "PASS" if ok else "FAIL"
        colour = "#3ddc84" if ok else "#ff5c7a"
        ax.text(0.06, 0.72, name, fontsize=12, color="#d8e2ea", transform=ax.transAxes)
        ax.text(0.06, 0.52, detail, fontsize=9.5, color=colour, transform=ax.transAxes)
        ax.text(
            0.06, 0.32, note[:52], fontsize=8.2, color="#a9b6c2", transform=ax.transAxes, wrap=True
        )
        ax.text(
            0.06, 0.08, mark, fontsize=13, color=colour, transform=ax.transAxes, fontweight="bold"
        )
    fig.suptitle(
        "the four checks, in the order they are made",
        color="#d8e2ea",
        fontsize=12,
        x=0.02,
        ha="left",
    )
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out)
    plt.close(fig)
    return out


def to_gif(frames: list[Path], gif: Path, fps: int) -> None:
    images = [PIL.Image.open(p).convert("P", palette=PIL.Image.ADAPTIVE, colors=48) for p in frames]
    images[0].save(
        gif,
        save_all=True,
        append_images=images[1:],
        duration=int(1000 / fps),
        loop=0,
        optimize=True,
    )


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--fps", type=int, default=7)
    ap.add_argument("--frames", type=int, default=24)
    args = ap.parse_args()

    _style()
    img = ROOT / "docs" / "img"
    img.mkdir(parents=True, exist_ok=True)
    work = ROOT / "tools" / "_frames"
    for sub in ("grasp", "traverse"):
        (work / sub).mkdir(parents=True, exist_ok=True)

    frames = render_grasp(
        ROOT / "examples/dofbot_se/body_profile.json", work / "grasp", args.frames
    )
    to_gif(frames, img / "grasp_boundary.gif", args.fps)
    print(f"wrote {img / 'grasp_boundary.gif'}")

    frames = render_traverse(
        ROOT / "examples/g1_humanoid/body_profile.json", work / "traverse", args.frames
    )
    to_gif(frames, img / "traverse_boundary.gif", args.fps)
    print(f"wrote {img / 'traverse_boundary.gif'}")

    render_stages(ROOT / "examples/dofbot_se/body_profile.json", img / "checks.png")
    print(f"wrote {img / 'checks.png'}")

    for path in sorted(work.rglob("frame_*.png")):
        path.unlink()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
