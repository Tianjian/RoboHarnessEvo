"""Two implementations of the looking half: one that reasons, one that only counts pixels.

The difference matters and the report records it. `PixelAgent` satisfies the interface so the
probes can run with no model available, but it answers "is something contrasting in this frame",
which is not the question. A VLM agent answers the question, and says why.

`RecordingAgent` exists for the case this project actually has: a human -- or an agent driving a
model out of process -- looks at the frames afterwards. It writes every frame it is shown, with the
question, so the judgement can be made later and cited.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .probe import Detection, Judgment


@dataclass
class PixelAgent:
    """Fallback: presence by colour contrast. Honest about being unable to answer the real question."""

    name: str = "pixel-fallback"
    min_std: float = 2.0
    target_colour: str = "any"

    def find(self, image: np.ndarray, target: str) -> Detection:
        std = float(image.std())
        present = std > self.min_std
        return Detection(
            present=present,
            area_fraction=0.0,
            reason=(
                f"frame contrast {std:.1f}; this agent cannot tell whether the frame shows "
                f"{target!r}, only whether it is non-empty"
            ),
        )

    def judge(self, image: np.ndarray, question: str) -> Judgment:
        return Judgment(
            answer=False,
            reason=f"pixel agent cannot answer {question!r}",
            confidence=0.0,
        )


@dataclass
class RecordingAgent:
    """Collect frames and questions so a VLM can answer them, in or out of process.

    Every call writes the frame and a JSON record; `answer(index, verdict, reason)` fills in the
    judgement later. Reports that cite it can point at a file rather than at a claim.
    """

    out_dir: Path
    name: str = "recording"
    records: list[dict] = field(default_factory=list)

    def _write(self, image: np.ndarray, kind: str, prompt: str) -> int:
        self.out_dir.mkdir(parents=True, exist_ok=True)
        index = len(self.records)
        frame_path = self.out_dir / f"{index:03d}_{kind}.png"
        try:
            import PIL.Image

            PIL.Image.fromarray(image).save(frame_path)
        except Exception:  # pragma: no cover - depends on the array type
            np.save(frame_path.with_suffix(".npy"), np.asarray(image))
        self.records.append(
            {
                "index": index,
                "kind": kind,
                "prompt": prompt,
                "frame": str(frame_path),
                "verdict": None,
                "reason": None,
            }
        )
        return index

    def find(self, image: np.ndarray, target: str) -> Detection:
        index = self._write(image, "find", f"Is {target} visible? Where? How much of the frame?")
        return Detection(present=False, reason=f"recorded for review as #{index}", pending=True)

    def judge(self, image: np.ndarray, question: str) -> Judgment:
        index = self._write(image, "judge", question)
        return Judgment(answer=False, reason=f"recorded for review as #{index}", confidence=0.0)

    def answer(self, index: int, verdict: bool, reason: str) -> None:
        self.records[index]["verdict"] = verdict
        self.records[index]["reason"] = reason

    def save(self, path: Path) -> None:
        path.write_text(json.dumps(self.records, indent=2) + "\n")
