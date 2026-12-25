"""Tests of the preset search on the LsdEL variants of the line analyzer."""

from __future__ import annotations

import dataclasses
import sys
from pathlib import Path

import numpy as np
import pytest

from PIL import Image

from evaluation.python.tools import optimize_presets as op


def rectangles(folder: Path) -> Path:
    """Write two photos of a rectangle and their ground truth."""
    rows = ["image_name,x1,y1,x2,y2"]
    for number, right in enumerate((60, 90)):
        image = np.full((100, 120), 40, np.uint8)
        image[30:70, 30:right] = 200
        Image.fromarray(image).save(folder / f"{number}.png")
        ends = [(30, 30), (right, 30), (right, 70), (30, 70)]
        rows += [
            f"{number}.png,{x1 - 0.5},{y1 - 0.5},{x2 - 0.5},{y2 - 0.5}"
            for (x1, y1), (x2, y2) in zip(ends, ends[1:] + ends[:1])
        ]
    csv_path = folder / "gt.csv"
    csv_path.write_text("\n".join(rows) + "\n")
    return csv_path


@pytest.mark.parametrize("name", ["LsdEL SQ Odd", "LsdEL SQF Even", "LsdEL RCMG"])
def test_a_kept_variant_scores_like_a_new_one(tmp_path: Path, name: str) -> None:
    """A variant that keeps its edge response still follows image and thresholds."""
    csv_path = rectangles(tmp_path)
    detector = next(d for d in op.DETECTOR_DEFS if d.name == name)
    names = {"0.png", "1.png"}
    images = op.load_images([tmp_path], names, color=detector.color)
    assert {image.ndim for _, image in images} == {3 if detector.color else 2}

    def score(keep: bool) -> list[op.Sample]:
        variant = dataclasses.replace(detector, keep=keep)
        return op.score_samples(
            op.SearchJob(variant, images, [csv_path], 5, 5.0, 42, False, False)
        )

    kept = score(True)
    assert max(s.recall for s in kept) > 0.5
    assert len({s.recall for s in kept}) > 1 or len({s.precision for s in kept}) > 1
    assert kept == score(False)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
