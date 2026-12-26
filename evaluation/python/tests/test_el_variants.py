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
            op.SearchJob(
                variant, images, [csv_path], 5, "endpoints", 5.0, 42, False, False
            )
        )

    kept = score(True)
    assert max(s.recall for s in kept) > 0.5
    assert len({s.recall for s in kept}) > 1 or len({s.precision for s in kept}) > 1
    assert kept == score(False)


def test_a_color_variant_is_refined_on_gray_values(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Refinement needs one channel, also when the detector takes three."""
    rng = np.random.default_rng(0)
    photo = rng.integers(0, 256, (100, 120, 3), np.uint8)
    photo[30:70, 30:90] = (200, 40, 90)
    Image.fromarray(photo).save(tmp_path / "a.png")
    ((_, gray),) = op.load_images([tmp_path], {"a.png"})
    ((_, color),) = op.load_images([tmp_path], {"a.png"}, color=True)
    seen = []

    # OpenCV's Python module, which computes the magnitude, is not in this build.
    def magnitude(image: np.ndarray) -> np.ndarray:
        seen.append(image)
        dy, dx = np.gradient(image.astype(np.float32) / 255.0)
        return np.asarray(np.hypot(dx, dy), np.float32)

    monkeypatch.setattr(op, "_compute_gradient_magnitude", magnitude)
    op._import_modules()
    detect = op.make_detect_fn(op._detector_class("Rcmg"), refine=True, keep=True)
    assert detect(color, [])
    np.testing.assert_array_equal(seen[0], gray)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
