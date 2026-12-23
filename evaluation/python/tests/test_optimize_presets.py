"""Tests of the preset search."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

from evaluation.python.tools import optimize_presets as op


def sample(name: str, precision: float, recall: float, f1: float) -> op.Sample:
    """Make a scored sample that is known by its name."""
    return op.Sample({"name": name}, precision, recall, f1)


SAMPLES = [
    sample("finds almost nothing", 0.90, 0.01, 0.02),
    sample("precise", 0.40, 0.21, 0.27),
    sample("best f1", 0.30, 0.40, 0.34),
    sample("finds most", 0.05, 0.80, 0.09),
]


def test_fast_must_find_a_share_of_what_balanced_finds() -> None:
    """The most precise sample is no preset if it finds almost nothing."""
    chosen = {k: s.params["name"] for k, s in op.choose_presets(SAMPLES).items()}
    assert chosen == {
        "fast": "precise",
        "balanced": "best f1",
        "accurate": "finds most",
    }


@pytest.mark.parametrize(
    ("share", "name"), [(0.0, "finds almost nothing"), (1.0, "best f1")]
)
def test_the_share_decides_between_precision_and_recall(
    share: float, name: str
) -> None:
    """Without a share precision alone counts, with a full one "balanced" remains."""
    assert op.choose_presets(SAMPLES, share)["fast"].params["name"] == name


def test_the_second_round_stays_near_a_sample_and_inside_the_ranges() -> None:
    """Numbers move by a tenth of their range at most, switches stay open."""
    detector = op.DetectorDef(
        "d",
        "D",
        [
            ("f", "float", 0.0, 10.0, 0.5),
            ("i", "int", 3, 8, 1),
            ("b", "bool", 0, 1, 1),
        ],
    )
    near = op.near(detector, op.Sample({"f": 0.4, "i": 6, "b": True}, 0, 0, 0))
    assert near.params == [
        ("f", "float", 0.0, 1.4, 0.5),
        ("i", "int", 5, 7, 1),
        ("b", "bool", 0, 1, 1),
    ]


def test_merged_scores_are_means_over_all_images() -> None:
    """Groups count by their number of images, whatever order they come in."""
    a = [sample("a", 0.1, 0.2, 0.3), sample("b", 0.4, 0.4, 0.4)]
    b = [sample("b", 0.1, 0.1, 0.1), sample("a", 0.4, 0.2, 0.0)]
    assert op.merge_scores([(2, a), (1, b)]) == [
        sample("a", 0.2, 0.2, 0.2),
        sample("b", 0.3, 0.3, 0.3),
    ]


def test_jobs_share_the_samples_of_a_seed(tmp_path: Path) -> None:
    """Two groups of images score the same samples as one group of both."""
    images = []
    rows = ["image_name,x1,y1,x2,y2"]
    for number, right in enumerate((60, 90)):
        image = np.full((100, 120), 40, np.uint8)
        image[30:70, 30:right] = 200
        images.append((f"{number}.png", image))
        ends = [(30, 30), (right, 30), (right, 70), (30, 70)]
        rows += [
            f"{number}.png,{x1 - 0.5},{y1 - 0.5},{x2 - 0.5},{y2 - 0.5}"
            for (x1, y1), (x2, y2) in zip(ends, ends[1:] + ends[:1])
        ]
    csv_path = tmp_path / "gt.csv"
    csv_path.write_text("\n".join(rows) + "\n")
    detector = next(d for d in op.DETECTOR_DEFS if d.name == "LsdEL")

    def score(group: list[tuple[str, np.ndarray]]) -> tuple[int, list[op.Sample]]:
        job = op.SearchJob(detector, group, [csv_path], 5, 5.0, 42, False, False)
        return len(group), op.score_samples(job)

    whole = op.merge_scores([score(images)])
    assert len(whole) == 5
    assert max(s.recall for s in whole) > 0.5
    assert op.merge_scores([score(images[:1]), score(images[1:])]) == whole


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
