"""Tests of the preset search."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from unittest import mock

import numpy as np
import pytest

from PIL import Image

from evaluation.python.tools import optimize_presets as op


def sample(
    name: str, precision: float, recall: float, f1: float, lines: float = 0
) -> op.Sample:
    """Make a scored sample that is known by its name."""
    return op.Sample({"name": name}, precision, recall, f1, lines)


def names(chosen: dict[str, op.Sample]) -> dict[str, str]:
    """Give the names of the chosen samples."""
    return {preset: chosen_one.params["name"] for preset, chosen_one in chosen.items()}


SAMPLES = [
    sample("finds almost nothing", 0.90, 0.01, 0.02, 1),
    sample("precise", 0.40, 0.21, 0.27, 20),
    sample("best f1", 0.30, 0.40, 0.34, 60),
    sample("finds more", 0.23, 0.50, 0.32, 90),
    sample("finds most", 0.05, 0.80, 0.09, 900),
]


def test_no_preset_finds_almost_nothing_or_mostly_wrong_lines() -> None:
    """The most precise sample and the one with the best recall are no presets."""
    assert names(op.choose_presets(SAMPLES)) == {
        "fast": "precise",
        "balanced": "best f1",
        "accurate": "finds more",
    }


@pytest.mark.parametrize(
    ("share", "fast", "accurate"),
    [(0.0, "finds almost nothing", "finds most"), (1.0, "best f1", "best f1")],
)
def test_the_shares_decide_between_precision_and_recall(
    share: float, fast: str, accurate: str
) -> None:
    """Without a share one score alone counts, with a full one "balanced" remains."""
    assert names(op.choose_presets(SAMPLES, share, share)) == {
        "fast": fast,
        "balanced": "best f1",
        "accurate": accurate,
    }


def test_the_limit_on_lines_leaves_accurate_free() -> None:
    """Only "fast" and "balanced" must stay below it."""
    assert names(op.choose_presets(SAMPLES, 0, 0, max_lines=30)) == {
        "fast": "finds almost nothing",
        "balanced": "precise",
        "accurate": "finds most",
    }
    with pytest.raises(ValueError, match="more than 0.5 lines"):
        op.choose_presets(SAMPLES, max_lines=0.5)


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
    near = op.near(detector, op.Sample({"f": 0.4, "i": 6, "b": True}, 0, 0, 0, 0))
    assert near.params == [
        ("f", "float", 0.0, 1.4, 0.5),
        ("i", "int", 5, 7, 1),
        ("b", "bool", 0, 1, 1),
    ]


def test_merged_scores_are_means_over_all_images() -> None:
    """Groups count by their number of images, whatever order they come in."""
    a = [sample("a", 0.1, 0.2, 0.3, 6), sample("b", 0.4, 0.4, 0.4)]
    b = [sample("b", 0.1, 0.1, 0.1), sample("a", 0.4, 0.2, 0.0, 9)]
    assert op.merge_scores([(2, a), (1, b)]) == [
        sample("a", 0.2, 0.2, 0.2, 7),
        sample("b", 0.3, 0.3, 0.3),
    ]


def test_parameters_drawn_twice_count_once() -> None:
    """A sample keeps its scores, however often a search draws it."""
    twice = [sample("a", 0.4, 0.5, 0.6, 7), sample("a", 0.4, 0.5, 0.6, 7)]
    assert op.merge_scores([(2, twice), (1, twice)]) == [sample("a", 0.4, 0.5, 0.6, 7)]


def rectangles(folder: Path) -> tuple[list[tuple[str, np.ndarray]], Path]:
    """Write two photos of a rectangle and their ground truth."""
    images = []
    rows = ["image_name,x1,y1,x2,y2"]
    for number, right in enumerate((60, 90)):
        image = np.full((100, 120), 40, np.uint8)
        image[30:70, 30:right] = 200
        images.append((f"{number}.png", image))
        Image.fromarray(image).save(folder / f"{number}.png")
        ends = [(30, 30), (right, 30), (right, 70), (30, 70)]
        rows += [
            f"{number}.png,{x1 - 0.5},{y1 - 0.5},{x2 - 0.5},{y2 - 0.5}"
            for (x1, y1), (x2, y2) in zip(ends, ends[1:] + ends[:1])
        ]
    csv_path = folder / "gt.csv"
    csv_path.write_text("\n".join(rows) + "\n")
    return images, csv_path


@pytest.mark.parametrize("measure", ["endpoints", "coverage"])
def test_jobs_share_the_samples_of_a_seed(tmp_path: Path, measure: str) -> None:
    """Two groups of images score the same samples as one group of both."""
    images, csv_path = rectangles(tmp_path)
    detector = next(d for d in op.DETECTOR_DEFS if d.name == "LsdEL")

    def score(group: list[tuple[str, np.ndarray]]) -> tuple[int, list[op.Sample]]:
        job = op.SearchJob(
            detector, group, [csv_path], 5, measure, 5.0, 42, False, False
        )
        return len(group), op.score_samples(job)

    whole = op.merge_scores([score(images)])
    assert len(whole) == 5
    assert max(s.recall for s in whole) > 0.5
    assert max(s.lines for s in whole) >= 4
    assert op.merge_scores([score(images[:1]), score(images[1:])]) == whole


def test_color_images_are_in_the_order_of_opencv(tmp_path: Path) -> None:
    """Blue comes first, as in the images the line analyzer reads."""
    Image.new("RGB", (4, 3), (10, 20, 30)).save(tmp_path / "a.png")
    ((_, image),) = op.load_images([tmp_path], {"a.png"}, color=True)
    assert image.shape == (3, 4, 3)
    assert image[0, 0].tolist() == [30, 20, 10]


def test_jobs_share_the_samples_of_any_seed(tmp_path: Path) -> None:
    """With the seed 0, the processes still draw the same samples."""
    _, csv_path = rectangles(tmp_path)
    args = argparse.Namespace(
        ground_truth=[str(csv_path)],
        image_dir=[str(tmp_path)],
        detectors=["LsdEL"],
        samples=6,
        jobs=2,
        seed=0,
        max_images=0,
        measure="coverage",
        match_threshold=5.0,
        max_lines=0,
        min_recall_share=0.5,
        min_precision_share=0.75,
        refine=False,
    )
    results = op.run_optimization(args)
    assert results["metadata"]["seed"] > 0
    # 6 samples, then 2 near each of the 3 presets
    assert results["detectors"]["LsdEL"]["fast"]["configs_evaluated"] == 12


@pytest.mark.parametrize("name", ["LsdEL", "LsdHoughP"])
def test_presets_score_as_in_their_search(tmp_path: Path, name: str) -> None:
    """Scoring a file of presets on the same photos gives the scores in it."""
    _, csv_path = rectangles(tmp_path)
    args = argparse.Namespace(
        ground_truth=[str(csv_path)],
        image_dir=[str(tmp_path)],
        detectors=[name],
        samples=30,
        jobs=2,
        seed=1,
        max_images=0,
        measure="coverage",
        match_threshold=5.0,
        max_lines=0,
        min_recall_share=0.5,
        min_precision_share=0.75,
        refine=False,
        score=str(tmp_path / "presets.json"),
        preset_of=None,
    )
    results = op.run_optimization(args)
    Path(args.score).write_text(json.dumps(results))
    for preset, scored in op.score_presets(args)[name].items():
        wanted = results["detectors"][name][preset]
        assert scored.f1 > 0
        assert scored.f1 == pytest.approx(wanted["f1"], abs=1e-3)
        assert scored.lines == pytest.approx(wanted["lines_per_image"])


def test_a_detector_is_scored_with_the_presets_of_another(tmp_path: Path) -> None:
    """``--preset-of`` takes another detector's parameters, if they are all there."""
    _, csv_path = rectangles(tmp_path)
    presets = json.loads(
        (Path(__file__).parents[3] / "resources/presets/lsd_presets.json").read_text()
    )["detectors"]
    args = argparse.Namespace(
        ground_truth=[str(csv_path)],
        image_dir=[str(tmp_path)],
        detectors=["LsdEP"],
        jobs=1,
        seed=1,
        max_images=0,
        measure="coverage",
        match_threshold=5.0,
        refine=False,
        score=str(tmp_path / "presets.json"),
        preset_of="LsdEL",
    )
    path = Path(args.score)
    path.write_text(json.dumps({"detectors": presets}))
    borrowed = op.score_presets(args)["LsdEP"]

    presets["LsdEP"] = presets["LsdEL"]
    path.write_text(json.dumps({"detectors": presets}))
    args.preset_of = None
    assert op.score_presets(args)["LsdEP"] == borrowed

    args.detectors = None
    args.preset_of = "LsdEL"
    two = {name: presets[name] for name in ("LsdEL", "LsdEP", "LsdEL SQ Odd")}
    path.write_text(json.dumps({"detectors": two}))
    with mock.patch.object(op, "score_groups", return_value=[borrowed["fast"]]):
        assert list(op.score_presets(args)) == ["LsdEL SQ Odd"]

    path.write_text(json.dumps({"detectors": presets}))
    args.detectors = ["LsdEP"]
    args.preset_of = "LsdHoughP"
    with pytest.raises(ValueError, match="do not set"):
        op.score_presets(args)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
