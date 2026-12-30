#!/usr/bin/env python3
"""Measure joining detected lines and filtering them by their NFA.

A detector runs on every photo with one of its presets. Its lines are then
scored as they are, after each way to join them, and after each filter. The
ground truth has to mark every line, as the scores compare lengths.

Usage::

    ./tools/scripts/setup_york_urban_lines.sh
    bazel run -c opt //evaluation/python:line_joining_report -- \\
        --image-dir $PWD/resources/datasets/YorkUrban/images \\
        --truth $PWD/resources/datasets/ground_truth/york_urban_lines_test_gt.csv

Output: the Markdown tables of ``docs/results/line-joining.md``.
"""

from __future__ import annotations

import argparse
import statistics
import sys
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

import le_algorithm
import le_geometry
import le_imgproc
from lsfm_analyzer import Session

DETECTORS = ("LsdCC", "LsdCP", "LsdEL")

#: The largest mean end point distance of the whole-line score, in pixels.
ENDPOINT_DISTANCE = 5.0

#: How many lines the ranking table keeps per photo.
BEST = 100

Segments = list[le_geometry.LineSegment_f64]


@dataclass(frozen=True)
class Photo:
    """What a way of joining or filtering reads of one photo."""

    lines: Segments
    magnitude: NDArray[np.float64]
    gx: NDArray[np.float64]
    gy: NDArray[np.float64]
    truth: Segments


Step = Callable[[Photo], Segments]


def _unchanged(photo: Photo) -> Segments:
    return photo.lines


def _merge(photo: Photo) -> Segments:
    return le_algorithm.LineMerge().merge_lines(photo.lines)


def _continuity(photo: Photo) -> Segments:
    return le_algorithm.LineContinuityOptimizer().optimize(photo.lines)


def _continuity_gradient(threshold: float) -> Step:
    def step(photo: Photo) -> Segments:
        optimizer = le_algorithm.LineContinuityOptimizer(
            20, 5, 3, 10, le_algorithm.ContinuityMergeType.STANDARD, 2, threshold
        )
        return optimizer.optimize(photo.lines, photo.magnitude)

    return step


def _connect(max_distance: float) -> Step:
    def step(photo: Photo) -> Segments:
        connector = le_algorithm.LineConnect(15, 2, 10, 0, max_distance)
        return connector.connect_lines(photo.lines, photo.magnitude)

    return step


def _continuity_close(photo: Photo) -> Segments:
    """Join only lines that lie within 1 px of each other's straight line."""
    return le_algorithm.LineContinuityOptimizer(20, 5, 1, 10).optimize(photo.lines)


JOINING: tuple[tuple[str, Step], ...] = (
    ("as detected", _unchanged),
    ("LineMerge", _merge),
    ("LineContinuityOptimizer", _continuity),
    ("with distance_error 1", _continuity_close),
    ("with the gradient, threshold 10", _continuity_gradient(10)),
    ("with the gradient, threshold 50", _continuity_gradient(50)),
    ("LineConnect", _connect(1)),
    ("LineConnect, max_distance 2", _connect(2)),
    ("LineConnect, max_distance 3", _connect(3)),
)


def _contrast(photo: Photo) -> list[float]:
    return le_algorithm.line_nfa_contrast(photo.lines, photo.magnitude)


def _orientation(photo: Photo) -> list[float]:
    # which side a normal points to differs between the detectors, so the
    # better of the two sides counts
    flipped = [line.normal_flipped() for line in photo.lines]
    return np.maximum(
        le_algorithm.line_nfa_orientation(photo.lines, photo.gx, photo.gy),
        le_algorithm.line_nfa_orientation(flipped, photo.gx, photo.gy),
    ).tolist()


def _length(photo: Photo) -> list[float]:
    return [
        float(np.hypot(*np.subtract(a.end_point(), a.start_point())))
        for a in photo.lines
    ]


def _meaningful(values: Callable[[Photo], list[float]]) -> Step:
    """Keep the lines of which noise gives less than one (-log10 NFA >= 0)."""

    def step(photo: Photo) -> Segments:
        return [line for line, value in zip(photo.lines, values(photo)) if value >= 0]

    return step


def _best(values: Callable[[Photo], list[float]], count: int = BEST) -> Step:
    """Keep the ``count`` lines of the highest values, the earlier one first."""

    def step(photo: Photo) -> Segments:
        order = np.argsort(-np.asarray(values(photo)), kind="stable")[:count]
        return [photo.lines[i] for i in np.sort(order)]

    return step


FILTERS: tuple[tuple[str, Step], ...] = (
    ("as detected", _unchanged),
    ("contrast NFA below 1", _meaningful(_contrast)),
    ("orientation NFA below 1", _meaningful(_orientation)),
    (f"{BEST} longest", _best(_length)),
    (f"{BEST} best by contrast NFA", _best(_contrast)),
    (f"{BEST} best by orientation NFA", _best(_orientation)),
)


@dataclass(frozen=True)
class Scores:
    """Means over the photos of one way of joining or filtering."""

    precision: float
    recall: float
    f1: float
    whole: float
    lines: float
    length: float
    milliseconds: float


def score(photos: Sequence[Photo], step: Step) -> Scores:
    """Apply a step to every photo and take the means of the scores."""
    coverage = le_algorithm.CoverageMeasure()
    accuracy = le_algorithm.AccuracyMeasure_f64(ENDPOINT_DISTANCE)
    precision, recall, f1, whole, count, length, seconds = [], [], [], [], [], [], []
    for photo in photos:
        start = time.perf_counter()
        lines = step(photo)
        seconds.append(time.perf_counter() - start)
        covered = coverage.evaluate(lines, photo.truth)
        ends = np.array(
            [(*line.start_point(), *line.end_point()) for line in lines], np.float64
        ).reshape(-1, 4)
        precision.append(covered.precision)
        recall.append(covered.recall)
        f1.append(covered.f1)
        whole.append(accuracy.evaluate(lines, photo.truth).f1)
        count.append(len(lines))
        length.extend(np.hypot(ends[:, 2] - ends[:, 0], ends[:, 3] - ends[:, 1]))
    return Scores(
        statistics.fmean(precision),
        statistics.fmean(recall),
        statistics.fmean(f1),
        statistics.fmean(whole),
        statistics.fmean(count),
        statistics.fmean(length) if length else 0.0,
        1000 * statistics.median(seconds),
    )


def table(rows: Sequence[tuple[str, str, Scores]], column: str) -> str:
    """Format the scores as a Markdown table."""
    out = [
        f"| Detector | {column} | P | R | F1 | Whole lines F1 | Lines | Length (px) | ms |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    out += [
        f"| {detector} | {name} | {s.precision:.3f} | {s.recall:.3f} | {s.f1:.3f} "
        f"| {s.whole:.3f} | {s.lines:.0f} | {s.length:.1f} | {s.milliseconds:.1f} |"
        for detector, name, s in rows
    ]
    return "\n".join(out)


def load_photos(
    image_dir: Path, truth: Path, detector: str, preset: str
) -> list[Photo]:
    """Detect the lines of every photo the ground truth names."""
    session = Session(detector)
    session.apply_preset(preset)
    gradient = le_imgproc.SobelGradient()
    photos = []
    for entry in le_algorithm.GroundTruthLoader.load_csv(str(truth)):
        session.load_image((image_dir / entry.image_name).read_bytes())
        lines = [
            le_geometry.LineSegment_f64.from_endpoints(*row[:4])
            for row in session.detect().tolist()
        ]
        gradient.process(session.image)
        photos.append(
            Photo(
                lines,
                np.asarray(gradient.magnitude(), np.float64).copy(),
                np.asarray(gradient.gx(), np.float64).copy(),
                np.asarray(gradient.gy(), np.float64).copy(),
                [
                    le_geometry.LineSegment_f64.from_endpoints(
                        *a.start_point(), *a.end_point()
                    )
                    for a in entry.segments
                ],
            )
        )
    return photos


def main(argv: Sequence[str] | None = None) -> int:
    """Print the tables of the report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image-dir", type=Path, required=True)
    parser.add_argument("--truth", type=Path, required=True)
    parser.add_argument("--detectors", nargs="+", default=list(DETECTORS))
    args = parser.parse_args(argv)

    joined: list[tuple[str, str, Scores]] = []
    filtered: dict[str, list[tuple[str, str, Scores]]] = {}
    for preset in ("balanced", "accurate"):
        for detector in args.detectors:
            photos = load_photos(args.image_dir, args.truth, detector, preset)
            if preset == "balanced":
                joined += [
                    (detector, name, score(photos, step)) for name, step in JOINING
                ]
            filtered.setdefault(preset, []).extend(
                (detector, name, score(photos, step)) for name, step in FILTERS
            )

    print("## Joining, preset balanced\n")
    print(table(joined, "Joining"))
    for preset, rows in filtered.items():
        print(f"\n## Filtering by NFA, preset {preset}\n")
        print(table(rows, "Filter"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
