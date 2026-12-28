#!/usr/bin/env python3
"""Measure the line analyzer's detector comparison and parameter search.

For every MIT detector with presets, the search tries random parameter sets on
the training photos and the best set is then scored on the test photos, beside
the detector's "balanced" preset. ``lsfm_analyzer.compare`` scores both, one
photo at a time, and its shortest detection time is reported. The scores are by
shared length, so the ground truth has to mark every line.

Usage::

    ./tools/scripts/setup_york_urban_lines.sh
    bazel run -c opt //evaluation/python:parameter_search_report -- --jobs 4 \\
        --image-dir $PWD/resources/datasets/YorkUrban/images \\
        --train $PWD/resources/datasets/ground_truth/york_urban_lines_train_gt.csv \\
        --test $PWD/resources/datasets/ground_truth/york_urban_lines_test_gt.csv

Output: the Markdown tables of ``reports/parameter_search_report.md``.
"""

from __future__ import annotations

import argparse
import multiprocessing
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

import le_algorithm
from lsfm_analyzer import Candidate, Session, compare, search_parameters

#: The MIT detectors of ``le_lsd`` that have presets.
DETECTORS = (
    "LsdCC",
    "LsdCP",
    "LsdBurns",
    "LsdFBW",
    "LsdEL",
    "LsdEP",
    "LsdHoughP",
)

#: The most lines per photo the "balanced" presets were chosen with.
MAX_LINES = 400

#: The sample counts at which the best score so far is noted.
CHECKPOINTS = (50, 100, 200, 500)

_Photo = tuple[bytes, NDArray[np.float64]]


@dataclass(frozen=True)
class Scores:
    """Means over the test photos of one detector with one set of values."""

    precision: float
    recall: float
    f1: float
    lines: float
    milliseconds: float


@dataclass(frozen=True)
class Row:
    """What one detector reached."""

    detector: str
    preset: Scores
    best: Scores
    limited: Scores | None
    train: dict[int, float]
    seconds: float


def load_photos(image_dir: Path, csv_path: Path) -> list[_Photo]:
    """Read the photos a ground truth file names, with their truth lines."""
    photos = []
    for entry in le_algorithm.GroundTruthLoader.load_csv(str(csv_path)):
        truth = np.array(
            [(*s.start_point(), *s.end_point()) for s in entry.segments],
            dtype=np.float64,
        )
        photos.append(((image_dir / entry.image_name).read_bytes(), truth))
    return photos


def score(candidate: Candidate, photos: list[_Photo]) -> Scores:
    """Run one candidate on every photo and take the means of its scores."""
    session = Session()
    precision, recall, f1, lines, seconds = [], [], [], [], []
    for image, truth in photos:
        session.load_image(image)
        session.load_ground_truth(
            "".join(f"{a},{b},{c},{d}\n" for a, b, c, d in truth.tolist())
        )
        (entry,) = compare(session, [candidate], repeats=3)
        if entry.coverage is None:
            raise RuntimeError(f"{candidate.detector}: {entry.error}")
        precision.append(entry.coverage.precision)
        recall.append(entry.coverage.recall)
        f1.append(entry.coverage.f1)
        lines.append(len(entry.lines))
        seconds.append(entry.seconds)
    return Scores(
        statistics.fmean(precision),
        statistics.fmean(recall),
        statistics.fmean(f1),
        statistics.fmean(lines),
        1000 * statistics.median(seconds),
    )


def search(
    job: tuple[str, int, Path, Path],
) -> tuple[str, dict[str, object], dict[str, object] | None, dict[int, float], float]:
    """Search one detector on the training photos.

    :return: The detector, the best values, the best with at most
        ``MAX_LINES`` lines per photo, the best score at each checkpoint and the
        time taken.
    """
    detector, samples, image_dir, train = job
    session = Session(detector)
    session.apply_preset("balanced")  # for what the search does not set
    reached: dict[int, float] = {}

    def progress(done: int, total: int, best: float) -> None:
        if done in CHECKPOINTS or done == total:
            reached[done] = best

    start = time.perf_counter()
    found = search_parameters(
        session,
        images=load_photos(image_dir, train),
        samples=samples,
        measure="coverage",
        progress=progress,
    )
    seconds = time.perf_counter() - start
    if found.best is None:
        raise RuntimeError(f"{detector}: {found.error}")
    within = [trial for trial in found.trials if trial.lines <= MAX_LINES]
    limited = dict(within[0].values) if within else None
    print(f"{detector}: searched in {seconds:.0f} s", file=sys.stderr, flush=True)
    return detector, dict(found.best.values), limited, reached, seconds


def tables(rows: list[Row], samples: int) -> str:
    """Write the results as Markdown."""
    out = [
        "| Detector | Set | P | R | F1 | Lines per photo | ms per photo |",
        "|:---------|:----|--:|--:|---:|----------------:|-------------:|",
    ]
    for row in rows:
        sets = [("balanced preset", row.preset), ("search", row.best)]
        if row.limited is not None:
            sets.append((f"search, up to {MAX_LINES} lines", row.limited))
        out += [
            f"| {row.detector} | {name} | {s.precision:.3f} | {s.recall:.3f} | "
            f"{s.f1:.3f} | {s.lines:.0f} | {s.milliseconds:.1f} |"
            for name, s in sets
        ]
    points = sorted({done for row in rows for done in row.train if done <= samples})
    out += [
        "",
        "| Detector | " + " | ".join(f"{p} sets" for p in points) + " | Search s |",
        "|:---------|" + "-------:|" * (len(points) + 1),
    ]
    out += [
        f"| {row.detector} | "
        + " | ".join(f"{row.train[p]:.3f}" for p in points)
        + f" | {row.seconds:.0f} |"
        for row in rows
    ]
    return "\n".join(out)


def main() -> None:
    """Search every detector and print the tables."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--image-dir", type=Path, required=True)
    parser.add_argument("--train", type=Path, required=True)
    parser.add_argument("--test", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=500)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--detectors", nargs="+", default=list(DETECTORS))
    args = parser.parse_args()

    jobs = [(d, args.samples, args.image_dir, args.train) for d in args.detectors]
    with multiprocessing.Pool(args.jobs) as pool:
        found = pool.map(search, jobs, chunksize=1)

    # one at a time, so that the detection times do not disturb each other
    photos = load_photos(args.image_dir, args.test)
    rows = []
    for detector, best, limited, reached, seconds in found:
        rows.append(
            Row(
                detector,
                score(Candidate(detector, preset="balanced"), photos),
                score(Candidate(detector, preset="balanced", values=best), photos),
                None
                if limited is None
                else score(
                    Candidate(detector, preset="balanced", values=limited), photos
                ),
                reached,
                seconds,
            )
        )
        print(f"{detector}: best {best}, limited {limited}", file=sys.stderr)
    print(tables(rows, args.samples))


if __name__ == "__main__":
    main()
