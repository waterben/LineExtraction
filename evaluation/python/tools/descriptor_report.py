#!/usr/bin/env python3
"""Measure the left-right and the generic line descriptors on photos, beside LBD.

``LsdCC`` detects the segments of two HPatches pictures of one scene, each
descriptor describes them, and every pair of segments that are each other's
closest is a match. A match is right if the two segments correspond under the
true homography.

Usage::

    ./tools/scripts/setup_hpatches.sh
    bazel run -c opt //evaluation/python:descriptor_report

Output: the Markdown table of ``docs/results/line-descriptors.md``.
"""

from __future__ import annotations

import argparse
import statistics
import sys
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from PIL import Image

import le_geometry
import le_imgproc
import le_lfd
import le_lsd
import line_descriptors
from lsfm.data import HPATCHES_LINE_SEQUENCES, TestImages
from lsfm.synthetic.evaluation import line_correspondences

#: Pictures are reduced to this longer side, and shorter segments are dropped.
MAX_SIZE, MIN_LENGTH = 800, 15.0

#: How many of the closest matches the last score counts.
BEST = 30

#: Name, left-right, what is read, offset of the first band.
DESCRIPTORS = (
    ("Generic, image", False, "img", -1.0),
    ("Generic, gradient", False, "grad", -1.0),
    ("Generic, gradient and image", False, "gradimg", -1.0),
    ("Left-right, image", True, "img", -1.0),
    ("Left-right, gradient", True, "grad", -1.0),
    ("Left-right, gradient and image", True, "gradimg", -1.0),
    ("Left-right, image, pos 2", True, "img", 2.0),
    ("Left-right, gradient, pos 2", True, "grad", 2.0),
    ("Left-right, gradient and image, pos 2", True, "gradimg", 2.0),
)


@dataclass(frozen=True)
class Picture:
    """The segments of one picture and what a descriptor reads of it."""

    data: dict[str, NDArray[np.generic]]
    lines: list[le_geometry.LineSegment_f64]
    rows: NDArray[np.float64]


def describe(path: str) -> tuple[Picture, float]:
    """Read a picture, reduce it and detect its segments.

    :return: The picture and the factor it was reduced by.
    """
    image = Image.open(path).convert("L")
    scale = min(1.0, MAX_SIZE / max(image.size))
    if scale < 1.0:
        image = image.resize(
            (int(image.width * scale), int(image.height * scale)), Image.LANCZOS
        )
    gray = np.array(image)
    detector = le_lsd.LsdCC()
    detector.detect(gray)
    rows = np.array(
        [(*s.start_point(), *s.end_point()) for s in detector.line_segments()],
        dtype=np.float64,
    ).reshape(-1, 4)
    rows = rows[
        np.hypot(rows[:, 2] - rows[:, 0], rows[:, 3] - rows[:, 1]) >= MIN_LENGTH
    ]
    gradient = le_imgproc.SobelGradient()
    gradient.process(gray)
    data = {
        "img": gray,
        "gx": np.asarray(gradient.gx()).copy(),
        "gy": np.asarray(gradient.gy()).copy(),
    }
    lines = [le_geometry.LineSegment_f64.from_endpoints(*row) for row in rows]
    return Picture(data, lines, rows), scale


def lbd_distances(first: Picture, second: Picture) -> NDArray[np.float64]:
    """The distance of every pair of segments by ``FdcLBD`` with its defaults."""
    # The binding reads the gradients as its own type and does not check it.
    matcher = le_lfd.BruteForceLBD_f64()
    described = [
        le_lfd.FdcLBD_f64(
            picture.data["gx"].astype(np.float64), picture.data["gy"].astype(np.float64)
        ).create_list(picture.lines)
        for picture in (first, second)
    ]
    matcher.train(described[0], described[1])
    ret = np.full((len(first.lines), len(second.lines)), np.inf)
    for match in matcher.knn(len(second.lines)):
        ret[match.query_idx, match.match_idx] = match.distance
    return ret


@dataclass(frozen=True)
class Scores:
    """The matches of one descriptor on one pair of pictures."""

    matches: int
    right: int
    findable: int
    precision: float
    best: float


def score(distance: NDArray[np.float64], truth: NDArray[np.bool_]) -> Scores:
    """Match the segments that are each other's closest and count the right ones."""
    distance = np.where(np.isfinite(distance), distance, np.inf)
    forward = distance.argmin(axis=1)
    backward = distance.argmin(axis=0)
    first = np.flatnonzero(backward[forward] == np.arange(len(forward)))
    second = forward[first]
    order = np.argsort(distance[first, second], kind="stable")
    right = truth[first, second][order]
    return Scores(
        len(right),
        int(right.sum()),
        int(truth.any(axis=1).sum()),
        100 * float(right.mean()) if len(right) else 0.0,
        100 * float(right[:BEST].mean()) if len(right) else 0.0,
    )


def table(rows: Sequence[tuple[str, list[Scores]]]) -> str:
    """Format the means over the pairs as a Markdown table."""
    out = [
        "| Descriptor | Matches | Right | Precision | 30 best right | Found of the findable |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for name, scores in rows:
        out.append(
            f"| {name} | {statistics.fmean(s.matches for s in scores):.0f} "
            f"| {statistics.fmean(s.right for s in scores):.0f} "
            f"| {statistics.fmean(s.precision for s in scores):.1f} % "
            f"| {statistics.fmean(s.best for s in scores):.1f} % "
            f"| {statistics.fmean(100 * s.right / max(s.findable, 1) for s in scores):.1f} % |"
        )
    return "\n".join(out)


def main(argv: Sequence[str] | None = None) -> int:
    """Print the table of the report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequences", nargs="+", default=list(HPATCHES_LINE_SEQUENCES))
    args = parser.parse_args(argv)

    images = TestImages()
    scores: dict[str, list[Scores]] = {"LBD": []}
    scores.update({name: [] for name, *_ in DESCRIPTORS})
    for sequence in args.sequences:
        for index in range(2, 7):
            reference, target, homography = images.hpatches_pair(sequence, index)
            first, a = describe(str(reference))
            second, b = describe(str(target))
            homography = (
                np.diag([b, b, 1.0]) @ homography @ np.diag([1 / a, 1 / a, 1.0])
            )
            truth = line_correspondences(first.rows, second.rows, homography)
            scores["LBD"].append(score(lbd_distances(first, second), truth))
            for name, left_right, helper, pos in DESCRIPTORS:
                distance = line_descriptors.distances(
                    left_right,
                    helper,
                    first.data,
                    first.lines,
                    second.data,
                    second.lines,
                    pos,
                )
                scores[name].append(score(np.asarray(distance), truth))
    print(table(list(scores.items())))
    return 0


if __name__ == "__main__":
    sys.exit(main())
