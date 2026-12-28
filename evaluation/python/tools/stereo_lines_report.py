#!/usr/bin/env python3
"""Measure line matching and 3D lines of a stereo pair on Middlebury scenes.

Runs every matcher of :class:`lsfm_analyzer.Pair` on the training scenes of the
Middlebury Stereo Evaluation v3 and scores it against their ground truth
disparity. The data is not part of the repository; download it first, the
pairs with ``tools/scripts/setup_mdb_dataset.sh --resolution Q`` and the ground
truth as ``MiddEval3-GT0-Q.zip`` from the same place.

Usage::

    bazel run -c opt //evaluation/python:stereo_lines_report -- \\
        --data $PWD/resources/datasets/MDB/MiddEval3-Q \\
        --truth <folder with scene/disp0GT.pfm>

The numbers of ``evaluation/python/reports/stereo_lines_report.md`` come from
this tool.
"""

from __future__ import annotations

import argparse
import time
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from PIL import Image

from lsfm_analyzer import MATCHERS, AnalyzerError, Calibration, Pair

#: Sample points along a left line.
_SAMPLES = 25

#: Largest distance in pixels of a shifted left point to the right line.
_TOLERANCE = 2.0

#: Least share of shifted left points that lie beside the right line's segment.
_OVERLAP = 0.3


def read_pfm(path: Path) -> NDArray[np.float32]:
    """Read a one channel PFM file, top row first; unknown values are inf."""
    with path.open("rb") as file:
        if file.readline().strip() != b"Pf":
            raise ValueError(f"{path} is not a one channel PFM file")
        width, height = map(int, file.readline().split())
        scale = float(file.readline())
        data = np.frombuffer(file.read(), "<f4" if scale < 0 else ">f4")
    return np.flipud(data.reshape(height, width)).astype(np.float32)


def _foreground(disparity: NDArray[np.float32]) -> NDArray[np.float32]:
    """Give each pixel the largest known disparity of its 3 x 3 neighborhood.

    A line at a depth edge belongs to the nearer side, whichever pixel it
    falls on.
    """
    known = np.where(np.isfinite(disparity), disparity, -np.inf)
    padded = np.pad(known, 1, constant_values=-np.inf)
    best = np.full(disparity.shape, -np.inf, np.float32)
    for dy in range(3):
        for dx in range(3):
            height, width = disparity.shape
            best = np.maximum(best, padded[dy : dy + height, dx : dx + width])
    return np.where(np.isfinite(best), best, np.nan)


@dataclass
class Truth:
    """The ground truth of one left line: its points and their disparities."""

    points: NDArray[np.float64]  # (k, 2), in the left picture
    disparity: NDArray[np.float64]  # (k,)


def truths(lines: NDArray[np.float64], disparity: NDArray[np.float32]) -> list[Truth]:
    """Sample each left line where the disparity is known."""
    height, width = disparity.shape
    share = np.linspace(0.05, 0.95, _SAMPLES)[:, None]
    found = []
    for row in lines[:, :4]:
        points = row[:2] + share * (row[2:] - row[:2])
        columns = np.clip(np.rint(points[:, 0]).astype(int), 0, width - 1)
        rows = np.clip(np.rint(points[:, 1]).astype(int), 0, height - 1)
        values = disparity[rows, columns].astype(np.float64)
        known = np.isfinite(values)
        found.append(Truth(points[known], values[known]))
    return found


def partners(truth: Truth, lines: NDArray[np.float64]) -> NDArray[np.bool_]:
    """Tell which right lines show the line of one left line."""
    if len(truth.points) < 5 or not len(lines):
        return np.zeros(len(lines), bool)
    shifted = truth.points - np.column_stack(
        [truth.disparity, np.zeros(len(truth.disparity))]
    )
    start, end = lines[:, :2], lines[:, 2:4]
    length = np.linalg.norm(end - start, axis=1)
    unit = (end - start) / length[:, None]
    offset = shifted[:, None, :] - start[None]
    along = np.einsum("klc,lc->kl", offset, unit)
    across = np.abs(offset[..., 0] * unit[:, 1] - offset[..., 1] * unit[:, 0])
    near = np.median(across, axis=0) <= _TOLERANCE
    beside = ((along >= 0) & (along <= length)).mean(axis=0) >= _OVERLAP
    return np.asarray(near & beside)


def depth_errors(
    segments: NDArray[np.float64],
    truth: list[Truth],
    left_rows: NDArray[np.int32],
    calibration: Calibration,
    doffs: float,
) -> NDArray[np.float64]:
    """Give each 3D line's median relative depth error against the disparity."""
    focal = calibration.left.focal[0]
    cx, cy = calibration.left.offset
    baseline = calibration.right.origin[0]
    errors = []
    for segment, row in zip(segments, left_rows):
        sample = truth[row]
        if not len(sample.points):
            continue
        rays = np.column_stack(
            [
                (sample.points[:, 0] - cx) / focal,
                (sample.points[:, 1] - cy) / focal,
                np.ones(len(sample.points)),
            ]
        )
        origin, direction = segment[:3], segment[3:] - segment[:3]
        direction = direction / np.linalg.norm(direction)
        # the closest point of each viewing ray (from 0) to the 3D line
        cross = rays @ direction
        square = np.einsum("kc,kc->k", rays, rays)
        t = (rays @ origin - cross * (direction @ origin)) / (square - cross**2)
        expected = baseline * focal / (sample.disparity + doffs)
        errors.append(np.median(np.abs(t - expected) / expected))
    return np.array(errors)


@dataclass
class Row:
    """The sums of one matcher over the scenes."""

    matches: int = 0
    correct: int = 0
    possible: int = 0
    lines3d: int = 0
    seconds: float = 0.0
    errors: tuple[float, ...] = ()


def measure(
    scenes: Iterable[Path],
    truth_root: Path,
    matchers: Mapping[str, Mapping[str, object]],
    detector: str = "LsdCC",
    min_angle: float | None = None,
) -> tuple[dict[str, Row], int]:
    """Run each matcher on each scene.

    :return: The sums by matcher name, and the number of scenes.
    """
    rows = {name: Row() for name in matchers}
    count = 0
    for scene in sorted(scenes):
        disparity_file = truth_root / scene.name / "disp0GT.pfm"
        if not disparity_file.is_file():
            continue
        count += 1
        calib_text = (scene / "calib.txt").read_text(encoding="utf-8")
        calibration = Calibration.middlebury(calib_text)
        doffs = calibration.right.offset[0] - calibration.left.offset[0]
        pair = Pair(detector)
        for session, name in ((pair.left, "im0.png"), (pair.right, "im1.png")):
            session.load_image(np.array(Image.open(scene / name).convert("RGB")))
        left, right = pair.detect()
        pair.set_calibration(calibration)
        truth = truths(left, _foreground(read_pfm(disparity_file)))
        correct = [partners(sample, right) for sample in truth]
        for name, settings in matchers.items():
            row = rows[name]
            long_enough = settings.get("min_length", 15.0)
            left_long = np.hypot(*(left[:, 2:4] - left[:, :2]).T) >= long_enough
            right_long = np.hypot(*(right[:, 2:4] - right[:, :2]).T) >= long_enough
            start = time.perf_counter()
            try:
                found = pair.match(name, **settings)
                options = {} if min_angle is None else {"min_angle": min_angle}
                lines3d = pair.reconstruct(**options)
            except AnalyzerError as error:
                print(f"{scene.name} {name}: {error}")
                continue
            row.seconds += time.perf_counter() - start
            row.matches += len(found.pairs)
            row.correct += sum(bool(correct[a][b]) for a, b in found.pairs)
            row.possible += sum(
                1
                for index, marks in enumerate(correct)
                if left_long[index] and (marks & right_long).any()
            )
            row.lines3d += len(lines3d.segments)
            errors = depth_errors(
                lines3d.segments,
                truth,
                found.pairs[lines3d.matches, 0],
                calibration,
                doffs,
            )
            row.errors += tuple(errors.tolist())
    return rows, count


def table(rows: Mapping[str, Row], scenes: int) -> str:
    """Write the sums as a Markdown table of means over the scenes."""
    head = (
        "| Matcher | Matches | Correct | Found | 3D lines | Depth error, median "
        "| Within 2 % | Seconds |\n"
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n"
    )
    body = []
    for name, row in rows.items():
        errors = np.array(row.errors)
        body.append(
            f"| `{name}` | {row.matches / scenes:.0f} "
            f"| {100 * row.correct / max(row.matches, 1):.0f} % "
            f"| {100 * row.correct / max(row.possible, 1):.0f} % "
            f"| {row.lines3d / scenes:.0f} "
            f"| {100 * np.median(errors):.2f} % "
            f"| {100 * (errors <= 0.02).mean():.0f} % "
            f"| {row.seconds / scenes:.2f} |"
        )
    return head + "\n".join(body) + "\n"


def main() -> None:
    """Parse the arguments, measure and print the table."""
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--data", type=Path, required=True, help="scene folders")
    parser.add_argument("--truth", type=Path, required=True, help="disp0GT folders")
    parser.add_argument("--detector", default="LsdCC")
    parser.add_argument("--min-angle", type=float, default=None)
    args = parser.parse_args()
    rows, count = measure(
        (path for path in args.data.iterdir() if path.is_dir()),
        args.truth,
        {name: {} for name in MATCHERS},
        args.detector,
        args.min_angle,
    )
    if not count:
        parser.error("no scene with ground truth found")
    print(f"{count} scenes, detector {args.detector}\n")
    print(table(rows, count))


if __name__ == "__main__":
    main()
