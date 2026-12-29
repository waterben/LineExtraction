#!/usr/bin/env python3
"""Measure line matching and 3D lines of a stereo pair on Middlebury scenes.

Runs every matcher of :class:`lsfm_analyzer.Pair` on the training scenes of the
Middlebury Stereo Evaluation v3 and scores it against their ground truth
disparity. The data is not part of the repository; download it first with
``tools/scripts/setup_mdb_dataset.sh --resolution Q``.

Usage::

    bazel run -c opt //evaluation/python:stereo_lines_report -- \\
        --data $PWD/resources/datasets/MDB/MiddEval3-Q

``--table`` chooses what is measured: the matchers with their defaults, one
value of a matcher changed at a time, the least angle to the epipolar line, or
``lsfm.reconstruction.reconstruct_lines_stereo``.

The numbers of ``docs/results/stereo-lines.md`` come from this tool.
"""

from __future__ import annotations

import argparse
import time
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from PIL import Image

from lsfm.reconstruction import StereoConfig, reconstruct_lines_stereo
from lsfm_analyzer import MATCHERS, AnalyzerError, Calibration, Pair

#: Sample points along a left line.
_SAMPLES = 25

#: Largest distance in pixels of a shifted left point to the right line.
_TOLERANCE = 2.0

#: Least share of shifted left points that lie beside the right line's segment.
_OVERLAP = 0.3

#: Matcher values to measure one at a time, for the report's table of defaults.
_VARIATIONS: tuple[tuple[str, dict[str, object]], ...] = (
    ("lbd", {"ratio": 1.0}),
    ("lbd", {"ratio": 0.95}),
    ("lbd", {"ratio": 0.85}),
    ("lbd", {"rotation": False}),
    ("stereo", {"max_distance": 0.6}),
    ("stereo", {"max_distance": 0.4}),
    ("pairwise", {"neighbors": 2}),
    ("pairwise", {"neighbors": 5}),
    ("pairwise", {"neighbors": 20}),
)

#: Least angles to the epipolar line to measure, in degrees.
_MIN_ANGLES = (0.5, 2.0, 5.0, 10.0, 20.0)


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

    scenes: int = 0  # those the matcher ran on
    matches: int = 0
    correct: int = 0
    possible: int = 0
    lines3d: int = 0
    seconds: float = 0.0
    errors: tuple[float, ...] = ()


@dataclass(frozen=True)
class Setting:
    """One way to match and reconstruct: a matcher, its values, the least angle."""

    matcher: str
    values: Mapping[str, object] = field(default_factory=dict)
    min_angle: float | None = None


def measure(
    scenes: Iterable[Path],
    truth_root: Path,
    settings: Mapping[str, Setting],
    detector: str = "LsdCC",
) -> tuple[dict[str, Row], int]:
    """Run each setting on each scene, on one detection per scene.

    :return: The sums by the setting's name, and the number of scenes.
    """
    rows = {label: Row() for label in settings}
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
        for label, setting in settings.items():
            row = rows[label]
            long_enough = setting.values.get("min_length", 15.0)
            left_long = np.hypot(*(left[:, 2:4] - left[:, :2]).T) >= long_enough
            right_long = np.hypot(*(right[:, 2:4] - right[:, :2]).T) >= long_enough
            start = time.perf_counter()
            try:
                found = pair.match(setting.matcher, **setting.values)
                options = (
                    {}
                    if setting.min_angle is None
                    else {"min_angle": setting.min_angle}
                )
                lines3d = pair.reconstruct(**options)
            except AnalyzerError as error:
                print(f"{scene.name} {label}: {error}")
                continue
            row.seconds += time.perf_counter() - start
            row.scenes += 1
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


def defaults_table(scenes: list[Path], truth_root: Path, detector: str) -> str:
    """Measure each of :data:`_VARIATIONS` and write them as a Markdown table."""
    settings = {}
    for name, values in _VARIATIONS:
        label = ", ".join(f"`{key}` {value}" for key, value in values.items())
        settings[f"`{name}`, {label}"] = Setting(name, values)
    rows, _ = measure(scenes, truth_root, settings, detector)
    head = (
        "| Matcher and value | Correct | Found | Scenes | Seconds |\n"
        "| --- | ---: | ---: | ---: | ---: |\n"
    )
    body = [
        f"| {label} "
        f"| {100 * row.correct / max(row.matches, 1):.0f} % "
        f"| {100 * row.correct / max(row.possible, 1):.0f} % "
        f"| {row.scenes} "
        f"| {row.seconds / max(row.scenes, 1):.2f} |"
        for label, row in rows.items()
    ]
    return head + "\n".join(body) + "\n"


def min_angle_table(scenes: list[Path], truth_root: Path, detector: str) -> str:
    """Measure the ``stereo`` matcher's 3D lines at each of :data:`_MIN_ANGLES`."""
    settings = {
        f"{angle:g}°": Setting("stereo", min_angle=angle) for angle in _MIN_ANGLES
    }
    rows, count = measure(scenes, truth_root, settings, detector)
    head = (
        "| `min_angle` | 3D lines | Depth error, median | Within 2 % |\n"
        "| ---: | ---: | ---: | ---: |\n"
    )
    body = []
    for label, row in rows.items():
        errors = np.array(row.errors)
        body.append(
            f"| {label} | {row.lines3d / count:.0f} "
            f"| {100 * np.median(errors):.2f} % "
            f"| {100 * (errors <= 0.02).mean():.0f} % |"
        )
    return head + "\n".join(body) + "\n"


def helper_table(scenes: list[Path], truth_root: Path) -> str:
    """Measure ``reconstruct_lines_stereo`` of ``lsfm``, with and without its ratio test."""
    rows = [
        "| Ratio test | Matches | Correct | 3D lines |",
        "| --- | ---: | ---: | ---: |",
    ]
    default = StereoConfig().ratio_threshold
    for label, ratio in (("off", 1.0), (f"{default} (default)", default)):
        config = StereoConfig(ratio_threshold=ratio)
        matches = correct = lines3d = 0
        for scene in scenes:
            calibration = Calibration.middlebury(
                (scene / "calib.txt").read_text(encoding="utf-8")
            )
            left, right = (
                np.array(Image.open(scene / name).convert("L"))
                for name in ("im0.png", "im1.png")
            )
            result = reconstruct_lines_stereo(
                left, right, calibration.left, calibration.right, config
            )
            segments = [
                np.array([segment.end_points() for segment in side]).reshape(-1, 4)
                for side in (result.segments_left, result.segments_right)
            ]
            disparity = _foreground(
                read_pfm(truth_root / scene.name / "disp0GT.pfm")
            )
            truth = truths(segments[0], disparity)
            matches += len(result.matches)
            correct += sum(
                bool(partners(truth[a], segments[1])[b]) for a, b in result.matches
            )
            lines3d += result.n_lines_3d
        rows.append(
            f"| {label} | {matches / len(scenes):.0f} "
            f"| {100 * correct / max(matches, 1):.0f} % "
            f"| {lines3d / len(scenes):.0f} |"
        )
    return "\n".join(rows) + "\n"


def main() -> None:
    """Parse the arguments, measure and print the table."""
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--data", type=Path, required=True, help="scene folders")
    parser.add_argument(
        "--truth", type=Path, help="disp0GT folders (default: the scene folders)"
    )
    parser.add_argument("--detector", default="LsdCC")
    parser.add_argument("--min-angle", type=float, default=None)
    parser.add_argument(
        "--table",
        choices=["matchers", "defaults", "min-angle", "helper"],
        default="matchers",
        help="what to measure (default: matchers)",
    )
    args = parser.parse_args()
    truth_root = args.truth or args.data
    scenes = sorted(
        path
        for path in args.data.iterdir()
        if (truth_root / path.name / "disp0GT.pfm").is_file()
    )
    if not scenes:
        parser.error("no scene with ground truth found")
    print(f"{len(scenes)} scenes\n")
    if args.table == "defaults":
        print(defaults_table(scenes, truth_root, args.detector))
    elif args.table == "min-angle":
        print(min_angle_table(scenes, truth_root, args.detector))
    elif args.table == "helper":
        print(helper_table(scenes, truth_root))
    else:
        rows, count = measure(
            scenes,
            truth_root,
            {name: Setting(name, min_angle=args.min_angle) for name in MATCHERS},
            args.detector,
        )
        print(f"detector {args.detector}\n")
        print(table(rows, count))


if __name__ == "__main__":
    main()
