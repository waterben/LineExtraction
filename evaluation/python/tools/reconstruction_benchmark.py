#!/usr/bin/env python3
"""Benchmark 3D line reconstruction on stereo datasets.

Evaluates the stereo reconstruction pipeline on MDB (Middlebury) stereo
pairs, measuring:
- Detection / matching / triangulation throughput
- 3D line count and length distribution
- Reprojection error statistics
- Comparison of triangulation methods (midpoint, plane, OpenCV)

Usage::

    # Quick benchmark on default MDB scenes
    bazel run //evaluation/python:reconstruction_benchmark

    # Select specific scenes
    bazel run //evaluation/python:reconstruction_benchmark -- \\
        --scenes Adirondack Jadeplant Piano

    # Full benchmark with all methods
    bazel run //evaluation/python:reconstruction_benchmark -- \\
        --methods midpoint plane opencv --min-length 15

    # Depth of the 3D lines against Middlebury's disparity maps, which
    # MiddEval3-GT0-H.zip of https://vision.middlebury.edu/stereo/submit3/ holds
    bazel run -c opt //evaluation/python:reconstruction_benchmark -- \\
        --ground-truth $PWD/resources/datasets/MDB/MiddEval3-H

The reprojection error is the distance between the centers of a matched left
segment and of the 3D segment projected back into the left image.  The 3D
segment spans the rows of both segments, so the error says how much their ends
differ, and not how far the 3D line is from the truth; ``--ground-truth``
measures that.

Output:
    Per-scene and aggregate statistics printed to stdout.  ``--csv`` writes
    them to a file too.
"""

from __future__ import annotations

import argparse
import csv
import io
import logging
import os
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np

# Silence OpenCV parallel backend warnings on stderr
os.environ["OPENCV_LOG_LEVEL"] = "SILENT"

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Data class for per-scene results
# ---------------------------------------------------------------------------


@dataclass
class SceneResult:
    """Aggregated benchmark result for one scene / method combination.

    :param scene: Scene name.
    :param method: Triangulation method used.
    :param n_segs_left: Detected left segments.
    :param n_segs_right: Detected right segments.
    :param n_matches: Number of matches after filtering.
    :param n_3d: Number of reconstructed 3D lines.
    :param time_detect: Detection time (seconds).
    :param time_desc: Descriptor time (seconds).
    :param time_match: Matching time (seconds).
    :param time_triang: Triangulation time (seconds).
    :param time_check: Time of the neighbor check (seconds).
    :param time_total: Total pipeline time (seconds).
    :param reproj_median: Median reprojection error (px).
    :param reproj_mean: Mean reprojection error (px).
    :param reproj_max: Max reprojection error (px).
    :param length_median: Median 3D segment length.
    :param length_mean: Mean 3D segment length.
    :param depth_median: Median depth (z-coordinate of midpoints).
    :param across_median: Median of the reprojection error across the line (px).
    :param along_median: Median of the reprojection error along the line (px).
    :param depth_known: 3D segments whose depth the ground truth knows.
    :param depth_right: Of those, the segments within 5 % of the true depth.
    :param depth_error: Median relative error of the depth.
    """

    scene: str = ""
    method: str = ""
    n_segs_left: int = 0
    n_segs_right: int = 0
    n_matches: int = 0
    n_3d: int = 0
    time_detect: float = 0.0
    time_desc: float = 0.0
    time_match: float = 0.0
    time_triang: float = 0.0
    time_check: float = 0.0
    time_total: float = 0.0
    reproj_median: float = 0.0
    reproj_mean: float = 0.0
    reproj_max: float = 0.0
    length_median: float = 0.0
    length_mean: float = 0.0
    depth_median: float = 0.0
    across_median: float = 0.0
    along_median: float = 0.0
    depth_known: int = 0
    depth_right: int = 0
    depth_error: float = 0.0


# ---------------------------------------------------------------------------
# Ground truth
# ---------------------------------------------------------------------------


def read_pfm(path: Path) -> np.ndarray:
    """Read a little-endian PFM file of one channel, as Middlebury's.

    :param path: The file.
    :type path: Path
    :return: The values, the first row on top.
    :rtype: numpy.ndarray
    """
    with open(path, "rb") as f:
        if f.readline().strip() != b"Pf":
            raise ValueError(f"not a PFM file of one channel: {path}")
        width, height = (int(v) for v in f.readline().split())
        if float(f.readline()) >= 0:
            raise ValueError(f"not little-endian: {path}")
        data = np.frombuffer(f.read(), dtype="<f4")
    return data.reshape(height, width)[::-1]


def depth_error(
    segment: Any,
    line_3d: Any,
    disparity: np.ndarray,
    calib: dict[str, Any],
) -> float | None:
    """Relative error of the depth of a 3D line along its left segment.

    :param segment: The segment of the left image.
    :param line_3d: The 3D segment made of it.
    :param disparity: Ground truth disparity of the left image.
    :type disparity: numpy.ndarray
    :param calib: Calibration of the scene.
    :type calib: dict
    :return: Median over points of the segment, or ``None`` where the ground
        truth knows too little.
    :rtype: float or None
    """
    x1, y1, x2, y2 = segment.end_points()
    start = np.array(line_3d.start_point())
    along = np.array(line_3d.end_point()) - start
    errors = []
    for t in np.linspace(0.0, 1.0, 11):
        x, y = x1 + t * (x2 - x1), y1 + t * (y2 - y1)
        col, row = int(round(x)), int(round(y))
        if not (0 <= col < disparity.shape[1] and 0 <= row < disparity.shape[0]):
            continue
        d = float(disparity[row, col])
        if not np.isfinite(d):
            continue
        truth = calib["focal_x"] * calib["baseline"] / (d + calib["doffs"])
        ray = np.array(
            [
                (x - calib["offset_x"]) / calib["focal_x"],
                (y - calib["offset_y"]) / calib["focal_y"],
                1.0,
            ]
        )
        # the point of the 3D line that lies nearest to the viewing ray
        a, b, c = ray @ ray, ray @ along, along @ along
        denom = a * c - b * b
        if denom <= 1e-12 * a * c:
            continue
        v = (b * (ray @ start) - a * (along @ start)) / denom
        errors.append(abs(float(start[2] + v * along[2]) - truth) / truth)
    return float(np.median(errors)) if len(errors) >= 6 else None


# ---------------------------------------------------------------------------
# Core benchmark logic
# ---------------------------------------------------------------------------


def benchmark_scene(
    img_left: np.ndarray,
    img_right: np.ndarray,
    cam_left: Any,
    cam_right: Any,
    *,
    scene_name: str = "",
    method: str = "midpoint",
    min_length: float = 25.0,
    max_reproj: float = 10.0,
    ratio: float = 0.75,
    cross_check: bool = True,
    neighbor_check: bool = False,
    neighbor_count: int = 4,
    neighbor_tolerance: float = 0.05,
    disparity: np.ndarray | None = None,
    calib: dict[str, Any] | None = None,
) -> SceneResult:
    """Run the full reconstruction pipeline on a stereo pair.

    Delegates to :func:`lsfm.reconstruction.reconstruct_lines_stereo`
    for the actual work.

    :param img_left: Grayscale left image.
    :type img_left: numpy.ndarray
    :param img_right: Grayscale right image.
    :type img_right: numpy.ndarray
    :param cam_left: Left camera object.
    :param cam_right: Right camera object.
    :param scene_name: Label for the scene.
    :type scene_name: str
    :param method: Triangulation method (``"midpoint"``, ``"plane"``,
        ``"opencv"``).
    :type method: str
    :param min_length: Minimum 2D segment length in pixels.
    :type min_length: float
    :param max_reproj: Maximum reprojection error for filtering.
    :type max_reproj: float
    :param ratio: Largest share the distance of a match may be of the second
        best one; 1 keeps every match.
    :type ratio: float
    :param cross_check: Keep only matches that are the best of both lines.
    :type cross_check: bool
    :param neighbor_check: Drop lines whose depth no neighbor shares.
    :type neighbor_check: bool
    :param neighbor_count: Neighbors of a line in that check.
    :type neighbor_count: int
    :param neighbor_tolerance: Share by which two depths may differ there.
    :type neighbor_tolerance: float
    :param disparity: Ground truth disparity of the left image, or ``None``.
    :type disparity: numpy.ndarray or None
    :param calib: Calibration of the scene, needed with ``disparity``.
    :type calib: dict or None
    :return: Benchmark result.
    :rtype: SceneResult
    """
    import le_geometry
    from lsfm.reconstruction import StereoConfig, reconstruct_lines_stereo

    config = StereoConfig(
        min_length=min_length,
        triangulation_method=method,
        max_reproj_error=max_reproj,
        ratio_threshold=ratio,
        merge_enabled=False,
    )
    # not arguments above, so that the program runs on an older library too
    if hasattr(config, "cross_check"):
        config.cross_check = cross_check
    if neighbor_check:
        config = replace(
            config,
            neighbor_check=True,
            neighbor_count=neighbor_count,
            neighbor_tolerance=neighbor_tolerance,
        )
    sr = reconstruct_lines_stereo(
        img_left, img_right, cam_left, cam_right, config=config
    )

    res = SceneResult(scene=scene_name, method=method)
    res.n_segs_left = len(sr.segments_left)
    res.n_segs_right = len(sr.segments_right)
    res.n_matches = len(sr.matches) if sr.matches is not None else 0

    timings = sr.timings
    res.time_detect = timings.get("detection", 0.0)
    res.time_desc = timings.get("descriptors", 0.0)
    res.time_match = timings.get("matching", 0.0)
    res.time_triang = timings.get("triangulation", 0.0)
    res.time_check = timings.get("neighbor_check", 0.0)

    res.n_3d = sr.n_lines_3d

    if sr.reproj_errors is not None and sr.reproj_errors.size > 0:
        res.reproj_median = float(np.median(sr.reproj_errors))
        res.reproj_mean = float(np.mean(sr.reproj_errors))
        res.reproj_max = float(np.max(sr.reproj_errors))

    good_3d = sr.segments_3d
    if good_3d:
        lengths = np.array([s.length for s in good_3d])
        res.length_median = float(np.median(lengths))
        res.length_mean = float(np.mean(lengths))

        depths = []
        for s in good_3d:
            sp = np.array(s.start_point())
            ep = np.array(s.end_point())
            depths.append((sp[2] + ep[2]) / 2.0)
        res.depth_median = float(np.median(depths))

    res.time_total = (
        res.time_detect
        + res.time_desc
        + res.time_match
        + res.time_triang
        + res.time_check
    )

    if sr.reproj_errors is None or sr.reproj_errors.size == 0:
        return res

    # the 3D segments are those of the kept matches, in order; an older library
    # does not name them, and keeps those below the threshold
    rows = getattr(sr, "kept", None)
    if rows is None:
        rows = [k for k in range(len(sr.matches)) if sr.reproj_errors[k] < max_reproj]
    kept = [int(sr.matches[k][0]) for k in rows]
    across, along = [], []
    errors = []
    projector = le_geometry.CameraPluecker_f64(cam_left)
    for index, line_3d in zip(kept, good_3d, strict=True):
        segment = sr.segments_left[index]
        x1, y1, x2, y2 = segment.end_points()
        direction = np.array([x2 - x1, y2 - y1]) / np.hypot(x2 - x1, y2 - y1)
        back = projector.project_line_segment(line_3d)
        shift = np.array(back.center_point()) - np.array(segment.center_point())
        across.append(abs(direction[0] * shift[1] - direction[1] * shift[0]))
        along.append(abs(float(direction @ shift)))
        if disparity is not None and calib is not None:
            error = depth_error(segment, line_3d, disparity, calib)
            if error is not None:
                errors.append(error)
    if across:
        res.across_median = float(np.median(across))
        res.along_median = float(np.median(along))
    if errors:
        res.depth_known = len(errors)
        res.depth_right = int(np.sum(np.array(errors) < 0.05))
        res.depth_error = float(np.median(errors))
    return res


# ---------------------------------------------------------------------------
# Reporting
# ---------------------------------------------------------------------------


def format_table(results: list[SceneResult]) -> str:
    """Format results as an aligned text table.

    :param results: Scene benchmark results.
    :type results: list[SceneResult]
    :return: Formatted table string.
    :rtype: str
    """
    buf = io.StringIO()

    header = (
        f"{'Scene':<20} {'Method':<10} {'SegL':>5} {'SegR':>5} "
        f"{'Match':>5} {'3D':>5} {'RPmed':>6} {'RPavg':>6} "
        f"{'Len':>7} {'Depth':>7} {'Time':>7} "
        f"{'Across':>6} {'Along':>6} {'Known':>5} {'<5%':>5} {'DErr':>6}"
    )
    sep = "-" * len(header)

    buf.write(f"\n{sep}\n{header}\n{sep}\n")
    for r in results:
        buf.write(
            f"{r.scene:<20} {r.method:<10} {r.n_segs_left:>5} "
            f"{r.n_segs_right:>5} {r.n_matches:>5} {r.n_3d:>5} "
            f"{r.reproj_median:>6.2f} {r.reproj_mean:>6.2f} "
            f"{r.length_median:>7.1f} {r.depth_median:>7.1f} "
            f"{r.time_total:>7.3f} "
            f"{r.across_median:>6.3f} {r.along_median:>6.1f} "
            f"{r.depth_known:>5} {r.depth_right:>5} {r.depth_error:>6.3f}\n"
        )
    buf.write(f"{sep}\n")

    # Aggregates per method
    methods = sorted(set(r.method for r in results))
    if len(results) > 1:
        buf.write("\nAggregates:\n")
        for m in methods:
            group = [r for r in results if r.method == m]
            n3d = sum(r.n_3d for r in group)
            avg_reproj = np.mean([r.reproj_median for r in group if r.n_3d > 0])
            avg_time = np.mean([r.time_total for r in group])
            buf.write(
                f"  {m:<10}: {n3d:>5} total 3D lines, "
                f"reproj_med={avg_reproj:.2f} px, "
                f"avg_time={avg_time:.3f}s"
            )
            if checked := [r.time_check for r in group if r.time_check]:
                buf.write(f", neighbor check {np.mean(checked):.3f}s")
            if known := sum(r.depth_known for r in group):
                right = sum(r.depth_right for r in group)
                share = right / known
                buf.write(f", depth within 5 % for {share:.1%} of {known} ({right})")
            buf.write("\n")

    return buf.getvalue()


def write_csv(results: list[SceneResult], path: Path) -> None:
    """Write results to a CSV file.

    :param results: Scene benchmark results.
    :type results: list[SceneResult]
    :param path: Output CSV file path.
    :type path: Path
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(SceneResult.__dataclass_fields__)  # type: ignore[attr-defined]
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for r in results:
            writer.writerow(asdict(r))
    logger.info("CSV written: %s", path)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------


_DEFAULT_SCENES = [
    "Adirondack",
    "Jadeplant",
    "Motorcycle",
    "Piano",
    "Pipes",
    "Playroom",
    "Playtable",
    "Recycle",
    "Shelves",
    "Vintage",
]


def main() -> None:
    """Entry point for the reconstruction benchmark."""
    parser = argparse.ArgumentParser(
        description="Benchmark 3D line reconstruction on MDB stereo pairs."
    )
    parser.add_argument(
        "--scenes",
        nargs="+",
        default=None,
        help="Scene names to benchmark (default: all available MDB-H scenes).",
    )
    parser.add_argument(
        "--methods",
        nargs="+",
        default=["midpoint"],
        choices=["midpoint", "plane", "opencv"],
        help="Triangulation methods to compare.",
    )
    parser.add_argument(
        "--min-length",
        type=float,
        default=25.0,
        help="Minimum 2D segment length (pixels).",
    )
    parser.add_argument(
        "--max-reproj",
        type=float,
        default=10.0,
        help="Maximum reprojection error for filtering (pixels).",
    )
    parser.add_argument(
        "--ratio",
        type=float,
        default=0.75,
        help="Ratio test of the matches; 1 switches it off.",
    )
    parser.add_argument(
        "--no-cross-check",
        action="store_true",
        help="Keep matches whose right line has a closer left candidate.",
    )
    parser.add_argument(
        "--neighbor-check",
        action="store_true",
        help="Drop lines whose depth none of their neighbors in the image shares.",
    )
    parser.add_argument(
        "--neighbor-count",
        type=int,
        default=4,
        help="Neighbors of a line in the neighbor check.",
    )
    parser.add_argument(
        "--neighbor-tolerance",
        type=float,
        default=0.05,
        help="Share by which two depths may differ and still agree.",
    )
    parser.add_argument(
        "--csv",
        type=str,
        default=None,
        help="Path for CSV output; none is written without it.",
    )
    parser.add_argument(
        "--ground-truth",
        type=Path,
        default=None,
        help="Folder with <scene>/disp0GT.pfm, to score the depth of the lines.",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Enable verbose logging.",
    )
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(levelname)s: %(message)s",
    )

    from PIL import Image  # noqa: E402
    from lsfm.data import TestImages

    ds = TestImages()

    # Discover available scenes
    if args.scenes:
        scenes = args.scenes
    else:
        available = []
        for s in _DEFAULT_SCENES:
            try:
                ds.get(f"MDB/MiddEval3-H/{s}/im0.png")
                available.append(s)
            except FileNotFoundError:
                pass
        scenes = available if available else _DEFAULT_SCENES[:2]

    logger.info("Benchmarking %d scenes × %d methods", len(scenes), len(args.methods))

    results: list[SceneResult] = []

    for scene in scenes:
        try:
            img_l_path = ds.get(f"MDB/MiddEval3-H/{scene}/im0.png")
            img_r_path = ds.get(f"MDB/MiddEval3-H/{scene}/im1.png")
        except FileNotFoundError:
            logger.warning("Scene %s not found, skipping.", scene)
            continue

        img_l = np.array(Image.open(img_l_path).convert("L"), dtype=np.uint8)
        img_r = np.array(Image.open(img_r_path).convert("L"), dtype=np.uint8)

        try:
            cam_l, cam_r = ds.stereo_camera_pair(scene)
        except (FileNotFoundError, KeyError) as exc:
            logger.warning("No calibration for %s: %s", scene, exc)
            continue

        disparity = None
        calib = None
        if args.ground_truth:
            disparity = read_pfm(args.ground_truth / scene / "disp0GT.pfm")
            calib = ds.stereo_calibration(scene, "H")

        for method in args.methods:
            logger.info("  %s / %s ...", scene, method)
            res = benchmark_scene(
                img_l,
                img_r,
                cam_l,
                cam_r,
                scene_name=scene,
                method=method,
                min_length=args.min_length,
                max_reproj=args.max_reproj,
                ratio=args.ratio,
                cross_check=not args.no_cross_check,
                neighbor_check=args.neighbor_check,
                neighbor_count=args.neighbor_count,
                neighbor_tolerance=args.neighbor_tolerance,
                disparity=disparity,
                calib=calib,
            )
            results.append(res)

    # Print results
    print(format_table(results))

    if args.csv:
        write_csv(results, Path(args.csv))
        print(f"CSV saved: {args.csv}")


if __name__ == "__main__":
    main()
