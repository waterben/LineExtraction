#!/usr/bin/env python3
"""Score the junctions of ``LineGraph`` on photos and rendered scenes.

Detects segments with ``LsdEL``, or with the detector of ``--detector``, builds
their ``LineGraph`` and compares the positions of its validated junctions with

- the junctions that the annotated segments of the Wireframe and York Urban
  photos imply, and
- the visible corners of a rendered 3D scene.

Each score stands beside the score of as many junctions placed at random.

Usage::

    bazel run //evaluation/python:junction_benchmark
    bazel run //evaluation/python:junction_benchmark -- --limit 20 --jobs 4
    bazel run //evaluation/python:junction_benchmark -- --min-length 8
    bazel run //evaluation/python:junction_benchmark -- --detector chains

Output:
    Two Markdown tables printed to stdout.
"""

from __future__ import annotations

import argparse
import logging
import multiprocessing
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

log = logging.getLogger("junction_benchmark")

#: Largest distances of a match in pixels.
TOLERANCES: tuple[float, ...] = (3.0, 5.0)

#: Least lengths in pixels of a junction's second-longest segment.
MIN_BRANCHES: tuple[int, ...] = (0, 20, 50)

#: The detectors that can be scored; ``chains`` is ``le_gpu.LsdChains``, whose
#: segments are the same on the CPU and on a CUDA device.
DETECTORS: tuple[str, ...] = ("lsdel", "lsdcc", "chains")

#: Photo sets: title, ground truth file, ``TestImages`` method and setup script.
PHOTO_SETS: tuple[tuple[str, str, str, str], ...] = (
    ("Wireframe", "wireframe_gt.csv", "wireframe", "setup_wireframe.sh"),
    ("York Urban", "york_urban_gt.csv", "york_urban", "setup_york_urban.sh"),
)

#: Views of the rendered scene, on a circle around it.
RENDERED_VIEWS = 24

#: How far a corner may lie behind the rendered surface and still be visible,
#: in scene units.
DEPTH_SLACK = 0.05

#: Seed of the randomly placed junctions.
SEED = 0

#: One image to score: a path or gray values, and the known junctions.
Case = tuple[Any, np.ndarray]


def photo_cases(
    images: Any, csv_name: str, subset: str, limit: int | None
) -> list[Case]:
    """Collect the annotated photos of a dataset.

    :param images: ``TestImages`` instance.
    :param csv_name: Ground truth file of the dataset.
    :param subset: Name of the ``TestImages`` method that finds its images.
    :param limit: Number of images to take, or None for all.
    :return: One case per image.
    :raises FileNotFoundError: If the ground truth or an image is missing.
    """
    import le_algorithm  # type: ignore[import-untyped]

    from lsfm.synthetic import annotated_junctions, segments_to_array

    csv_path = images.ground_truth_csv(csv_name)
    entries = le_algorithm.GroundTruthLoader.load_csv(str(csv_path))
    find = getattr(images, subset)
    cases = []
    for entry in sorted(entries, key=lambda e: e.image_name)[:limit]:
        segments = segments_to_array(entry.segments).reshape(-1, 4)
        known = annotated_junctions(segments)
        cases.append((find(entry.image_name), known))
    return cases


def visible_corners(scene: Any, gt: Any, view: int) -> np.ndarray:
    """Project the corners of the scene that nothing hides in a view.

    :param scene: The 3D scene.
    :param gt: Its ``SceneGroundTruth``.
    :param view: Camera view index.
    :return: Pixel positions of the visible corners, shape ``(N, 2)``.
    """
    import le_geometry  # type: ignore[import-untyped]

    from lsfm.synthetic import render_depth_map

    camera = gt.rig.cameras[view]
    width, height = int(gt.width), int(gt.height)
    depth = render_depth_map(scene, camera, width, height)

    ends = [p for s in gt.gt_lines_3d for p in (s.start_point(), s.end_point())]
    corners = np.unique(np.round(np.array(ends), 6), axis=0)
    pixels = np.array(le_geometry.CameraHom_f64(camera).project_points(corners))
    # depth along the viewing direction, the camera's third axis
    axis = np.array([row[2] for row in camera.rot_matrix()])
    depths = (corners - np.array(camera.origin)) @ axis

    visible = []
    for (u, v), z in zip(pixels, depths):
        x, y = int(u), int(v)
        if not (0 <= x < width and 0 <= y < height):
            continue
        # beside a corner on an outline shows what lies behind it
        around = depth[max(y - 1, 0) : y + 2, max(x - 1, 0) : x + 2]
        if z <= around.max() + DEPTH_SLACK:
            visible.append((u, v))
    # the renderer samples pixel i at i + 0.5, the detector at i
    return np.array(visible).reshape(-1, 2) - 0.5


def rendered_cases(limit: int | None) -> list[Case]:
    """Render views of the church scene with their visible corners.

    :param limit: Number of views to take, or None for all.
    :return: One case per view.
    """
    from lsfm.synthetic import (
        CameraRig,
        SceneGroundTruth,
        build_church_scene,
        render_textured,
    )

    scene = build_church_scene()
    rig = CameraRig.orbital(
        RENDERED_VIEWS, target=(-0.5, 2.0, 0.0), radius=10.0, height=4.0
    )
    gt = SceneGroundTruth(scene, rig, occlusion=True)
    cases = []
    for view in range(RENDERED_VIEWS)[:limit]:
        # without the ground, whose outline adds corners the scene does not list
        color = render_textured(scene, gt, view, draw_edges=False, show_ground=False)
        gray = np.array(Image.fromarray(color).convert("L"))
        cases.append((gray, visible_corners(scene, gt, view)))
    return cases


def detect_junctions(name: str, image: np.ndarray, min_length: float) -> Any:
    """Detect segments with one detector and give their junction constraints.

    :param name: One of :data:`DETECTORS`.
    :param image: Gray values.
    :param min_length: Shortest segment that takes part in junctions, in pixels.
    :return: The segments' lengths and the constraints of their line graph.
    """
    import le_lsd  # type: ignore[import-untyped]

    options = le_lsd.LineGraphOptions()
    options.min_length = min_length
    builder = le_lsd.LineGraphBuilder(options)
    if name == "chains":
        import le_gpu  # type: ignore[import-untyped]

        detector = le_gpu.LsdChains()
        detector.detect(image)
        graph = detector.line_graph(builder)
    else:
        detector = le_lsd.LsdEL() if name == "lsdel" else le_lsd.LsdCC()
        detector.detect(image)
        graph = builder.build(detector)
    lengths = np.array([s.length for s in detector.line_segments()])
    return lengths, graph.constraints()


def score_image(job: tuple[int, Case, float, str]) -> tuple[int, np.ndarray]:
    """Count the junctions found in one image and those that match.

    :param job: Index of the image in its dataset, its case, the shortest
        segment that takes part in junctions and the detector.
    :return: Number of known junctions, and one row ``(found, matched per
        tolerance)`` for each of :data:`MIN_BRANCHES` and a last one for the
        random junctions.
    """
    from lsfm.synthetic import evaluate_junctions

    index, (image, known), min_length, name = job
    if isinstance(image, Path):
        image = np.array(Image.open(image).convert("L"))

    lengths, junctions = detect_junctions(name, image, min_length)
    offsets = junctions.offsets
    second = np.array(
        [
            np.sort(lengths[junctions.lines[offsets[j] : offsets[j + 1]]])[-2]
            for j in range(len(junctions))
        ]
    )

    found = junctions.positions
    height, width = image.shape
    rng = np.random.default_rng([SEED, index])
    random = rng.uniform((0, 0), (width, height), size=(len(found), 2))

    selections = [found[second >= least] for least in MIN_BRANCHES] + [random]
    rows = [
        [len(points)]
        + [
            evaluate_junctions(points, known, tolerance).true_positives
            for tolerance in TOLERANCES
        ]
        for points in selections
    ]
    return len(known), np.array(rows)


def score_dataset(
    cases: list[Case], jobs: int, min_length: float, detector: str
) -> tuple[int, int, np.ndarray]:
    """Sum the counts of all images of a dataset.

    :param cases: The images with their known junctions.
    :param jobs: Number of processes.
    :param min_length: Shortest segment that takes part in junctions, in pixels.
    :param detector: One of :data:`DETECTORS`.
    :return: Number of images, of known junctions, and the summed rows of
        :func:`score_image`.
    """
    work = [(index, case, min_length, detector) for index, case in enumerate(cases)]
    if jobs > 1:
        with multiprocessing.Pool(jobs) as pool:
            results = pool.map(score_image, work, chunksize=1)
    else:
        results = [score_image(job) for job in work]
    known = sum(result[0] for result in results)
    counts = np.sum([result[1] for result in results], axis=0)
    return len(cases), known, counts


def _shares(row: np.ndarray, known: int) -> str:
    """Format precision and recall at each tolerance as table cells."""
    found, matched = row[0], row[1:]
    return "".join(
        f" {100 * m / max(found, 1):.1f} | {100 * m / max(known, 1):.1f} |"
        for m in matched
    )


def _header(first: str) -> str:
    """Build the header of a table that ends in precision and recall columns."""
    names = "".join(f" P {t:g} px | R {t:g} px |" for t in TOLERANCES)
    return f"{first}{names}"


def format_tables(scores: dict[str, tuple[int, int, np.ndarray]]) -> str:
    """Format the scores of all datasets.

    :param scores: Result of :func:`score_dataset` per dataset; photo sets
        are those named in :data:`PHOTO_SETS`.
    :return: Two Markdown tables, precision and recall in percent.
    """
    chance = "".join(f" random P {t:g} | random R {t:g} |" for t in TOLERANCES)
    head = _header("| Dataset | Images | Found/img | Known/img |") + chance
    lines = [head, "|---" * (head.count("|") - 1) + "|"]
    for name, (images, known, counts) in scores.items():
        lines.append(
            f"| {name} | {images} | {counts[0, 0] / images:.1f} "
            f"| {known / images:.1f} |"
            + _shares(counts[0], known)
            + _shares(counts[-1], known)
        )

    head = _header("| Dataset | Second-longest segment | Found/img |")
    lines += ["", head, "|---" * (head.count("|") - 1) + "|"]
    photos = [title for title, *_ in PHOTO_SETS]
    for name, (images, known, counts) in scores.items():
        if name not in photos:
            continue
        for least, row in zip(MIN_BRANCHES, counts):
            lines.append(
                f"| {name} | >= {least} px | {row[0] / images:.1f} |"
                + _shares(row, known)
            )
    return "\n".join(lines)


def _positive(text: str) -> int:
    """Parse a whole number above zero."""
    value = int(text)
    if value < 1:
        raise argparse.ArgumentTypeError(f"must be 1 or more, not {text}")
    return value


def main() -> None:
    """Run the junction benchmark."""
    parser = argparse.ArgumentParser(
        description="Score LineGraph's junctions on photos and rendered scenes."
    )
    parser.add_argument(
        "--limit", type=_positive, help="Images per dataset (default: all)."
    )
    parser.add_argument(
        "--jobs", type=_positive, default=1, help="Processes (default: 1)."
    )
    parser.add_argument(
        "--min-length",
        type=float,
        default=0.0,
        help="Shortest segment that takes part in junctions, in pixels "
        "(default: 0, every segment).",
    )
    parser.add_argument(
        "--detector",
        choices=DETECTORS,
        default="lsdel",
        help="The detector of the segments (default: %(default)s).",
    )
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    from lsfm.data import TestImages

    images = TestImages()
    scores = {}
    for title, csv_name, subset, script in PHOTO_SETS:
        try:
            cases = photo_cases(images, csv_name, subset, args.limit)
        except FileNotFoundError as exc:
            missing = str(exc).splitlines()[0]
            log.warning(
                "Skipping %s, run ./tools/scripts/%s (%s)", title, script, missing
            )
            continue
        log.info("Scoring %s: %d images", title, len(cases))
        scores[title] = score_dataset(cases, args.jobs, args.min_length, args.detector)
    cases = rendered_cases(args.limit)
    log.info("Scoring the rendered scene: %d views", len(cases))
    scores["Rendered church"] = score_dataset(
        cases, args.jobs, args.min_length, args.detector
    )

    print(format_tables(scores))


if __name__ == "__main__":
    main()
