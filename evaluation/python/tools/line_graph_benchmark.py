#!/usr/bin/env python3
"""Compare matching line graphs with matching LBD descriptors alone.

Detects segments with ``LsdEL``, describes them with LBD and matches the same
segments in four ways:

- **LBD**: each other's nearest descriptor, ranked by the ratio of the nearest
  to the second-nearest distance.
- **LBD + surroundings**: the same, with the distance of the
  ``LineGraphDescriptor`` added to that of LBD.
- **graph matching, LBD only**: ``LineGraphMatcher`` without that descriptor.
- **graph matching**: ``LineGraphMatcher`` with its default settings.

It does so on photos of flat scenes from HPatches, whose homography tells
which segments show the same line, on photos of 3D scenes from ETH3D, whose
laser-scanned depth tells it, and on rendered views of a 3D scene, whose known
lines tell it. A photo set that is not downloaded is skipped.

``LineGraphMatcher`` also takes points that both photos show. The points come
from any point matcher and are read from files, so that the benchmark needs
none of its own: ``--write-photos DIR`` writes the two photos of every pair as
``<pair>_a.png`` and ``<pair>_b.png``, and ``--points DIR`` adds **graph
matching, points** for the pairs whose ``DIR/<pair>.npy`` exists. It is an
``(N, 4)`` float array, one matched point per row as x and y in the first
photo and in the second, with the center of the top-left pixel at (0, 0).

``--variants`` also scores graph matching with points under other settings of
the matcher (:data:`VARIANTS`). ``--descriptors DIR`` adds descriptors of your
own to LBD: ``--write-photos`` writes the segments of every photo as
``<pair>_a_segments.npy`` and ``<pair>_b_segments.npy``, ``(N, 4)`` arrays of
x and y of the start and of the end point, turned as their graph turns them, and ``DIR/<pair>_a.npy`` and
``DIR/<pair>_b.npy`` hold one unit row per segment. ``point_matches.py`` and
``disk_descriptors.py`` beside this script write both kinds of files.

``--timing`` scores nothing, but times the matching of the HPatches graphs, and
the building of the graphs of the same photos at their full size with the
detector's default thresholds, which is where graphs get large.

Usage::

    bazel run -c opt //evaluation/python:line_graph_benchmark
    bazel run -c opt //evaluation/python:line_graph_benchmark -- --jobs 4
    bazel run -c opt //evaluation/python:line_graph_benchmark -- --points /tmp/points
    bazel run -c opt //evaluation/python:line_graph_benchmark -- --timing

Output:
    Markdown tables printed to stdout.
"""

from __future__ import annotations

import argparse
import functools
import json
import logging
import multiprocessing
import os
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

log = logging.getLogger("line_graph_benchmark")

#: Target images of an HPatches sequence, from the easiest to the hardest.
LEVELS: tuple[int, ...] = (2, 3, 4, 5, 6)

#: ETH3D scenes with depth that show buildings, rooms or machines.
ETH3D_SCENES: tuple[str, ...] = (
    "courtyard",
    "delivery_area",
    "electro",
    "facade",
    "kicker",
    "office",
    "pipes",
    "terrace",
)

#: Largest angles in degrees between the views of an ETH3D pair, per level.
ETH3D_ANGLES: tuple[int, ...] = (10, 20, 30)

#: Number of pairs per ETH3D scene and level.
ETH3D_PAIRS = 5

#: Least share of the points one ETH3D photo sees that the other must see too.
ETH3D_SHARE = 0.2

#: Longest side of a photo in pixels; larger ones are scaled down.
MAX_SIDE = 800

#: Edge thresholds of the detector. The defaults also keep faint edges, most of
#: which only one of two photos shows.
THRESHOLDS: dict[str, float] = {"nms_th_low": 0.05, "nms_th_high": 0.12}

#: Shortest segment that is matched, in pixels, as in ``LineGraphMatcher``.
MIN_LENGTH = 15.0

#: Farthest a matched junction may lie from its true place, in pixels.
JUNCTION_TOLERANCE = 4.0

#: Rendered views, evenly spaced on a circle around the scene.
RENDERED_VIEWS = 36

#: Number of best matches whose precision is given.
TOP = 30

#: Titles of the four ways to match, in the order of the tables.
METHODS: tuple[str, ...] = (
    "LBD",
    "LBD + surroundings",
    "graph matching, LBD only",
    "graph matching",
)

#: Title of the fifth way, for pairs with points from a point matcher.
POINTS_METHOD = "graph matching, points"

#: Settings of the matcher that ``--variants`` changes, one row each.
VARIANTS: dict[str, dict[str, float]] = {
    "points only support, they add no candidates": {"point_candidates": 0},
    "point_neighbors 1": {"point_neighbors": 1},
    "point_weight 8": {"point_weight": 8.0},
    "point_temperature 0.2": {"point_temperature": 0.2},
}

#: Numbers of threads that ``--timing`` measures.
TIMING_THREADS: tuple[int, ...] = (1, 4)

#: Times each pair is matched by ``--timing``; the median counts.
TIMING_RUNS = 5

#: Values of ``LineGraphOptions.min_length`` whose build ``--timing`` measures.
BUILD_LENGTHS: tuple[int, ...] = (0, 5, 8)


@dataclass
class View:
    """What is known of the segments of one image."""

    segments: list[Any]
    graph: Any
    lbd: np.ndarray
    context: np.ndarray
    #: Indices of the segments that take part in the matching.
    usable: np.ndarray
    #: Their end points in the direction of the graph's edges, shape ``(N, 4)``.
    ends: np.ndarray


@dataclass
class Score:
    """Result of one image pair."""

    #: Average precision, best F1 and precision of the best :data:`TOP`, per method.
    metrics: np.ndarray
    usable: tuple[int, int]
    possible: int
    #: Correct and all junction matches; empty where the truth is not known.
    junctions: tuple[int, ...] = ()
    seconds: list[float] = field(default_factory=list)
    #: Average precision of the variants and descriptors that were asked for.
    others: dict[str, float] = field(default_factory=dict)


def describe(image: np.ndarray) -> View:
    """Detect and describe the segments of an image.

    :param image: Gray image, 8 bit.
    :return: The segments, their graph and their descriptors.
    """
    import le_lfd  # type: ignore[import-untyped]
    import le_lsd  # type: ignore[import-untyped]

    from lsfm.synthetic import segments_to_array

    detector = le_lsd.LsdEL()
    for name, value in THRESHOLDS.items():
        detector.set_float(name, value)
    detector.detect(image)
    segments = detector.line_segments()
    graph = le_lsd.LineGraphBuilder().build(detector)

    # LBD depends on the direction of a segment, which the graph fixes
    directed = le_lfd.directed_segments(segments, graph)
    gradients = [
        detector.image_data_by_name(name).astype(np.float32) for name in ("gx", "gy")
    ]
    lbd = np.asarray(le_lfd.FdcLBD(*gradients).create_mat(directed))
    lengths = np.array([segment.length for segment in segments])
    usable = np.nonzero((lengths >= MIN_LENGTH) & np.isfinite(lbd).all(axis=1))[0]
    return View(
        segments=segments,
        graph=graph,
        lbd=lbd,
        context=le_lfd.LineGraphDescriptor().compute(segments, graph),
        usable=usable,
        ends=segments_to_array(directed).reshape(-1, 4)[usable],
    )


def _distances(first: np.ndarray, second: np.ndarray) -> np.ndarray:
    """Compute the Euclidean distances of all pairs of rows."""
    # le_lfd.BruteForceLBD takes no second descriptor to add the distance of.
    # The difference of squares needs double precision for near-equal rows.
    first, second = first.astype(np.float64), second.astype(np.float64)
    squares = (first**2).sum(1)[:, None] + (second**2).sum(1) - 2 * first @ second.T
    ret: np.ndarray = np.sqrt(np.maximum(squares, 0))
    return ret


def match_nearest(first: View, second: View, with_context: bool) -> np.ndarray:
    """Match the segments that are nearest to each other.

    :param first: The first image.
    :param second: The second image.
    :param with_context: Whether to add the distance of the graph descriptor.
    :return: Index pairs, ranked by the ratio of the nearest to the
        second-nearest distance, the larger one of the two directions.
    """
    a, b = first.usable, second.usable
    if len(a) < 2 or len(b) < 2:
        return np.empty((0, 2), dtype=np.int64)
    distance = _distances(first.lbd[a], second.lbd[b])
    if with_context:
        distance += _distances(first.context[a], second.context[b])
    partner = distance.argmin(axis=1)
    rows = np.nonzero(distance.argmin(axis=0)[partner] == np.arange(len(a)))[0]
    cols = partner[rows]
    next_in_row = np.partition(distance, 1, axis=1)[rows, 1]
    next_in_col = np.partition(distance, 1, axis=0)[1, cols]
    nearest = distance[rows, cols]
    ratio = nearest / np.maximum(np.minimum(next_in_row, next_in_col), 1e-9)
    order = np.argsort(ratio, kind="stable")
    return np.column_stack([a[rows], b[cols]])[order]


def match_graphs(
    first: View,
    second: View,
    context_weight: float,
    points: np.ndarray | None = None,
    settings: dict[str, float] | None = None,
) -> Any:
    """Match two line graphs.

    :param first: The first image.
    :param second: The second image.
    :param context_weight: Weight of the graph descriptor.
    :param points: Points both images show, shape ``(N, 4)``, or None.
    :param settings: Further options of the matcher by name, or None.
    :return: ``LineGraphMatches``.
    """
    import le_lfd  # type: ignore[import-untyped]

    options = le_lfd.LineGraphMatcherOptions()
    options.min_length = MIN_LENGTH
    options.context_weight = context_weight
    for name, value in (settings or {}).items():
        setattr(options, name, value)
    return le_lfd.LineGraphMatcher(options).match(
        first.segments,
        first.graph,
        first.lbd,
        second.segments,
        second.graph,
        second.lbd,
        None if points is None else points[:, :2],
        None if points is None else points[:, 2:],
    )


def read_points(directory: Path | None, pair: str) -> np.ndarray | None:
    """Read the points both photos of a pair show.

    :param directory: Folder of the point files, or None.
    :param pair: Name of the pair.
    :return: Array of shape ``(N, 4)``, or None where there is no file.
    :raises ValueError: When the file holds no such array.
    """
    if directory is None or not (path := directory / f"{pair}.npy").is_file():
        return None
    points: np.ndarray = np.load(path, allow_pickle=False).astype(np.float32)
    if points.ndim != 2 or points.shape[1] != 4:
        raise ValueError(f"{path}: expected an (N, 4) array, not {points.shape}")
    return points


def add_descriptors(view: View, directory: Path, name: str) -> View:
    """Add descriptors from a file to the LBD descriptors of an image.

    :param view: The image.
    :param directory: Folder of the descriptor files.
    :param name: Name of the photo, ``<pair>_a`` or ``<pair>_b``.
    :return: The image with both descriptors side by side, scaled so that a row
        keeps the unit length the matcher expects.
    :raises ValueError: When the file has not one row per segment.
    """
    rows: np.ndarray = np.load(directory / f"{name}.npy", allow_pickle=False)
    if rows.ndim != 2 or len(rows) != len(view.segments):
        raise ValueError(
            f"{directory / name}.npy: expected {len(view.segments)} rows, "
            f"not shape {rows.shape}"
        )
    both = np.hstack([view.lbd, rows.astype(view.lbd.dtype)]) / np.sqrt(2)
    return replace(view, lbd=both.astype(np.float32))


def user_path(text: str) -> Path:
    """Read a path as the user wrote it.

    :param text: A path, relative to the folder the user called from. Under
        ``bazel run`` that is not the current folder.
    :return: The path.
    """
    return Path(os.environ.get("BUILD_WORKING_DIRECTORY", "")) / text


def write_photos(
    directory: Path | None,
    pair: str,
    images: tuple[np.ndarray, np.ndarray],
    views: tuple[View, View],
) -> None:
    """Write the photos and segments of a pair for other programs, if asked for.

    :param directory: Folder to write into, or None to write nothing.
    :param pair: Name of the pair.
    :param images: The two photos, as they are matched.
    :param views: Their segments.
    """
    import le_lfd  # type: ignore[import-untyped]

    from lsfm.synthetic import segments_to_array

    if directory is None:
        return
    for side, image, view in zip("ab", images, views):
        Image.fromarray(image).save(directory / f"{pair}_{side}.png")
        # as LBD takes them, so that left and right mean the same in both photos
        directed = le_lfd.directed_segments(view.segments, view.graph)
        ends = segments_to_array(directed).reshape(-1, 4)
        np.save(directory / f"{pair}_{side}_segments.npy", ends.astype(np.float32))


def score_pair(
    first: View,
    second: View,
    same: np.ndarray,
    ignored: np.ndarray | None = None,
    points: np.ndarray | None = None,
    variants: bool = False,
    extended: tuple[View, View] | None = None,
) -> Score | None:
    """Match two images in all ways and score the results.

    :param first: The first image.
    :param second: The second image.
    :param same: Whether two usable segments show the same line, for all pairs.
    :param ignored: Usable segments of the first image whose truth is not
        known; their matches count neither as right nor as wrong.
    :param points: Points both images show, to match them a fifth way.
    :param variants: Whether to match with the points under :data:`VARIANTS` too.
    :param extended: The two images with further descriptors, or None.
    :return: The score, or None if no segment can be matched rightly.
    """
    from lsfm.synthetic import evaluate_ranked_matches

    if not same.any():
        return None
    correct = np.zeros((len(first.segments), len(second.segments)), dtype=bool)
    correct[np.ix_(first.usable, second.usable)] = same

    start = time.perf_counter()
    graph_matches = match_graphs(first, second, 1.0)
    seconds = time.perf_counter() - start
    ranked = [
        match_nearest(first, second, False),
        match_nearest(first, second, True),
        match_graphs(first, second, 0.0).lines,
        graph_matches.lines,
    ]
    if points is not None:
        ranked.append(match_graphs(first, second, 1.0, points).lines)
    others: dict[str, Any] = {}
    if variants and points is not None:
        for title, settings in VARIANTS.items():
            others[title] = match_graphs(first, second, 1.0, points, settings).lines
    if extended is not None:
        others["descriptors added to LBD"] = match_graphs(*extended, 1.0).lines
        if points is not None:
            title = "descriptors added to LBD, and points"
            others[title] = match_graphs(*extended, 1.0, points).lines

    def evaluate(matches: np.ndarray) -> Any:
        if ignored is not None:
            matches = matches[~np.isin(matches[:, 0], first.usable[ignored])]
        return evaluate_ranked_matches(matches, correct, TOP)

    rows = []
    possible = 0
    for matches in ranked:
        metrics = evaluate(matches)
        rows.append([metrics.average_precision, metrics.best_f1, metrics.top_precision])
        possible = metrics.n_possible
    return Score(
        metrics=np.array(rows),
        usable=(len(first.usable), len(second.usable)),
        possible=possible,
        seconds=[seconds],
        others={
            title: evaluate(matches).average_precision
            for title, matches in others.items()
        },
    )


def load_photo(path: Any) -> tuple[np.ndarray, np.ndarray]:
    """Load a photo in gray and scale it down to :data:`MAX_SIDE`.

    :param path: Path of the photo.
    :return: The image, and the matrix that maps original to scaled pixels.
    """
    image = Image.open(path).convert("L")
    scale = min(1.0, MAX_SIDE / max(image.size))
    width, height = (int(side * scale) for side in image.size)
    # pixel centers are whole numbers, so the image's corner is at -0.5
    sx, sy = width / image.width, height / image.height
    to_scaled = np.array(
        [[sx, 0.0, (sx - 1) / 2], [0.0, sy, (sy - 1) / 2], [0.0, 0.0, 1.0]]
    )
    if scale < 1:
        image = image.resize((width, height), Image.Resampling.LANCZOS)
    return np.array(image), to_scaled


def load_hpatches(
    pair: tuple[str, int],
) -> tuple[tuple[np.ndarray, np.ndarray], np.ndarray]:
    """Load the photos of an HPatches pair as they are matched.

    :param pair: HPatches sequence and target image.
    :return: The two photos, and the homography from the first to the second.
    """
    from lsfm.data import TestImages

    reference, target, homography = TestImages().hpatches_pair(*pair)
    first_image, first_scaling = load_photo(reference)
    second_image, second_scaling = load_photo(target)
    homography = second_scaling @ homography @ np.linalg.inv(first_scaling)
    return (first_image, second_image), homography


def extend(
    first: View, second: View, directory: Path | None, pair: str
) -> tuple[View, View] | None:
    """Add the further descriptors of a pair to both images, if asked for.

    :param first: The first image.
    :param second: The second image.
    :param directory: Folder of the descriptor files, or None.
    :param pair: Name of the pair.
    :return: Both images with the descriptors, or None without a folder.
    """
    if directory is None:
        return None
    return (
        add_descriptors(first, directory, f"{pair}_a"),
        add_descriptors(second, directory, f"{pair}_b"),
    )


def score_photo_pair(
    pair: tuple[str, int],
    points_dir: Path | None = None,
    photo_dir: Path | None = None,
    variants: bool = False,
    descriptor_dir: Path | None = None,
) -> tuple[int, Score | None]:
    """Score one pair of photos.

    :param pair: HPatches sequence and target image.
    :param points_dir: Folder of the point files, or None.
    :param photo_dir: Folder to write the photos into, or None.
    :param variants: Whether to score :data:`VARIANTS` too.
    :param descriptor_dir: Folder of further descriptors, or None.
    :return: The target image and the score.
    """
    from lsfm.synthetic import line_correspondences

    (first_image, second_image), homography = load_hpatches(pair)
    name = f"hpatches_{pair[0]}_{pair[1]}"
    first, second = describe(first_image), describe(second_image)
    write_photos(photo_dir, name, (first_image, second_image), (first, second))
    same = line_correspondences(first.ends, second.ends, homography)
    score = score_pair(
        first,
        second,
        same,
        points=read_points(points_dir, name),
        variants=variants,
        extended=extend(first, second, descriptor_dir, name),
    )
    if score is not None:
        nodes = match_graphs(first, second, 1.0).nodes
        found = first.graph.node_positions[nodes[:, 0]]
        mapped = np.column_stack([found, np.ones(len(found))]) @ homography.T
        errors = np.linalg.norm(
            mapped[:, :2] / mapped[:, 2:] - second.graph.node_positions[nodes[:, 1]],
            axis=1,
        )
        score.junctions = (int((errors <= JUNCTION_TOLERANCE).sum()), len(nodes))
    return pair[1], score


def select_eth3d_pairs(scene: str) -> list[tuple[str, int, int, int]]:
    """Choose pairs of photos of an ETH3D scene, evenly among all that qualify.

    :param scene: Name of the scene.
    :return: For each pair the scene, the largest angle of its level and the
        places of the two photos among the frames of the scene.
    """
    pairs = _eth3d_calibration(scene)["pairs"]
    ret = []
    for low, high in zip((0, *ETH3D_ANGLES), ETH3D_ANGLES):
        fitting = [
            pair["photos"]
            for pair in pairs
            if low < pair["angle"] <= high and pair["share"] >= ETH3D_SHARE
        ]
        chosen = np.linspace(0, len(fitting) - 1, min(ETH3D_PAIRS, len(fitting)))
        ret += [(scene, high, *fitting[k]) for k in np.rint(chosen).astype(int)]
    return ret


@functools.lru_cache(maxsize=1)
def _eth3d_calibration(scene: str) -> dict[str, Any]:
    """Read the cameras and pairs of an ETH3D scene."""
    from lsfm.data import TestImages

    path = TestImages().eth3d_scene(scene)["cameras_json"]
    with path.open(encoding="utf-8") as file:
        ret: dict[str, Any] = json.load(file)
    if "pairs" not in ret or "depth" not in ret["frames"][0]:
        raise FileNotFoundError(f"ETH3D scene '{scene}' was set up without depth")
    return ret


def load_eth3d_view(scene: str, index: int) -> tuple[np.ndarray, Any]:
    """Load a photo of an ETH3D scene with its depth, scaled as other photos.

    :param scene: Name of the scene.
    :param index: Place of the photo among the frames of the scene.
    :return: The gray image and its ``DepthView``.
    """
    from lsfm.data import TestImages
    from lsfm.synthetic import DepthView

    paths = TestImages().eth3d_scene(scene)
    frame = _eth3d_calibration(scene)["frames"][index]
    image, to_scaled = load_photo(paths["images_dir"] / frame["image"])
    # K counts from the corner of the first pixel, the detector from its center
    to_centers = np.array([[1.0, 0.0, -0.5], [0.0, 1.0, -0.5], [0.0, 0.0, 1.0]])
    depth = np.load(paths["scene_dir"] / frame["depth"])
    return image, DepthView(
        depth=depth,
        size=(image.shape[1], image.shape[0]),
        matrix=to_scaled @ to_centers @ np.array(frame["K"]),
        rotation=np.array(frame["R"]),
        translation=np.array(frame["t"]),
    )


def score_eth3d_pair(
    pair: tuple[str, int, int, int],
    points_dir: Path | None = None,
    photo_dir: Path | None = None,
    variants: bool = False,
    descriptor_dir: Path | None = None,
) -> tuple[tuple[str, int], Score | None]:
    """Score one pair of photos of a scene with depth.

    :param pair: What :func:`select_eth3d_pairs` gives.
    :param points_dir: Folder of the point files, or None.
    :param photo_dir: Folder to write the photos into, or None.
    :param variants: Whether to score :data:`VARIANTS` too.
    :param descriptor_dir: Folder of further descriptors, or None.
    :return: The scene and level of the pair, and the score.
    """
    from lsfm.synthetic import transfer_segments

    scene, level, *indices = pair
    (first_image, first_depth), (second_image, second_depth) = (
        load_eth3d_view(scene, index) for index in indices
    )
    name = f"eth3d_{scene}_{indices[0]}_{indices[1]}"
    first, second = describe(first_image), describe(second_image)
    write_photos(photo_dir, name, (first_image, second_image), (first, second))
    moved = transfer_segments(first.ends, first_depth, second_depth)
    same = moved.correspondences(second.ends)
    points = read_points(points_dir, name)
    score = score_pair(
        first,
        second,
        same,
        ~moved.known,
        points,
        variants=variants,
        extended=extend(first, second, descriptor_dir, name),
    )
    return (scene, level), score


def render_view(index: int) -> tuple[View, np.ndarray]:
    """Render a view of the church scene and describe it.

    :param index: Position on the circle around the scene.
    :return: The view, and whether each usable segment shows each 3D line of
        the scene, one column per 3D line.
    """
    from lsfm.synthetic import (
        CameraRig,
        SceneGroundTruth,
        build_church_scene,
        line_correspondences,
        render_textured,
        segments_to_array,
    )

    scene = build_church_scene()
    rig = CameraRig.orbital(
        RENDERED_VIEWS,
        target=tuple(scene.center()),
        radius=22.0,
        height=8.0,
        focal_length=700.0,
        image_width=800,
        image_height=600,
    )
    gt = SceneGroundTruth(scene, rig, occlusion=True)
    color = render_textured(scene, gt, index, draw_edges=False)
    view = describe(np.array(Image.fromarray(color).convert("L")))

    # the renderer samples pixel i at i + 0.5, the detector at i
    known = segments_to_array(gt.segments_2d(index)).reshape(-1, 4) - 0.5
    either_way = np.zeros((len(view.ends), len(known)), dtype=bool)
    for ends in (known, known[:, [2, 3, 0, 1]]):
        either_way |= line_correspondences(
            view.ends, ends, max_distance=3.0, min_overlap=0.6
        )
    shows = np.zeros((len(view.ends), len(gt.gt_lines_3d)), dtype=bool)
    segment, line = np.nonzero(either_way)
    shows[segment, np.array(gt.parent_indices(index), dtype=int)[line]] = True
    return view, shows


def score_step(step: int) -> tuple[int, list[Score | None]]:
    """Score all pairs of rendered views that are some steps apart.

    :param step: Number of steps on the circle.
    :return: The angle between the views in degrees and the scores.
    """
    views = [render_view(index) for index in range(RENDERED_VIEWS)]
    scores = []
    for (first, first_shows), (second, second_shows) in zip(views, views[step:]):
        same = first_shows.astype(int) @ second_shows.T.astype(int) > 0
        # textures draw many lines that the scene does not list
        unknown = ~first_shows.any(axis=1)
        scores.append(score_pair(first, second, same, unknown))
    return step * 360 // RENDERED_VIEWS, scores


def format_tables(groups: dict[str, dict[Any, list[Score]]]) -> str:
    """Format the mean scores of all sets of image pairs.

    :param groups: Scores per level, for each set of pairs.
    :return: One Markdown table per set.
    """
    lines: list[str] = []
    for title, levels in groups.items():
        scores = [score for level in levels.values() for score in level]
        if not scores:
            lines += [title, "", "No pair could be scored.", ""]
            continue
        # the fifth way is shown only where every pair of the set had points
        ways = min(len(score.metrics) for score in scores)
        methods = (*METHODS, POINTS_METHOD)[:ways]
        mean = np.mean([score.metrics[:ways] for score in scores], axis=0)
        usable = np.mean([score.usable for score in scores])
        possible = np.mean([score.possible for score in scores])
        # with few segments the best matches are nearly all matches
        columns = ["AP", "best F1", f"top {TOP}"][: 3 if possible > TOP else 2]
        head = "| Method |" + "".join(f" {name} |" for name in columns)
        head += "".join(f" AP {level} |" for level in levels)
        lines += [title, "", head, "|---" * (head.count("|") - 1) + "|"]
        for k, method in enumerate(methods):
            cells = [*mean[k, : len(columns)]]
            for level in levels.values():
                cells.append(np.mean([score.metrics[k, 0] for score in level]))
            lines.append(f"| {method} |" + "".join(f" {v:.3f} |" for v in cells))
        lines += [
            "",
            f"{len(scores)} pairs; on average {usable:.1f} usable segments in an "
            f"image, {possible:.1f} of the first image's with a counterpart; "
            f"{1000 * np.mean([score.seconds for score in scores]):.0f} ms for "
            "graph matching.",
        ]
        gains = [score.metrics[3, 0] - score.metrics[2, 0] for score in scores]
        lines.append(
            f"The graph descriptor changes the AP by {np.mean(gains):+.3f}, and "
            f"raises it in {np.sum(np.array(gains) > 0)} of {len(gains)} pairs."
        )
        if ways > len(METHODS):
            gains = [score.metrics[4, 0] - score.metrics[3, 0] for score in scores]
            lines.append(
                f"The points change the AP by {np.mean(gains):+.3f}, and raise it "
                f"in {np.sum(np.array(gains) > 0)} of {len(gains)} pairs."
            )
        junctions = [score.junctions for score in scores if score.junctions]
        if junctions:
            right, found = np.mean(junctions, axis=0)
            lines.append(f"Matched junctions per pair: {found:.1f}, right {right:.1f}.")
        lines.append("")
        others = [
            key for key in scores[0].others if all(key in s.others for s in scores)
        ]
        if others:
            lines += ["| Variant | AP |", "|---|---|"]
            for key in others:
                mean_ap = np.mean([score.others[key] for score in scores])
                lines.append(f"| {key} | {mean_ap:.3f} |")
            lines.append("")
    return "\n".join(lines)


def time_matching(sequences: Sequence[str]) -> tuple[list[float], int]:
    """Time the matching of the HPatches graphs in this process.

    :param sequences: HPatches sequences.
    :return: Mean milliseconds per pair to match two images and to match two
        prepared ones, each the median of :data:`TIMING_RUNS` runs, and the
        number of matched segments of all pairs.
    """
    import le_lfd  # type: ignore[import-untyped]

    options = le_lfd.LineGraphMatcherOptions()
    options.min_length = MIN_LENGTH
    matcher = le_lfd.LineGraphMatcher(options)
    totals: list[list[float]] = [[], []]
    found = 0
    for pair in ((name, level) for name in sequences for level in LEVELS):
        images, _ = load_hpatches(pair)
        views = [describe(image) for image in images]
        inputs = [(view.segments, view.graph, view.lbd) for view in views]
        prepared = [matcher.prepare(*value) for value in inputs]
        calls = (
            functools.partial(matcher.match, *inputs[0], *inputs[1]),
            functools.partial(matcher.match_views, *prepared),
        )
        for total, call in zip(totals, calls):
            seconds = []
            for _ in range(TIMING_RUNS):
                start = time.perf_counter()
                matches = call()
                seconds.append(time.perf_counter() - start)
            total.append(float(np.median(seconds)))
        found += len(matches.lines)
    return [1000 * float(np.mean(total)) for total in totals], found


def format_timing(sequences: Sequence[str]) -> str:
    """Time the matching with each number of threads and format the table.

    :param sequences: HPatches sequences.
    :return: A Markdown table.
    """
    lines = [
        "| Threads | Per pair | Per pair, images prepared before |",
        "|---" * 3 + "|",
    ]
    matches = []
    context = multiprocessing.get_context("spawn")
    for threads in TIMING_THREADS:
        # OpenCV reads its number of threads once, when a process first uses them
        os.environ["OPENCV_FOR_THREADS_NUM"] = str(threads)
        with context.Pool(1) as pool:
            (full, prepared), found = pool.apply(time_matching, (sequences,))
        lines.append(f"| {threads} | {full:.0f} ms | {prepared:.0f} ms |")
        matches.append(found)
    pairs = len(sequences) * len(LEVELS)
    lines += ["", f"{pairs} pairs, {matches[0]} matched segments in all."]
    return "\n".join(lines)


def time_building(sequences: Sequence[str]) -> str:
    """Time the building of the graphs of full-size HPatches photos.

    The first two photos of each sequence are detected with the detector's
    default thresholds. Only the build is timed, on one thread, as the median of
    :data:`TIMING_RUNS` runs.

    :param sequences: HPatches sequences.
    :return: A Markdown table.
    """
    import le_lsd  # type: ignore[import-untyped]

    from lsfm.data import TestImages

    images = TestImages()
    paths = [p for name in sequences for p in images.hpatches_pair(name, 2)[:2]]
    # a build without min_length takes every segment only, and can still be timed
    known = hasattr(le_lsd.LineGraphOptions(), "min_length")
    lengths = [length for length in BUILD_LENGTHS if known or not length]
    seconds: dict[int, list[float]] = {length: [] for length in lengths}
    junctions = dict.fromkeys(lengths, 0)
    segments = 0
    for path in paths:
        detector = le_lsd.LsdEL()
        detector.detect(np.array(Image.open(path).convert("L")))
        segments += len(detector.line_segments())
        for length in lengths:
            options = le_lsd.LineGraphOptions()
            if length:
                options.min_length = length
            builder = le_lsd.LineGraphBuilder(options)
            runs = []
            for _ in range(TIMING_RUNS):
                start = time.perf_counter()
                graph = builder.build(detector)
                runs.append(time.perf_counter() - start)
            seconds[length].append(float(np.median(runs)))
            junctions[length] += len(graph.constraints())
    lines = ["| min_length | Build per image | Junctions per image |", "|---" * 3 + "|"]
    for length in lengths:
        lines.append(
            f"| {length} | {1000 * np.mean(seconds[length]):.0f} ms "
            f"| {junctions[length] / len(paths):.0f} |"
        )
    size = segments / len(paths)
    lines += ["", f"{len(paths)} photos, {size:.0f} segments per photo."]
    return "\n".join(lines)


def _run(
    function: Callable[[Any], tuple[Any, Any]], work: Sequence[Any], jobs: int
) -> list[tuple[Any, Any]]:
    """Apply a function to all items, in several processes if asked to."""
    if jobs == 1:
        return [function(item) for item in work]
    with multiprocessing.Pool(jobs) as pool:
        return pool.map(function, work, chunksize=1)


def main() -> None:
    """Run the line graph benchmark."""
    from lsfm.data import HPATCHES_LINE_SEQUENCES, TestImages

    parser = argparse.ArgumentParser(
        description="Compare matching line graphs with matching LBD alone."
    )
    parser.add_argument(
        "--sequences",
        nargs="+",
        default=list(HPATCHES_LINE_SEQUENCES),
        help="HPatches sequences (default: ten with buildings).",
    )
    parser.add_argument(
        "--scenes",
        nargs="+",
        default=list(ETH3D_SCENES),
        help="ETH3D scenes (default: eight with buildings, rooms or machines).",
    )
    parser.add_argument(
        "--jobs",
        type=int,
        choices=range(1, 65),
        metavar="N",
        default=1,
        help="Processes (default: 1).",
    )
    parser.add_argument(
        "--points",
        type=user_path,
        metavar="DIR",
        help="Also match the photos with the points of DIR/<pair>.npy.",
    )
    parser.add_argument(
        "--write-photos",
        type=user_path,
        metavar="DIR",
        help="Write the photos and segments of all pairs into DIR, for a point "
        "matcher or a descriptor.",
    )
    parser.add_argument(
        "--variants",
        action="store_true",
        help="With --points, also score other settings of the matcher.",
    )
    parser.add_argument(
        "--descriptors",
        type=user_path,
        metavar="DIR",
        help="Also match with the descriptors of DIR/<pair>_a.npy added to LBD.",
    )
    parser.add_argument(
        "--timing",
        action="store_true",
        help="Only time the matching of the HPatches graphs.",
    )
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    if args.points is not None and not args.points.is_dir():
        parser.error(f"--points: {args.points} is not a folder")
    if args.variants and args.points is None:
        parser.error("--variants needs --points")
    if args.descriptors is not None and not args.descriptors.is_dir():
        parser.error(f"--descriptors: {args.descriptors} is not a folder")
    if args.timing:
        print(format_timing(args.sequences))
        print()
        print(time_building(args.sequences))
        return
    run = functools.partial(_run, jobs=args.jobs)
    folders = {
        "points_dir": args.points,
        "photo_dir": args.write_photos,
        "variants": args.variants,
        "descriptor_dir": args.descriptors,
    }
    if args.write_photos is not None:
        args.write_photos.mkdir(parents=True, exist_ok=True)

    groups: dict[str, dict[Any, list[Score]]] = {}
    try:
        TestImages().hpatches_pair(args.sequences[0], LEVELS[0])
    except FileNotFoundError as exc:
        missing = str(exc).splitlines()[0]
        log.warning("Skipping HPatches, run ./tools/scripts/setup_hpatches.sh")
        log.warning("%s", missing)
    else:
        log.info("Scoring %d HPatches sequences", len(args.sequences))
        pairs = [(name, level) for name in args.sequences for level in LEVELS]
        photos: dict[int, list[Score]] = {level: [] for level in LEVELS}
        for level, score in run(functools.partial(score_photo_pair, **folders), pairs):
            if score is not None:
                photos[level].append(score)
        groups["HPatches, by target image"] = photos

    try:
        work = [pair for name in args.scenes for pair in select_eth3d_pairs(name)]
    except FileNotFoundError as exc:
        missing = str(exc).splitlines()[0]
        log.warning(
            "Skipping ETH3D, run ./tools/scripts/setup_eth3d.sh --depth --scenes %s",
            ",".join(args.scenes),
        )
        log.warning("%s", missing)
    else:
        log.info("Scoring %d pairs of %d ETH3D scenes", len(work), len(args.scenes))
        by_angle: dict[Any, list[Score]] = {}
        by_scene: dict[Any, list[Score]] = {}
        for (scene, angle), score in run(
            functools.partial(score_eth3d_pair, **folders), work
        ):
            if score is not None:
                by_angle.setdefault(angle, []).append(score)
                by_scene.setdefault(scene, []).append(score)
        groups["ETH3D, by largest angle in degrees"] = dict(sorted(by_angle.items()))
        groups["ETH3D, by scene"] = by_scene

    log.info("Scoring rendered views")
    groups["Rendered views, by angle in degrees"] = {
        angle: [score for score in scores if score is not None]
        for angle, scores in run(score_step, (1, 2, 3))
    }
    if args.points is not None:
        for title in (
            "HPatches, by target image",
            "ETH3D, by largest angle in degrees",
        ):
            scores = [s for level in groups.get(title, {}).values() for s in level]
            without = sum(len(score.metrics) == len(METHODS) for score in scores)
            if without:
                log.warning("%s: %d pairs without a point file", title, without)
    print(format_tables(groups))


if __name__ == "__main__":
    main()
