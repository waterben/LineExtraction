#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = [
#     "lomatch==1.2.0",
#     "numpy==2.6.0",
#     "opencv-python==5.1.0.95",
#     "torch==2.16.0",
#     "torchvision==0.29.2",
# ]
# ///
"""Write the point files that ``line_graph_benchmark --points`` reads.

For every ``<pair>_a.png`` and ``<pair>_b.png`` of a folder, as
``line_graph_benchmark --write-photos`` writes them, this writes ``<pair>.npy``:
an ``(N, 4)`` array of matched points, x and y in the first photo and in the
second, with the center of the top-left pixel at (0, 0).

``--matcher loma`` matches with LoMa-B and the weights that were trained on
commercially licensed data only, ``--matcher sift`` with SIFT of OpenCV, a ratio
test and a cross check. ``--epipolar`` keeps the matches that fit the
fundamental matrix MAGSAC finds among them. ``--matches DIR`` takes the point
files of an earlier run instead of matching again, to filter them.

LoMa and PyTorch are not dependencies of this repository. ``uv`` installs them
into an environment of their own, and the weights are downloaded on first use::

    uv run --script evaluation/python/tools/point_matches.py /tmp/photos /tmp/points
"""

from __future__ import annotations

import argparse
import hashlib
import importlib
import logging
from collections.abc import Callable
from pathlib import Path
from typing import Any

import cv2
import numpy as np

log = logging.getLogger("point_matches")

#: LoMa-B trained on commercially licensed data only.
LOMA_WEIGHTS = (
    "https://github.com/davnords/storage/releases/download/loma/commercial_loma_B.pt"
)

#: Largest ratio of the nearest to the second-nearest SIFT distance of a match,
#: from the first photo to the second.
RATIO = 0.8

#: Farthest a match may lie from its epipolar line with ``--epipolar``, in pixels.
EPIPOLAR_DISTANCE = 1.0

Matcher = Callable[[Path, Path], np.ndarray]


def loma_matcher() -> Matcher:
    """Load LoMa-B.

    :return: A function that matches two photos.
    """
    # imported by name: these are installed for this script only
    torch: Any = importlib.import_module("torch")
    loma: Any = importlib.import_module("loma.loma")

    model = loma.LoMa(loma.LoMaB(weights_url=LOMA_WEIGHTS))
    described: dict[bytes, Any] = {}

    def describe(path: Path) -> Any:
        # a photo of several pairs is described once: that takes most of the time
        key = hashlib.sha256(path.read_bytes()).digest()
        if key not in described:
            described[key] = model.detect_and_describe(str(path))
        return described[key]

    def match(first: Path, second: Path) -> np.ndarray:
        keys_a, a, *size_a = describe(first)
        keys_b, b, *size_b = describe(second)
        with torch.inference_mode():
            scores = model(keys_a, keys_b, a, b)["scores"]
            partners = loma.filter_matches(scores, model.cfg.filter_threshold)[0][0]
        rows = (partners > -1).nonzero().ravel()
        points = np.hstack(
            [
                loma.to_pixel_coords(keys_a[0][rows], *size_a).cpu().numpy(),
                loma.to_pixel_coords(keys_b[0][partners[rows]], *size_b).cpu().numpy(),
            ]
        )
        # LoMa counts from the corner of the first pixel
        ret: np.ndarray = points - 0.5
        return ret

    return match


def sift_matcher() -> Matcher:
    """Create a SIFT matcher.

    :return: A function that matches two photos.
    """
    sift = cv2.SIFT.create()
    matcher = cv2.BFMatcher(cv2.NORM_L2)

    def match(first: Path, second: Path) -> np.ndarray:
        # typed, as OpenCV returns None for a photo without any key point
        found: list[Any] = [
            sift.detectAndCompute(np.array(cv2.imread(str(path), 0)), None)
            for path in (first, second)
        ]
        (keys_a, a), (keys_b, b) = found
        if a is None or b is None or min(len(a), len(b)) < 2:
            return np.empty((0, 4))
        back = {m.queryIdx: m.trainIdx for m in matcher.match(b, a)}
        rows = [
            (*keys_a[m.queryIdx].pt, *keys_b[m.trainIdx].pt)
            for m, other in matcher.knnMatch(a, b, k=2)
            if m.distance < RATIO * other.distance and back[m.trainIdx] == m.queryIdx
        ]
        return np.array(rows).reshape(-1, 4)

    return match


def stored_matcher(directory: Path) -> Matcher:
    """Read matches of an earlier run.

    :param directory: Folder of the point files.
    :return: A function that gives the matches of the pair of two photos.
    """

    def match(first: Path, second: Path) -> np.ndarray:
        name = f"{first.stem.removesuffix('_a')}.npy"
        ret: np.ndarray = np.load(directory / name, allow_pickle=False)
        return ret

    return match


def fit_epipolar(points: np.ndarray) -> np.ndarray:
    """Keep the matches that fit one fundamental matrix.

    :param points: Matched points, shape ``(N, 4)``.
    :return: The matches that MAGSAC counts as inliers.
    """
    # seven points determine a fundamental matrix, so fewer all fit
    if len(points) < 8:
        return points
    cv2.setRNGSeed(0)
    # typed, as OpenCV returns None where it finds no matrix
    found: Any = cv2.findFundamentalMat(
        points[:, :2], points[:, 2:], cv2.USAC_MAGSAC, EPIPOLAR_DISTANCE, 0.999999
    )
    matrix, inliers = found
    if matrix is None:
        return points[:0]
    ret: np.ndarray = points[inliers.ravel().astype(bool)]
    return ret


def main() -> None:
    """Match the photos of all pairs of a folder."""
    parser = argparse.ArgumentParser(
        description="Write the point files of line_graph_benchmark."
    )
    parser.add_argument("photos", type=Path, help="Folder of the photos.")
    parser.add_argument("points", type=Path, help="Folder to write the points into.")
    parser.add_argument(
        "--matcher", choices=["loma", "sift"], default="loma", help="Default: loma."
    )
    parser.add_argument(
        "--matches",
        type=Path,
        metavar="DIR",
        help="Read the matches of DIR/<pair>.npy instead of matching.",
    )
    parser.add_argument(
        "--epipolar",
        action="store_true",
        help="Keep the matches that fit the epipolar geometry only.",
    )
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    pairs = sorted(args.photos.glob("*_a.png"))
    if not pairs:
        parser.error(f"no <pair>_a.png in {args.photos}")
    args.points.mkdir(parents=True, exist_ok=True)
    if args.matches is not None:
        match = stored_matcher(args.matches)
    else:
        match = loma_matcher() if args.matcher == "loma" else sift_matcher()

    counts: dict[str, list[int]] = {}
    for index, first in enumerate(pairs, 1):
        pair = first.stem.removesuffix("_a")
        points = match(first, first.with_name(f"{pair}_b.png")).astype(np.float32)
        if args.epipolar:
            points = fit_epipolar(points)
        np.save(args.points / f"{pair}.npy", points)
        counts.setdefault(pair.split("_")[0], []).append(len(points))
        log.info("%d/%d %s: %d matches", index, len(pairs), pair, len(points))
    for name, numbers in counts.items():
        log.info(
            "%s: %d pairs, a median of %.0f matches",
            name,
            len(numbers),
            np.median(numbers),
        )


if __name__ == "__main__":
    main()
