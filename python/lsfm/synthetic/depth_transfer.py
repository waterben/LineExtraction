"""Find where the segments of one image lie in another, given depth and poses.

A homography tells it for flat scenes only. Where the depth of both images is
known, points along a segment can be taken into space and seen from the other
camera, which also tells what is hidden there.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from lsfm.synthetic.evaluation import line_correspondences

#: Relative difference of depth from which on two surfaces are not the same.
_STEP = 0.05

#: Number of hidden points in a row, two pixels apart, that split a segment.
_GAP = 3


@dataclass(frozen=True)
class DepthView:
    """Depth and camera of one image.

    Pixels have their centers at whole numbers, as the detectors give them.
    """

    #: Distance along the viewing direction, NaN where unknown. It may have
    #: fewer values than the image has pixels.
    depth: NDArray[np.floating[Any]]
    #: Width and height of the image in pixels.
    size: tuple[int, int]
    #: Camera matrix, shape ``(3, 3)``.
    matrix: NDArray[np.floating[Any]]
    #: ``rotation @ X + translation`` takes a point into the camera.
    rotation: NDArray[np.floating[Any]]
    translation: NDArray[np.floating[Any]]

    def lookup(self, pixels: NDArray[np.floating[Any]]) -> NDArray[np.float64]:
        """Read the depth at pixels.

        :param pixels: Pixels, shape ``(..., 2)``.
        :return: Their depth, NaN where unknown or outside the image.
        """
        height, width = self.depth.shape
        with np.errstate(invalid="ignore"):
            column = np.floor((pixels[..., 0] + 0.5) * width / self.size[0])
            row = np.floor((pixels[..., 1] + 0.5) * height / self.size[1])
            inside = (column >= 0) & (column < width) & (row >= 0) & (row < height)
        ret = np.full(inside.shape, np.nan)
        ret[inside] = self.depth[
            row[inside].astype(np.intp), column[inside].astype(np.intp)
        ]
        return ret


@dataclass(frozen=True)
class TransferredSegments:
    """Segments of one image as another image sees them."""

    #: End points of the visible pieces, in the direction of their segment, shape
    #: ``(M, 4)``. Something in front can split a segment into several pieces.
    ends: NDArray[np.float64]
    #: The segment each piece belongs to, shape ``(M,)``, ascending.
    source: NDArray[np.intp]
    #: Whether it is known what the other image shows of each of the ``N``
    #: segments, shape ``(N,)``. A segment that is known, but has no piece, is
    #: hidden there or lies outside.
    known: NDArray[np.bool_]

    def correspondences(self, target: NDArray[np.floating[Any]]) -> NDArray[np.bool_]:
        """Find which segments of the other image show the same lines.

        :param target: Segments of the other image, shape ``(K, 4)``.
        :return: Whether a visible piece of segment ``i`` corresponds to target
            ``j`` by :func:`~lsfm.synthetic.evaluation.line_correspondences`,
            shape ``(N, K)``.
        """
        same = line_correspondences(self.ends, target)
        ret = np.zeros((len(self.known), same.shape[1]), dtype=bool)
        np.logical_or.at(ret, self.source, same)
        return ret


def _nanmedian(values: NDArray[np.float64]) -> NDArray[np.float64]:
    """Compute the median over the last axis, NaN where no value is known."""
    count = np.isfinite(values).sum(axis=-1)
    ordered = np.sort(values, axis=-1)  # NaN last
    middle = np.maximum(count - 1, 0) // 2
    ret: NDArray[np.float64] = np.take_along_axis(ordered, middle[..., None], -1)[
        ..., 0
    ]
    return ret


def _visible_runs(
    visible: NDArray[np.bool_], hidden: NDArray[np.bool_]
) -> list[NDArray[np.intp]]:
    """Split the visible points of a segment where something hides it."""
    places = np.flatnonzero(visible)
    covered = np.append(0, np.cumsum(hidden))
    between = covered[places[1:]] - covered[places[:-1]]
    return np.split(places, np.flatnonzero(between >= _GAP) + 1)


def _edge_depth(
    view: DepthView, pixels: NDArray[np.float64], normal: NDArray[np.float64]
) -> NDArray[np.float64]:
    """Read the depth of points on image edges.

    An edge often is the outline of something in front of something else, and
    then belongs to the nearer of the two. Its own pixels can show either. Where
    only one side has a depth, as for a roof against the sky, the point gets that.
    """
    offsets = np.array([1.0, 2.0, 3.0])[:, None]
    left, right = (
        _nanmedian(view.lookup(pixels[..., None, :] + sign * offsets * normal))
        for sign in (-1, 1)
    )
    nearer, farther = np.fmin(left, right), np.fmax(left, right)
    with np.errstate(invalid="ignore"):
        same = farther <= (1 + _STEP) * nearer
    # on a plane, the inverse depth changes evenly over the image
    ret: NDArray[np.float64] = np.where(
        same, 2 * nearer * farther / (nearer + farther), nearer
    )
    return ret


def transfer_segments(
    segments: NDArray[np.floating[Any]],
    first: DepthView,
    second: DepthView,
    depth_tolerance: float = 0.03,
    min_known: float = 0.7,
    min_visible: float = 0.3,
    max_bend: float = 1.0,
) -> TransferredSegments:
    """Find where the segments of one image lie in another.

    Points at every second pixel of a segment are taken into space with the
    depth of the first image and projected into the second one. A point is
    visible there if the second image has the same depth within two pixels of
    it, and hidden if all depths there are smaller. Its state is unknown where
    either image has no depth, or the second one only a larger depth.

    A point on an edge has the depth of the nearer side. If only one side has a
    depth, it has that one, which is wrong where the other side is nearer.

    :param segments: Segments of the first image as ``(x1, y1, x2, y2)`` rows,
        shape ``(N, 4)``.
    :param first: Depth and camera of the first image.
    :param second: Depth and camera of the second image.
    :param depth_tolerance: Largest relative difference between the depth of a
        visible point and that of the second image.
    :param min_known: Least share of a segment's points whose state must be
        known to call the segment hidden.
    :param min_visible: Least share of a segment's points that must be visible.
    :param max_bend: Largest distance in pixels, as a root mean square, of the
        visible points from a straight line. Where they lie farther off, their
        depth is wrong and the segment is unknown.
    :return: The visible pieces in the second image, and which segments are known.
    :raises ValueError: If ``segments`` does not have the stated shape.
    """
    rows = np.asarray(segments, dtype=np.float64)
    if rows.ndim != 2 or rows.shape[1] != 4:
        raise ValueError(f"segments must have shape (N, 4), not {rows.shape}")
    ends: list[NDArray[np.float64]] = []
    source: list[int] = []
    known = np.zeros(len(rows), dtype=bool)
    lengths = np.hypot(rows[:, 2] - rows[:, 0], rows[:, 3] - rows[:, 1])
    reach = np.array([(x, y) for y in range(-2, 3) for x in range(-2, 3)], dtype=float)
    turn = second.rotation @ first.rotation.T
    shift = second.translation - turn @ first.translation
    inverse = np.linalg.inv(first.matrix)

    for i, (row, length) in enumerate(zip(rows, lengths, strict=True)):
        if not (np.isfinite(length) and length > 0):
            continue
        steps = np.linspace(0, 1, max(3, int(np.ceil(length / 2)) + 1))[:, None]
        direction = (row[2:] - row[:2]) / length
        pixels = row[:2] + steps * (row[2:] - row[:2])
        depth = _edge_depth(first, pixels, np.array([-direction[1], direction[0]]))

        rays = np.column_stack([pixels, np.ones(len(pixels))]) @ inverse.T
        points = depth[:, None] * rays @ turn.T + shift
        behind = points[:, 2] <= 0
        projected = points @ second.matrix.T
        with np.errstate(invalid="ignore", divide="ignore"):
            projected = projected[:, :2] / projected[:, 2:]
            projected[behind] = np.nan
            outside = behind | (
                (projected < -0.5) | (projected > np.array(second.size) - 0.5)
            ).any(axis=1)
            around = second.lookup(projected[:, None] + reach) / points[:, 2:]
            visible = ~outside & (np.abs(around - 1) <= depth_tolerance).any(axis=1)
            nearest = np.fmin.reduce(around, axis=1)
            farthest = np.fmax.reduce(around, axis=1)
            hidden = ~outside & (farthest < 1 - depth_tolerance) & (nearest > 0)

        if visible.sum() >= max(3, min_visible * len(pixels)):
            seen = projected[visible]
            center = seen.mean(axis=0)
            _, spread, axes = np.linalg.svd(seen - center, full_matrices=False)
            if spread[1] > max_bend * np.sqrt(len(seen)):
                continue
            axis = axes[0] * np.sign(axes[0] @ (seen[-1] - seen[0]) or 1.0)
            for run in _visible_runs(visible, hidden):
                along = (projected[run] - center) @ axis
                ends.append(center + np.outer([along.min(), along.max()], axis))
                source.append(i)
            known[i] = True
        else:
            known[i] = (visible | hidden | outside).mean() >= min_known
    return TransferredSegments(
        ends=np.array(ends, dtype=np.float64).reshape(-1, 4),
        source=np.array(source, dtype=np.intp),
        known=known,
    )
