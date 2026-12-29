#!/usr/bin/env python3
"""Measure what ``PrecisionOptimize`` gains on detected lines.

Each picture holds rectangles at random places and angles, rendered with the
share of every pixel they cover, blurred and with noise, so their edges are
known exactly. A detector runs on it with its "balanced" preset. Every detected
segment that lies on an edge is then compared with that edge, before and after
the refinement.

Usage::

    bazel run -c opt //evaluation/python:refinement_report

Output: the Markdown table of ``docs/results/line-refinement.md``.
"""

from __future__ import annotations

import argparse
import io
import sys
import time
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from PIL import Image

import le_algorithm
import le_geometry
import le_imgproc
from lsfm.synthetic.evaluation import line_correspondences
from lsfm_analyzer import Session

DETECTORS = ("LsdCC", "LsdCP", "LsdEL")

#: Standard deviations of the noise, in gray values.
NOISE = (0.0, 5.0, 10.0, 20.0)

#: Rectangles per row and column of a picture, and the side of their cell.
TILES, CELL = 5, 100

#: Samples per pixel and axis for the share of a pixel a rectangle covers.
SAMPLES = 8

Edges = NDArray[np.float64]


@dataclass(frozen=True)
class Gain:
    """The errors of the segments on an edge, before and after the refinement."""

    lines: int
    before: float
    after: float
    before_worst: float
    after_worst: float
    before_angle: float
    after_angle: float
    microseconds: float


def render(seed: int, blur: float = 0.8) -> tuple[NDArray[np.float64], Edges]:
    """Draw one picture without noise and give the sides of its rectangles.

    :return: The picture and the edges as ``(x1, y1, x2, y2)`` rows.
    """
    rng = np.random.default_rng(seed)
    size = TILES * CELL
    picture = np.full((size, size), 190.0)
    edges = []
    offsets = (np.arange(SAMPLES) + 0.5) / SAMPLES - 0.5
    pixels = (np.arange(CELL)[:, None] + offsets).ravel()
    for row in range(TILES):
        for column in range(TILES):
            center = np.array(
                [column * CELL + CELL / 2, row * CELL + CELL / 2]
            ) + rng.uniform(-5, 5, 2)
            half = rng.uniform(18, 30, 2)
            angle = rng.uniform(0, np.pi)
            axis = np.array([np.cos(angle), np.sin(angle)])
            normal = np.array([-axis[1], axis[0]])
            corners = [
                center + axis * half[0] * a + normal * half[1] * b
                for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))
            ]
            edges += [(*corners[i], *corners[(i + 1) % 4]) for i in range(4)]

            x = column * CELL + pixels - center[0]
            y = row * CELL + pixels - center[1]
            along = x[None, :] * axis[0] + y[:, None] * axis[1]
            across = x[None, :] * normal[0] + y[:, None] * normal[1]
            inside = (np.abs(along) <= half[0]) & (np.abs(across) <= half[1])
            share = inside.reshape(CELL, SAMPLES, CELL, SAMPLES).mean(axis=(1, 3))
            cell = picture[
                row * CELL : (row + 1) * CELL, column * CELL : (column + 1) * CELL
            ]
            cell -= share * rng.uniform(80, 150)
    if blur:
        reach = int(np.ceil(3 * blur))
        kernel = np.exp(-0.5 * (np.arange(-reach, reach + 1) / blur) ** 2)
        kernel /= kernel.sum()
        padded = np.pad(picture, reach, mode="edge")
        for axis_index in (0, 1):
            padded = np.apply_along_axis(
                np.convolve, axis_index, padded, kernel, "valid"
            )
        picture = padded
    return picture, np.array(edges)


def on_edges(lines: Edges, edges: Edges) -> list[tuple[int, int]]:
    """The segments that lie on an edge, as ``(line, edge)`` pairs."""
    # a detector gives a segment either direction
    both = np.concatenate([edges, edges[:, [2, 3, 0, 1]]])
    match = line_correspondences(both, lines, max_distance=2.0, max_angle=5.0)
    pairs = []
    for line in range(len(lines)):
        found = np.flatnonzero(match[:, line]) % len(edges)
        if len(found):
            pairs.append((line, int(found[0])))
    return pairs


def errors(line: Edges, edge: Edges) -> tuple[float, float]:
    """Mean end point distance to the edge's line in px, and the angle in degrees."""
    start, direction = edge[:2], edge[2:] - edge[:2]
    direction = direction / np.linalg.norm(direction)
    normal = np.array([-direction[1], direction[0]])
    off = np.abs((line.reshape(2, 2) - start) @ normal).mean()
    own = line[2:] - line[:2]
    cosine = abs(own @ direction) / np.linalg.norm(own)
    return float(off), float(np.degrees(np.arccos(min(cosine, 1.0))))


def _rows(segments: Sequence[le_geometry.LineSegment_f64]) -> Edges:
    return np.array(
        [(*s.start_point(), *s.end_point()) for s in segments], dtype=np.float64
    ).reshape(-1, 4)


def measure(
    detector: str,
    pictures: Sequence[tuple[NDArray[np.uint8], Edges]],
    optimizer: le_algorithm.PrecisionOptimize,
) -> Gain:
    """Detect on every picture, refine the segments on an edge and compare both."""
    session = Session(detector)
    session.apply_preset("balanced")
    gradient = le_imgproc.SobelGradient()
    before, after, seconds = [], [], 0.0
    for picture, edges in pictures:
        encoded = io.BytesIO()
        Image.fromarray(picture).save(encoded, format="png")
        session.load_image(encoded.getvalue())
        lines = session.detect()[:, :4].astype(np.float64)
        pairs = on_edges(lines, edges)
        segments = [
            le_geometry.LineSegment_f64.from_endpoints(*lines[i]) for i, _ in pairs
        ]
        gradient.process(session.image)
        magnitude = np.asarray(gradient.magnitude(), np.float32)
        start = time.perf_counter()
        _, refined = optimizer.optimize_all(magnitude, segments)
        seconds += time.perf_counter() - start
        for (i, edge), row in zip(pairs, _rows(refined)):
            before.append(errors(lines[i], edges[edge]))
            after.append(errors(row, edges[edge]))
    old, new = np.array(before), np.array(after)
    return Gain(
        len(old),
        float(np.median(old[:, 0])),
        float(np.median(new[:, 0])),
        float(np.percentile(old[:, 0], 90)),
        float(np.percentile(new[:, 0], 90)),
        float(np.median(old[:, 1])),
        float(np.median(new[:, 1])),
        1e6 * seconds / len(old),
    )


def table(rows: Sequence[tuple[str, float, str, Gain]]) -> str:
    """Format the errors as a Markdown table."""
    out = [
        "| Detector | Noise | Interpolation | Lines | Median before | Median after "
        "| 90th before | 90th after | Angle before | Angle after | µs per line |",
        "|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    out += [
        f"| {detector} | {noise:g} | {kind} | {g.lines} | {g.before:.3f} | {g.after:.3f} "
        f"| {g.before_worst:.3f} | {g.after_worst:.3f} | {g.before_angle:.3f}° "
        f"| {g.after_angle:.3f}° | {g.microseconds:.0f} |"
        for detector, noise, kind, g in rows
    ]
    return "\n".join(out)


def main(argv: Sequence[str] | None = None) -> int:
    """Print the table of the report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pictures", type=int, default=20)
    args = parser.parse_args(argv)

    clean = [render(seed) for seed in range(args.pictures)]
    rows = []
    for noise in NOISE:
        rng = np.random.default_rng(int(noise))
        pictures = [
            (
                np.clip(np.round(p + rng.normal(0, noise, p.shape)), 0, 255).astype(
                    np.uint8
                ),
                edges,
            )
            for p, edges in clean
        ]
        for detector in DETECTORS:
            for kind, number in (("bilinear", 2), ("bicubic", 3)):
                optimizer = le_algorithm.PrecisionOptimize({"interpolation": number})
                rows.append(
                    (detector, noise, kind, measure(detector, pictures, optimizer))
                )
    print(table(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
