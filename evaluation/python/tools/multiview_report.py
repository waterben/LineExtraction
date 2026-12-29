#!/usr/bin/env python3
"""Measure the 3D lines ``MultiviewStereo`` makes from several views.

The church scene of ``lsfm.synthetic`` is seen by cameras on a circle around it,
so the true 3D lines and camera poses are known. The observations of each line
are its true projections with noise on the end points, or the segments a
detector finds on rendered pictures, assigned to their true lines.

Usage::

    bazel run -c opt //evaluation/python:multiview_report

Output: the Markdown tables of ``docs/results/multiview-lines.md``.
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

import le_geometry
import le_lsd
from lsfm.synthetic.camera_rig import CameraRig
from lsfm.synthetic.evaluation import line_correspondences
from lsfm.synthetic.ground_truth import SceneGroundTruth
from lsfm.synthetic.renderer import render_textured
from lsfm.synthetic.scene import build_church_scene

#: Cameras on the whole circle, 7.5 degrees apart.
CAMERAS = 48

#: Distance of the cameras from the middle of the scene, and their height over it.
RADIUS, HEIGHT = 12.0, 3.0

#: The first camera of each arc.
STARTS = tuple(range(0, CAMERAS, 6))

#: Views of an arc of 60 degrees, as steps from its first camera.
VIEWS = {2: (0, 8), 3: (0, 4, 8), 5: (0, 2, 4, 6, 8), 9: tuple(range(9))}

#: Two views at a smaller and a larger angle, as steps from the first camera.
PAIRS = {15: (3, 5), 30: (2, 6), 60: (0, 8)}

#: Standard deviations of the noise on the end points, in pixels.
NOISE = (0.25, 0.5, 1.0)

Segment = le_geometry.LineSegment_f64
#: One true 3D line: its index and, per camera, the segment observed of it.
Track = tuple[int, Mapping[int, Segment]]


@dataclass(frozen=True)
class Errors:
    """Errors of the reconstructed lines of one setting."""

    lines: int
    median: float
    worst: float
    angle: float


def errors_of(
    stereo: le_geometry.MultiviewStereo_f64,
    tracks: Sequence[Track],
    truth: Sequence[le_geometry.LineSegment3_f64],
    views: Mapping[int, Sequence[int]],
    noise: float,
    trials: int,
    seed: int = 0,
) -> Errors:
    """Triangulate every track and compare it with its true line.

    :param views: Per first camera of an arc, the cameras that observe.
    :return: The count of triangulations, the median and the 90th percentile of
        the mean distance of the true end points to the reconstructed line, in
        percent of the camera distance, and the median angle in degrees.
    """
    rng = np.random.default_rng(seed)
    distances: list[float] = []
    angles: list[float] = []
    for _ in range(trials):
        for start, (line, observed) in zip(_starts(tracks), tracks):
            observations = []
            for camera in views[start]:
                a = np.array(observed[camera].start_point())
                b = np.array(observed[camera].end_point())
                if noise:
                    a = a + rng.normal(0, noise, 2)
                    b = b + rng.normal(0, noise, 2)
                observations.append((camera, Segment.from_endpoints(*a, *b)))
            found = stereo.triangulate_segment(observations)
            origin = np.array(found.start_point())
            direction = np.array(found.end_point()) - origin
            length = float(np.linalg.norm(direction))
            if not length:
                continue
            direction /= length
            ends = np.array([truth[line].start_point(), truth[line].end_point()])
            off = (ends - origin) - np.outer((ends - origin) @ direction, direction)
            distances.append(100 * float(np.linalg.norm(off, axis=1).mean()) / RADIUS)
            true_direction = ends[1] - ends[0]
            cosine = abs(direction @ true_direction) / np.linalg.norm(true_direction)
            angles.append(float(np.degrees(np.arccos(min(cosine, 1.0)))))
    if not distances:
        return Errors(0, float("nan"), float("nan"), float("nan"))
    return Errors(
        len(distances) // trials,
        float(np.median(distances)),
        float(np.percentile(distances, 90)),
        float(np.median(angles)),
    )


def _starts(tracks: Sequence[Track]) -> list[int]:
    """The first camera of the arc each track was taken from."""
    return [min(observed) for _, observed in tracks]


def true_tracks(gt: SceneGroundTruth) -> list[Track]:
    """The lines every camera of an arc sees, with their true projections."""
    ret: list[Track] = []
    for start in STARTS:
        seen: dict[int, dict[int, Segment]] = {}
        for camera in range(start, start + 9):
            view = camera % CAMERAS
            for segment, line in zip(gt.segments_2d(view), gt.parent_indices(view)):
                seen.setdefault(line, {})[camera] = segment
        ret += [
            (line, observed) for line, observed in seen.items() if len(observed) == 9
        ]
    return ret


def detected_tracks(gt: SceneGroundTruth, tracks: Sequence[Track]) -> list[Track]:
    """Replace the true projections by detected segments.

    Each view gives a line the longest segment that lies on its true
    projection. Only tracks found in every view of their arc remain.
    """
    detector = le_lsd.LsdCC()
    pictures: dict[int, NDArray[np.float64]] = {}
    for view in sorted(
        {camera % CAMERAS for _, observed in tracks for camera in observed}
    ):
        colors = render_textured(gt.scene, gt, view, draw_edges=False)
        gray = (colors @ np.array([0.299, 0.587, 0.114])).round().astype(np.uint8)
        detector.detect(gray)
        pictures[view] = np.array(
            [(*s.start_point(), *s.end_point()) for s in detector.line_segments()],
            dtype=np.float64,
        ).reshape(-1, 4)

    ret: list[Track] = []
    for line, observed in tracks:
        found: dict[int, Segment] = {}
        for camera, segment in observed.items():
            rows = pictures[camera % CAMERAS]
            true = np.array([(*segment.start_point(), *segment.end_point())])
            # a detector gives a line either direction
            both = np.concatenate([true, true[:, [2, 3, 0, 1]]])
            on_line = line_correspondences(both, rows, max_distance=2.0).any(axis=0)
            if on_line.any():
                lengths = np.hypot(rows[:, 2] - rows[:, 0], rows[:, 3] - rows[:, 1])
                best = rows[np.argmax(np.where(on_line, lengths, -1))]
                found[camera] = Segment.from_endpoints(*best)
        if len(found) == len(observed):
            ret.append((line, found))
    return ret


def table(rows: Sequence[tuple[str, str, Errors]], columns: tuple[str, str]) -> str:
    """Format the errors as a Markdown table."""
    out = [
        f"| {columns[0]} | {columns[1]} | Lines | Median error | 90th percentile | Median angle |",
        "|---|---|---:|---:|---:|---:|",
    ]
    out += [
        f"| {first} | {second} | {e.lines} | {e.median:.3f} % | {e.worst:.3f} % | {e.angle:.3f}° |"
        for first, second, e in rows
    ]
    return "\n".join(out)


def main(argv: Sequence[str] | None = None) -> int:
    """Print the tables of the report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=50, help="Draws of the noise.")
    args = parser.parse_args(argv)

    scene = build_church_scene()
    low, high = scene.bounding_box()
    middle = (low + high) / 2
    rig = CameraRig.orbital(
        CAMERAS,
        target=tuple(middle),
        radius=RADIUS,
        height=float(middle[1] + HEIGHT),
    )
    gt = SceneGroundTruth(scene, rig, occlusion=True)
    truth = gt.gt_lines_3d
    cameras = rig.cameras
    # an arc that passes the last camera goes on with the first
    stereo = le_geometry.MultiviewStereo_f64(cameras + cameras[:8])

    def arcs(steps: Sequence[int]) -> dict[int, list[int]]:
        return {start: [start + step for step in steps] for start in STARTS}

    tracks = true_tracks(gt)
    detected = detected_tracks(gt, tracks)

    print("## More views across 60 degrees\n")
    rows = [
        (
            f"{noise} px",
            str(count),
            errors_of(stereo, tracks, truth, arcs(steps), noise, args.trials),
        )
        for noise in NOISE
        for count, steps in VIEWS.items()
    ]
    print(table(rows, ("Noise", "Views")))

    print("\n## Two views at different angles\n")
    rows = [
        (
            "0.5 px",
            f"{angle}°",
            errors_of(stereo, tracks, truth, arcs(steps), 0.5, args.trials),
        )
        for angle, steps in PAIRS.items()
    ]
    print(table(rows, ("Noise", "Angle")))

    print("\n## Detected segments of rendered pictures\n")
    rows = [
        ("LsdCC", str(count), errors_of(stereo, detected, truth, arcs(steps), 0, 1))
        for count, steps in VIEWS.items()
    ]
    print(table(rows, ("Detector", "Views")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
