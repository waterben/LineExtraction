"""Tests for the stereo reconstruction pipeline."""

from __future__ import annotations

import ast
import sys
from dataclasses import fields
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from numpy.typing import NDArray

import le_geometry
from lsfm.reconstruction import (
    StereoConfig,
    _merge_colinear_3d,
    _closest_points,
    _cross_check,
    _neighbor_check,
    _ratio_test,
    reconstruct_lines_stereo,
)

WIDTH, HEIGHT, DISPARITY = 640, 480, 20


def _image(shift: int) -> NDArray[np.uint8]:
    """Draw parallelograms of different shapes, moved to the left by ``shift`` pixels."""
    img = np.full((HEIGHT, WIDTH), 30, dtype=np.uint8)
    y, x = np.mgrid[0:HEIGHT, 0:WIDTH]
    x = x + shift
    for left, top, width, height, slant, gray in (
        (60, 50, 120, 90, 0.25, 220),
        (260, 70, 90, 150, -0.35, 170),
        (430, 40, 140, 110, 0.5, 120),
        (90, 260, 170, 120, -0.2, 140),
        (350, 290, 100, 130, 0.4, 250),
    ):
        u = x - slant * (y - top)
        img[(u >= left) & (u < left + width) & (y >= top) & (y < top + height)] = gray
    return img


def _camera(tx: float) -> le_geometry.Camera_f64:
    return le_geometry.Camera_f64(
        focal_x=500.0,
        focal_y=500.0,
        offset_x=WIDTH / 2,
        offset_y=HEIGHT / 2,
        width=WIDTH,
        height=HEIGHT,
        tx=tx,
    )


def _matches(use_rotation_filter: bool) -> set[tuple[int, int]]:
    result = reconstruct_lines_stereo(
        _image(0),
        _image(DISPARITY),
        _camera(0.0),
        _camera(1.0),
        StereoConfig(use_rotation_filter=use_rotation_filter),
    )
    if result.matches is None:
        return set()
    return {(int(left), int(right)) for left, right in result.matches}


def test_rotation_filter_keeps_matches_of_unrotated_pair() -> None:
    """The images are only shifted, so the filter has next to nothing to reject."""
    unfiltered = _matches(use_rotation_filter=False)
    filtered = _matches(use_rotation_filter=True)

    assert len(unfiltered) >= 10
    assert filtered <= unfiltered
    assert len(filtered) >= 0.9 * len(unfiltered)


def test_a_match_names_its_line_after_a_line_without_a_partner() -> None:
    """A shape only the left image shows has lines the stereo filter pairs with none."""
    left = _image(0)
    left[5:30, 200:400] = 255

    result = reconstruct_lines_stereo(
        left, _image(DISPARITY), _camera(0.0), _camera(1.0)
    )

    assert result.matches is not None and len(result.matches) >= 8
    offsets = []
    for i, j in result.matches:
        first, second = result.segments_left[i], result.segments_right[j]
        dx, dy = np.subtract(first.center_point(), second.center_point())
        offsets.append(np.hypot(dx - DISPARITY, dy))
    # a middle may slide along its line, so most and not all are to the pixel
    assert np.mean(np.array(offsets) < 3) >= 0.8


def test_the_readme_gives_the_defaults_of_stereo_config() -> None:
    text = (Path(__file__).parents[1] / "README.md").read_text(encoding="utf-8")
    table = text.split("`StereoConfig` fields:\n\n")[1].split("\n\n")[0]
    listed = {}
    for row in table.splitlines()[2:]:
        name, default = (cell.strip().strip("`") for cell in row.split("|")[1:3])
        listed[name] = ast.literal_eval(default)

    assert listed == {f.name: f.default for f in fields(StereoConfig)}


def test_the_ratio_test_keeps_the_matches_that_stand_out() -> None:
    def match(query: int, train: int, distance: float) -> SimpleNamespace:
        return SimpleNamespace(query_idx=query, match_idx=train, distance=distance)

    # given in any order: the second best candidate of a line may come first
    candidates = [
        match(1, 5, 4.0),
        match(0, 2, 3.0),
        match(0, 1, 1.0),
        match(1, 4, 3.5),
        match(2, 6, 9.0),
        match(3, 7, float("nan")),
    ]

    kept = _ratio_test(candidates, 0.75)

    # line 0 stands out, line 1 does not, line 2 has no second candidate
    assert [(m.query_idx, m.match_idx) for m in kept] == [(0, 1), (2, 6)]
    assert len(_ratio_test(candidates, 1.0)) == 3


def test_the_cross_check_gives_a_right_line_to_its_closest_left_line() -> None:
    def match(query: int, train: int, distance: float) -> SimpleNamespace:
        return SimpleNamespace(query_idx=query, match_idx=train, distance=distance)

    # lines 0 and 1 both pick right line 4; line 2 is alone with right line 6
    best = [match(0, 4, 2.0), match(1, 4, 1.0), match(2, 6, 3.0)]
    candidates = [*best, match(0, 5, 2.5), match(3, 6, float("nan"))]

    kept = _cross_check(best, candidates)

    assert [(m.query_idx, m.match_idx) for m in kept] == [(1, 4), (2, 6)]


def test_no_right_line_is_in_two_matches() -> None:
    result = reconstruct_lines_stereo(
        _image(0),
        _image(DISPARITY),
        _camera(0.0),
        _camera(1.0),
        StereoConfig(ratio_threshold=1.0),
    )

    assert result.matches is not None and len(result.matches) >= 8
    assert len(set(result.matches[:, 1].tolist())) == len(result.matches)


def _seen(
    camera: le_geometry.Camera_f64, start: tuple, end: tuple
) -> tuple[le_geometry.LineSegment_f64, le_geometry.LineSegment3_f64]:
    """Give a 3D segment and the 2D segment the camera sees of it."""
    projector = le_geometry.CameraHom_f64(camera)
    segment = le_geometry.LineSegment_f64.from_endpoints(
        *projector.project_point(*start), *projector.project_point(*end)
    )
    return segment, le_geometry.LineSegment3_f64.from_endpoints(*start, *end)


# a camera at the origin, and one that is moved and turned
_POSES = [{}, {"tx": 1.0, "ty": -2.0, "tz": 0.5, "ry": 0.3, "rx": -0.2}]


@pytest.mark.parametrize("pose", _POSES, ids=["at the origin", "moved and turned"])
def test_the_neighbor_check_drops_a_line_off_the_depth_around_it(pose: dict) -> None:
    camera = le_geometry.Camera_f64(
        focal_x=500.0, focal_y=500.0, offset_x=320.0, offset_y=240.0, **pose
    )
    rotation = np.array(camera.rot_matrix())
    origin = np.array(camera.origin)

    def world(x: float, y: float, depth: float) -> tuple:
        return tuple((rotation @ np.array([x, y, depth]) + origin).tolist())

    # upright lines side by side on a wall at depth 10, one of them at depth 20
    depths = [10.0, 10.0, 20.0, 10.0, 10.0]
    found = [
        _seen(camera, world(z * k / 20, -z / 20, z), world(z * k / 20, z / 20, z))
        for k, z in enumerate(depths)
    ]
    segments, lines = map(list, zip(*found))

    kept = _neighbor_check(segments, lines, camera, count=2, tolerance=0.05)

    assert kept == [0, 1, 3, 4]
    # a tolerance that spans both depths keeps the line
    assert _neighbor_check(segments, lines, camera, count=2, tolerance=1.5) == [
        0,
        1,
        2,
        3,
        4,
    ]


def test_the_neighbor_check_keeps_both_sides_of_a_depth_edge() -> None:
    camera = _camera(0.0)
    depths = [10.0, 10.0, 30.0, 30.0]
    found = [
        _seen(camera, (z * k / 20, -z / 20, z), (z * k / 20, z / 20, z))
        for k, z in enumerate(depths)
    ]
    segments, lines = map(list, zip(*found))

    assert _neighbor_check(segments, lines, camera, count=2, tolerance=0.05) == [
        0,
        1,
        2,
        3,
    ]
    # one line has nothing to compare with; two that differ both go
    assert _neighbor_check(
        segments[:1], lines[:1], camera, count=4, tolerance=0.05
    ) == [0]
    assert (
        _neighbor_check(segments[1:3], lines[1:3], camera, count=4, tolerance=0.05)
        == []
    )


@pytest.mark.parametrize(
    ("depth", "expected"), [(10.0, [0, 1]), (20.0, [])], ids=["agrees", "differs"]
)
def test_the_neighbor_check_compares_depths_where_segments_come_closest(
    depth: float, expected: list[int]
) -> None:
    camera = _camera(0.0)

    def world(u: float, v: float, z: float) -> tuple:
        return ((u - WIDTH / 2) * z / 500.0, (v - HEIGHT / 2) * z / 500.0, z)

    # a line that recedes from depth 10 at its top to 20 at its bottom, and a
    # short one above its top: only where the two come closest are they at 10
    found = [
        _seen(camera, world(320, 100, 10.0), world(320, 400, 20.0)),
        _seen(camera, world(325, 60, depth), world(325, 95, depth)),
    ]
    segments, lines = map(list, zip(*found))

    kept = _neighbor_check(segments, lines, camera, count=1, tolerance=0.05)

    assert kept == expected


def test_closest_points_of_segments() -> None:
    segment = np.array([0.0, 0.0, 10.0, 0.0])
    others = np.array(
        [
            [5.0, -2.0, 5.0, 2.0],  # crosses
            [2.0, 3.0, 8.0, 3.0],  # runs beside
            [13.0, 4.0, 20.0, 4.0],  # beyond the end
        ]
    )

    distance, here, there = _closest_points(segment, others)

    np.testing.assert_allclose(distance, [0.0, 3.0, 5.0])
    np.testing.assert_allclose(here[[0, 2]], [[5.0, 0.0], [10.0, 0.0]])
    np.testing.assert_allclose(there[[0, 2]], [[5.0, 0.0], [13.0, 4.0]])
    np.testing.assert_allclose(np.linalg.norm(here - there, axis=1), distance)


def test_the_neighbor_check_names_the_matches_it_keeps() -> None:
    config = StereoConfig(neighbor_check=True, merge_enabled=False)

    result = reconstruct_lines_stereo(
        _image(0), _image(DISPARITY), _camera(0.0), _camera(1.0), config
    )
    plain = reconstruct_lines_stereo(
        _image(0),
        _image(DISPARITY),
        _camera(0.0),
        _camera(1.0),
        StereoConfig(merge_enabled=False),
    )

    assert len(result.kept) == result.n_lines_3d >= 8
    assert set(result.kept.tolist()) <= set(plain.kept.tolist())
    assert "neighbor_check" in result.timings


@pytest.mark.parametrize("values", [{"neighbor_count": 0}, {"neighbor_tolerance": 0.0}])
def test_the_neighbor_check_settings_are_checked(values: dict) -> None:
    with pytest.raises(ValueError, match="neighbor_"):
        StereoConfig(**values)


def test_a_merged_line_keeps_the_precision_of_its_parts() -> None:
    parts = [
        le_geometry.LineSegment3_f64.from_endpoints(0, 0, 5, 1, 0, 5),
        le_geometry.LineSegment3_f64.from_endpoints(2, 0, 5, 3, 0, 5),
    ]

    merged = _merge_colinear_3d(parts)

    assert len(merged) == 1
    assert isinstance(merged[0], le_geometry.LineSegment3_f64)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
