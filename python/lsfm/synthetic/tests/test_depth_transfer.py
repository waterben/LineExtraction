"""Tests for lsfm.synthetic.depth_transfer — segments seen from another camera."""

from __future__ import annotations

import numpy as np
import pytest

from lsfm.synthetic import DepthView, transfer_segments

SIZE = (160, 120)
MATRIX = np.array([[100.0, 0.0, 79.5], [0.0, 100.0, 59.5], [0.0, 0.0, 1.0]])


def look(
    center: tuple[float, float, float] = (0.0, 0.0, 0.0),
    yaw: float = 0.0,
    card: bool = True,
) -> DepthView:
    """See a wall at z = 10 and, in front of it, a card at z = 5.

    The card covers x from -1 to 1 and y from -1.5 to 1.5.

    :param center: Where the camera stands.
    :param yaw: Its turn around the vertical axis in radians.
    :param card: Whether the card is there.
    """
    turn = np.array(
        [[np.cos(yaw), 0, -np.sin(yaw)], [0, 1, 0], [np.sin(yaw), 0, np.cos(yaw)]]
    )
    y, x = np.mgrid[0 : SIZE[1], 0 : SIZE[0]].astype(float)
    rays = np.stack([x, y, np.ones_like(x)], axis=-1) @ np.linalg.inv(MATRIX).T
    world = rays @ turn  # the inverse turn, for rows
    depth = (10 - center[2]) / world[..., 2]
    if card:
        near = (5 - center[2]) / world[..., 2]
        hit = np.array(center) + near[..., None] * world
        covered = (np.abs(hit[..., 0]) <= 1) & (np.abs(hit[..., 1]) <= 1.5)
        depth = np.where(covered, near, depth)
    return DepthView(depth, SIZE, MATRIX, turn, -turn @ np.array(center))


def project(view: DepthView, *points: tuple[float, float, float]) -> np.ndarray:
    """Project points into a view, one row of coordinates after the other."""
    pixels = (np.array(points) @ view.rotation.T + view.translation) @ view.matrix.T
    ret: np.ndarray = (pixels[:, :2] / pixels[:, 2:]).ravel()
    return ret


class TestTransferSegments:
    """Where segments lie in a second image."""

    def test_segment_on_a_wall_seen_at_an_angle(self) -> None:
        first = look(card=False)
        second = look((2.0, 0.5, 1.0), yaw=-0.2, card=False)
        line = ((-3.0, -2.0, 10.0), (2.0, 3.0, 10.0))
        moved = transfer_segments(project(first, *line)[None], first, second)
        assert moved.known.all()
        np.testing.assert_allclose(moved.ends[0], project(second, *line), atol=0.1)

    def test_outline_moves_with_the_nearer_surface(self) -> None:
        first, second = look(), look((1.0, 0.0, 0.0))
        edge = ((1.0, -1.2, 5.0), (1.0, 1.2, 5.0))
        # half a pixel to either side, the edge's pixels show card or wall
        for offset in (-0.5, 0.5):
            row = project(first, *edge) + [offset, 0, offset, 0]
            moved = transfer_segments(row[None], first, second)
            np.testing.assert_allclose(moved.ends[0], project(second, *edge), atol=0.7)

    def test_keeps_the_direction(self) -> None:
        view = look(card=False)
        rows = np.array([[20.0, 30.0, 90.0, 40.0], [90.0, 40.0, 20.0, 30.0]])
        moved = transfer_segments(rows, view, view)
        np.testing.assert_allclose(moved.ends, rows, atol=1e-6)

    def test_hidden_and_outside_segments_are_known_to_be_missing(self) -> None:
        first, second = look(card=False), look()
        hidden = project(first, (-0.5, -1.0, 10.0), (0.5, 1.0, 10.0))
        moved = transfer_segments(hidden[None], first, second)
        assert moved.known.tolist() == [True]
        assert moved.ends.shape == (0, 4)

        away = look((30.0, 0.0, 0.0), card=False)
        moved = transfer_segments(hidden[None], first, away)
        assert moved.known.tolist() == [True]
        assert moved.ends.shape == (0, 4)

    def test_gives_the_visible_part(self) -> None:
        first, second = look(card=False), look()
        # the card covers x from -2 to 2 on the wall behind it
        line = ((-6.0, 0.0, 10.0), (0.0, 0.0, 10.0))
        moved = transfer_segments(project(first, *line)[None], first, second)
        shown = project(second, line[0], (-2.0, 0.0, 10.0))
        np.testing.assert_allclose(moved.ends[0], shown, atol=2.5)

    def test_missing_depth_makes_a_segment_unknown(self) -> None:
        view = look(card=False)
        row = np.array([[20.0, 30.0, 90.0, 40.0]])
        empty = DepthView(
            np.full_like(view.depth, np.nan),
            SIZE,
            MATRIX,
            view.rotation,
            view.translation,
        )
        for first, second in ((empty, view), (view, empty)):
            moved = transfer_segments(row, first, second)
            assert moved.known.tolist() == [False]
            assert moved.ends.shape == (0, 4)

    def test_outline_against_nothing_keeps_its_depth(self) -> None:
        first, second = look(), look((1.0, 0.0, 0.0))
        # no depth behind the card, as behind a roof in front of the sky
        views = [
            DepthView(
                np.where(v.depth > 5.5, np.nan, v.depth),
                SIZE,
                MATRIX,
                v.rotation,
                v.translation,
            )
            for v in (first, second)
        ]
        edge = ((1.0, -1.2, 5.0), (1.0, 1.2, 5.0))
        moved = transfer_segments(project(first, *edge)[None], *views)
        assert moved.known.all()
        np.testing.assert_allclose(moved.ends[0], project(second, *edge), atol=0.7)

    def test_surface_missing_in_the_second_image_is_unknown(self) -> None:
        # the first image has a card that the second one looks through
        first, second = look(), look(card=False)
        row = project(first, (-0.5, -1.0, 5.0), (0.5, 1.0, 5.0))
        moved = transfer_segments(row[None], first, second)
        assert moved.known.tolist() == [False]

    def test_bent_projection_is_unknown(self) -> None:
        view = look(card=False)
        depth = view.depth * (1 + 0.02 * (np.arange(SIZE[0]) // 10 % 2))
        bumpy = DepthView(depth, SIZE, MATRIX, view.rotation, view.translation)
        second = look((0.0, 6.0, 0.0), card=False)
        row = np.array([[40.0, 100.0, 120.0, 100.0]])
        # the bumps of 2 % move the points by up to 1.2 pixels
        for depths, known in ((view, True), (bumpy, False)):
            moved = transfer_segments(row, depths, second, max_bend=0.5)
            assert moved.known.tolist() == [known]

    def test_depth_of_fewer_pixels(self) -> None:
        # seen at an angle, the wall's depth changes by 0.7 % a pixel
        first = look(yaw=0.6, card=False)
        second = look((3.0, 0.0, 0.0), yaw=0.6, card=False)
        coarse = [
            DepthView(
                v.depth.reshape(SIZE[1] // 4, 4, SIZE[0] // 4, 4).mean(axis=(1, 3)),
                SIZE,
                MATRIX,
                v.rotation,
                v.translation,
            )
            for v in (first, second)
        ]
        line = ((4.0, -2.0, 10.0), (9.0, 3.0, 10.0))
        moved = transfer_segments(project(first, *line)[None], *coarse)
        np.testing.assert_allclose(moved.ends[0], project(second, *line), atol=0.3)

    def test_result_finds_the_corresponding_segment(self) -> None:
        first, second = look(), look((1.0, 0.0, 0.0))
        edge = ((1.0, -1.2, 5.0), (1.0, 1.2, 5.0))
        behind = ((3.0, -2.0, 10.0), (3.0, 2.0, 10.0))
        rows = [
            np.array([project(v, *edge), project(v, *behind)]) for v in (first, second)
        ]
        moved = transfer_segments(rows[0], first, second)
        same = moved.correspondences(rows[1])
        np.testing.assert_array_equal(same, np.eye(2, dtype=bool))

    def test_what_hides_the_middle_does_not_correspond(self) -> None:
        first, second = look(card=False), look()
        # the card covers x from -2 to 2 on the wall behind it
        lines = [
            project(first, (0.0, 1.0, 10.0), (0.0, 2.0, 10.0)),
            project(first, (-6.0, 0.0, 10.0), (6.0, 0.0, 10.0)),
        ]
        moved = transfer_segments(np.array(lines), first, second)
        assert moved.source.tolist() == [1, 1]
        assert moved.known.all()
        shown = [
            project(second, (a, 0.0, 10.0), (b, 0.0, 10.0))
            for a, b in ((-6.0, -2.0), (2.0, 6.0))
        ]
        np.testing.assert_allclose(moved.ends, shown, atol=2.5)
        texture = project(second, (-0.8, 0.0, 5.0), (0.8, 0.0, 5.0))
        same = moved.correspondences(np.array([shown[0], texture, shown[1]]))
        assert same.tolist() == [[False] * 3, [True, False, True]]

    def test_degenerate_rows(self) -> None:
        view = look(card=False)
        rows = np.array([[5.0, 5.0, 5.0, 5.0], [np.nan, 1.0, 2.0, 3.0]])
        moved = transfer_segments(rows, view, view)
        assert not moved.known.any()
        assert moved.ends.shape == (0, 4)
        assert transfer_segments(np.empty((0, 4)), view, view).ends.shape == (0, 4)
        with pytest.raises(ValueError, match="shape"):
            transfer_segments(np.zeros(4), view, view)


if __name__ == "__main__":
    import sys

    # Propagate pytest's exit status: py_test runs this file as a script and
    # passes only when the script exits 0.
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
