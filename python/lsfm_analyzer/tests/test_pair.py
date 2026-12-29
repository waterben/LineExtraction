"""Tests of the pair of two pictures: matching and 3D lines."""

from __future__ import annotations

import sys
from typing import Any

import le_geometry
import numpy as np
import pytest
from numpy.typing import NDArray

import lsfm_analyzer.pair as pair_module
from lsfm_analyzer import (
    MATCHERS,
    AnalyzerError,
    Calibration,
    LineMatches,
    Pair,
    PairChange,
)

WIDTH, HEIGHT, DISPARITY = 640, 480, 20
FOCAL = 500.0
#: The depth of everything in :func:`picture`, seen with a baseline of 1.
DEPTH = FOCAL / DISPARITY


def picture(shift: int) -> NDArray[np.uint8]:
    """Draw parallelograms of different shapes, moved to the left by ``shift`` pixels."""
    image = np.full((HEIGHT, WIDTH), 30, np.uint8)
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
        image[(u >= left) & (u < left + width) & (y >= top) & (y < top + height)] = gray
    return image


def calibration(**changes: float) -> Calibration:
    values: dict[str, float] = {
        "focal": FOCAL,
        "cx": WIDTH / 2,
        "cy": HEIGHT / 2,
        "baseline": 1.0,
    }
    values.update(changes)
    return Calibration.rectified(**values)


def detected_pair() -> Pair:
    pair = Pair("LsdCC")
    pair.left.load_image(picture(0))
    pair.right.load_image(picture(DISPARITY))
    pair.detect()
    return pair


def matches_of(pair: Pair) -> LineMatches | None:
    """Read the matches anew; a type checker keeps what an attribute last held."""
    return pair.matches


def middles(lines: NDArray[np.float64]) -> NDArray[np.float64]:
    return np.asarray((lines[:, :2] + lines[:, 2:4]) / 2)


def shifts(pair: Pair) -> NDArray[np.float64]:
    """How far each match's right line lies from where the left one has to be."""
    found = pair.matches
    assert found is not None
    left, right = pair.left.lines, pair.right.lines
    assert left is not None and right is not None
    offset = middles(left[found.pairs[:, 0]]) - middles(right[found.pairs[:, 1]])
    return np.asarray(np.linalg.norm(offset - [DISPARITY, 0], axis=1))


@pytest.mark.parametrize("matcher", MATCHERS)
def test_a_matcher_pairs_lines_with_their_moved_copies(matcher: str) -> None:
    pair = detected_pair()

    found = pair.match(matcher)

    assert found.matcher == matcher
    assert len(found.pairs) >= 8
    assert len(found.distances) == len(found.pairs)
    assert np.all(np.diff(found.distances) >= 0)
    for column in (0, 1):
        assert len(set(found.pairs[:, column])) == len(found.pairs)
    # a middle may slide along its line, so most and not all are to the pixel
    assert np.mean(shifts(pair) < 3) >= 0.8


@pytest.mark.parametrize(
    ("matcher", "settings", "message"),
    [
        ("sift", {}, "unknown matcher"),
        ("lbd", {"neighbors": 2}, "has no value"),
        ("lbd", {"ratio": 2}, "ratio"),
        ("pairwise", {"neighbors": 2.5}, "neighbors"),
    ],
)
def test_a_matcher_or_value_it_does_not_know_is_refused(
    matcher: str, settings: dict[str, Any], message: str
) -> None:
    pair = detected_pair()

    with pytest.raises(AnalyzerError, match=message):
        pair.match(matcher, **settings)


def test_stereo_matching_needs_one_preprocessing_scale() -> None:
    pair = detected_pair()
    pair.right.set_preprocessing(scale=2)
    pair.right.detect()

    with pytest.raises(AnalyzerError, match="same preprocessing scale"):
        pair.match("stereo")

    # the others compare no rows, and equal scales are fine
    pair.match("lbd")
    pair.left.set_preprocessing(scale=2)
    pair.left.detect()
    assert len(pair.match("stereo").pairs) >= 8


def test_every_matcher_lists_its_values() -> None:
    listed = Pair().matchers()

    assert [info.name for info in listed] == list(MATCHERS)
    for info in listed:
        assert info.description
        assert "min_length" in [value.name for value in info.parameters]


def test_matching_needs_lines_on_both_sides() -> None:
    pair = Pair()
    with pytest.raises(AnalyzerError, match="left picture has no lines"):
        pair.match()
    pair.left.load_image(picture(0))
    pair.left.detect()
    with pytest.raises(AnalyzerError, match="right picture has no lines"):
        pair.match()


def test_detect_names_the_side_that_fails() -> None:
    pair = Pair()
    pair.left.load_image(picture(0))

    with pytest.raises(AnalyzerError, match="right picture: "):
        pair.detect()


def test_a_length_no_line_reaches_matches_nothing() -> None:
    pair = detected_pair()

    assert len(pair.match(min_length=10_000).pairs) == 0


def test_the_lines_of_a_rectified_pair_come_out_at_their_depth() -> None:
    pair = detected_pair()
    pair.set_matches(pair.match().pairs[shifts(pair) < 3])
    pair.set_calibration(calibration())

    result = pair.reconstruct()

    assert len(result.segments) >= 6
    np.testing.assert_allclose(result.segments[:, [2, 5]], DEPTH, rtol=0.05)
    matches, left = pair.matches, pair.left.lines
    assert matches is not None and left is not None
    # a line's points are on the rays of the left camera through the line
    first = left[matches.pairs[result.matches[0], 0]]
    seen = result.segments[0].reshape(2, 3)
    projected = seen[:, :2] / seen[:, 2:] * FOCAL + [WIDTH / 2, HEIGHT / 2]
    direction = (first[2:4] - first[:2]) / np.linalg.norm(first[2:4] - first[:2])
    normal = np.array([-direction[1], direction[0]])
    assert np.abs((projected - first[:2]) @ normal).max() < 1.0


def test_cameras_that_are_turned_and_have_tall_pixels_find_a_known_line() -> None:
    cameras = [
        le_geometry.Camera_f64(500, 650, 320, 240, 640, 480),
        le_geometry.Camera_f64(
            520, 600, 300, 250, 640, 480, 1.5, 0.2, 0.3, 0.02, -0.15, 0.05
        ),
    ]
    truth = np.array([[-1.0, -0.8, 9.0], [0.7, 1.1, 11.0]])
    pair = detected_pair()
    for session, camera in zip((pair.left, pair.right), cameras):
        seen = (truth - np.array(camera.origin)) @ np.array(camera.rot_matrix())
        pixels = seen[:, :2] / seen[:, 2:] * camera.focal + camera.offset
        session.set_line(0, *pixels.ravel())
    pair.set_matches([(0, 0)])
    pair.set_calibration(Calibration(cameras[0], cameras[1]))

    result = pair.reconstruct()

    np.testing.assert_allclose(result.segments, [truth.ravel()], atol=1e-6)


def test_level_lines_have_a_depth_when_one_camera_is_below_the_other() -> None:
    upper = calibration().left
    lower = le_geometry.Camera_f64(
        FOCAL, FOCAL, WIDTH / 2, HEIGHT / 2, WIDTH, HEIGHT, 0, 1.0, 0
    )
    pair = detected_pair()
    # the line from (-1, 0.5, 10) to (1, 0.5, 10)
    pair.left.set_line(0, 270, 265, 370, 265)
    pair.right.set_line(0, 270, 215, 370, 215)
    pair.set_matches([(0, 0)])
    pair.set_calibration(Calibration(upper, lower))

    result = pair.reconstruct()

    assert result.skipped == {}
    ends = result.segments[0].reshape(2, 3)
    np.testing.assert_allclose(sorted(ends[:, 0]), [-1, 1], atol=1e-6)
    np.testing.assert_allclose(ends[:, 1:], [[0.5, 10]] * 2, atol=1e-6)


def test_lines_along_a_row_have_no_depth() -> None:
    pair = detected_pair()
    matches = pair.match()
    pair.set_calibration(calibration())

    result = pair.reconstruct()

    left = pair.left.lines
    assert left is not None
    level = {
        row
        for row, line in enumerate(matches.pairs[:, 0])
        if abs(left[line, 3] - left[line, 1]) < 1
    }
    assert level
    assert all(result.skipped[row] == "epipolar" for row in level)
    assert set(result.matches).isdisjoint(result.skipped)
    assert len(result.matches) + len(result.skipped) == len(matches.pairs)


def test_a_match_of_the_wrong_lines_can_lie_behind_the_cameras() -> None:
    pair = detected_pair()
    pair.set_matches(pair.match().pairs[shifts(pair) < 3])
    # the pictures the other way round: the shift then points away
    pair.set_calibration(calibration(cx=WIDTH / 2, cx_right=WIDTH / 2 - 40))

    result = pair.reconstruct()

    assert len(result.segments) == 0
    assert "behind" in result.skipped.values()


def test_a_session_that_scales_its_picture_gives_the_same_lines() -> None:
    pair = Pair("LsdCC")
    for session, shift in ((pair.left, 0), (pair.right, DISPARITY)):
        session.load_image(picture(shift))
        session.set_preprocessing(scale=2.0)
    pair.detect()
    found = pair.match()
    left, right = pair.left.lines, pair.right.lines
    assert left is not None and right is not None
    offset = middles(left[found.pairs[:, 0]]) - middles(right[found.pairs[:, 1]])
    keep = np.linalg.norm(offset - [2 * DISPARITY, 0], axis=1) < 6
    pair.set_matches(found.pairs[keep])
    pair.set_calibration(calibration(width=WIDTH, height=HEIGHT))

    result = pair.reconstruct()

    assert len(result.segments) >= 6
    np.testing.assert_allclose(result.segments[:, [2, 5]], DEPTH, rtol=0.05)


def test_reconstruct_needs_matches_and_fitting_cameras() -> None:
    pair = detected_pair()
    with pytest.raises(AnalyzerError, match="no matches"):
        pair.reconstruct()
    pair.match()
    with pytest.raises(AnalyzerError, match="no calibration"):
        pair.reconstruct()
    pair.set_calibration(calibration(width=800, height=HEIGHT))
    with pytest.raises(AnalyzerError, match="pictures of 800 x 480, the left"):
        pair.reconstruct()
    pair.set_calibration(calibration())
    with pytest.raises(AnalyzerError, match="min_angle"):
        pair.reconstruct(min_angle=60)


def test_a_camera_moved_afterwards_does_not_reach_the_pair() -> None:
    pair = detected_pair()
    pair.set_matches(pair.match().pairs[shifts(pair) < 3])
    given = calibration()
    pair.set_calibration(given)
    before = pair.reconstruct()

    given.right.origin = (2.0, 0.0, 0.0)
    held = pair.calibration
    assert held is not None
    held.right.origin = (3.0, 0.0, 0.0)

    assert pair.calibration is not None
    assert pair.calibration.right.origin[0] == 1.0
    kept = pair.lines3d
    assert kept is not None
    np.testing.assert_array_equal(kept.segments, before.segments)

    pair.set_calibration(given)

    assert pair.lines3d is None
    after = pair.reconstruct()
    np.testing.assert_allclose(after.segments[:, 2], 2 * DEPTH, rtol=0.05)


def test_the_stereo_matcher_refuses_cameras_that_are_not_rectified() -> None:
    pair = detected_pair()
    rectified = calibration()
    turned = le_geometry.Camera_f64(
        FOCAL, FOCAL, WIDTH / 2, HEIGHT / 2, 0, 0, 1.0, 0, 0, 0, 0.1, 0
    )
    other = Calibration(rectified.left, turned)
    assert rectified.is_rectified
    assert not other.is_rectified
    pair.set_calibration(other)

    with pytest.raises(AnalyzerError, match="rectified"):
        pair.match("stereo")


def test_matches_can_be_edited_by_hand() -> None:
    pair = detected_pair()
    pair.set_matches([(0, 0), (1, 1)])

    pair.add_match(1, 2)
    found = pair.matches
    assert found is not None
    assert found.pairs.tolist() == [[0, 0], [1, 2]]
    assert found.matcher == "manual"
    assert np.isnan(found.distances).all()

    pair.remove_match(0)
    assert pair.matches is not None
    assert pair.matches.pairs.tolist() == [[1, 2]]
    with pytest.raises(AnalyzerError, match="in no match"):
        pair.remove_match(0)
    pair.set_matches([])
    assert pair.matches is not None
    assert len(pair.matches.pairs) == 0


@pytest.mark.parametrize(
    "pairs",
    [[(0, 10_000)], [(-1, 0)], [(0, 0), (0, 1)], [(0, 0), (1, 0)], [(0.5, 1)], [0, 1]],
)
def test_matches_that_do_not_fit_the_lines_are_refused(pairs: list[Any]) -> None:
    pair = detected_pair()

    with pytest.raises(AnalyzerError):
        pair.set_matches(pairs)
    assert pair.matches is None


def test_a_moved_line_keeps_the_matches_and_other_lines_drop_them() -> None:
    pair = detected_pair()
    pair.match()
    pair.set_calibration(calibration())
    pair.reconstruct()
    changes: list[PairChange] = []
    unsubscribe = pair.subscribe(changes.append)

    pair.left.move_line(0, shift=1.0)

    assert pair.matches is not None
    assert pair.lines3d is None
    assert changes[-1].parts == {"left", "lines3d"}

    # the same lines again keep the matches: they name the same rows
    pair.right.detect()
    assert pair.matches is not None

    pair.right.load_image(picture(0))

    assert matches_of(pair) is None
    assert changes[-1].parts == {"right", "matches"}
    assert changes[-1].revision == pair.revision
    unsubscribe()
    unsubscribe()
    seen = len(changes)
    pair.detect()
    assert len(changes) == seen


def test_a_listener_that_fails_does_not_fail_the_call() -> None:
    pair = detected_pair()

    def broken(change: PairChange) -> None:
        raise RuntimeError("view")

    pair.subscribe(broken)

    assert len(pair.match().pairs) > 0


def test_lines_that_change_while_matching_are_not_stored(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    pair = detected_pair()
    inner = pair_module._match

    def interrupted(*args: Any) -> Any:
        result = inner(*args)
        pair.left.move_line(0, shift=1.0)
        return result

    monkeypatch.setattr(pair_module, "_match", interrupted)

    with pytest.raises(AnalyzerError, match="changed while matching"):
        pair.match()
    assert pair.matches is None


def test_the_matches_and_3d_lines_can_be_written_out() -> None:
    pair = detected_pair()
    for export in (pair.matches_csv, pair.lines3d_csv, pair.lines3d_obj):
        with pytest.raises(AnalyzerError):
            export()
    matches = pair.match()
    pair.set_calibration(calibration())
    result = pair.reconstruct()

    written = pair.matches_csv().splitlines()
    assert written[0].startswith("left,right,distance,left_x1,")
    assert len(written) == len(matches.pairs) + 1
    table = pair.lines3d_csv().splitlines()
    assert table[0] == "left,right,x1,y1,z1,x2,y2,z2"
    assert len(table) == len(result.segments) + 1
    obj = pair.lines3d_obj().splitlines()
    assert len(obj) == 3 * len(result.segments)
    assert obj[2] == "l 1 2"


def test_what_is_handed_out_is_a_copy() -> None:
    pair = detected_pair()
    pair.match().pairs[:] = -1
    found = pair.matches
    assert found is not None
    assert found.pairs.min() >= 0


def test_a_middlebury_calibration_is_read() -> None:
    text = (
        "cam0=[1000 0 300; 0 1000 200; 0 0 1]\n"
        "cam1=[1000 0 330; 0 1000 200; 0 0 1]\n"
        "doffs=30\nbaseline=160\nwidth=640\nheight=480\n"
    )

    read = Calibration.middlebury(text.encode())

    assert read.is_rectified
    assert tuple(read.left.offset) == (300.0, 200.0)
    assert tuple(read.right.offset) == (330.0, 200.0)
    assert read.right.origin[0] == 160.0
    assert (read.width, read.height) == (640, 480)


@pytest.mark.parametrize("data", [b"\xff\xfe", "nothing here", "cam0=[1 2]\n"])
def test_a_file_that_is_no_calibration_is_refused(data: bytes | str) -> None:
    with pytest.raises(AnalyzerError, match="calib.txt"):
        Calibration.middlebury(data)


def test_unusable_calibrations_are_refused() -> None:
    camera = calibration().left
    with pytest.raises(AnalyzerError, match="one place"):
        Calibration(camera, camera)
    with pytest.raises(AnalyzerError, match="baseline"):
        calibration(baseline=0)
    with pytest.raises(AnalyzerError, match="focal"):
        calibration(focal=0)
    with pytest.raises(AnalyzerError, match="Camera_f64"):
        Calibration(camera, object())  # type: ignore[arg-type]
    with pytest.raises(AnalyzerError, match="Calibration"):
        Pair().set_calibration(object())  # type: ignore[arg-type]


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))
