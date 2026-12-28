"""Tests of the comparison of detectors on one image."""

from __future__ import annotations

import sys
import threading

import numpy as np
import pytest
from numpy.typing import NDArray

from lsfm_analyzer import (
    AnalyzerError,
    Candidate,
    ComparisonEntry,
    Session,
    compare,
    coverage,
)


def square() -> NDArray[np.uint8]:
    """A bright square on a dark ground."""
    image = np.full((100, 120), 30, np.uint8)
    image[25:75, 30:90] = 200
    return image


#: The four sides of the square, between its pixels.
SIDES = [
    (29.5, 24.5, 89.5, 24.5),
    (89.5, 24.5, 89.5, 74.5),
    (89.5, 74.5, 29.5, 74.5),
    (29.5, 74.5, 29.5, 24.5),
]


def truth_file() -> str:
    return "".join(f"{x1},{y1},{x2},{y2}\n" for x1, y1, x2, y2 in SIDES)


def session_with_truth() -> Session:
    session = Session("LsdCC")
    session.load_image(square())
    session.load_ground_truth(truth_file())
    return session


def test_coverage_counts_the_shared_length() -> None:
    truth = np.array([[0.0, 0.0, 100.0, 0.0]])
    half = np.array([[0.0, 1.0, 50.0, 1.0]])

    scores = coverage(half, truth)

    assert scores.precision == pytest.approx(1.0)
    assert scores.recall == pytest.approx(0.5)
    assert scores.f1 == pytest.approx(2 / 3)
    assert scores.detected_length == pytest.approx(50.0)
    assert scores.truth_length == pytest.approx(100.0)


def test_coverage_of_a_far_line_is_nothing() -> None:
    truth = np.array([[0.0, 0.0, 100.0, 0.0]])

    scores = coverage(np.array([[0.0, 5.0, 100.0, 5.0]]), truth)

    assert (scores.precision, scores.recall, scores.f1) == (0.0, 0.0, 0.0)
    assert coverage(np.array([[0.0, 5.0, 100.0, 5.0]]), truth, max_distance=6).f1 == 1.0


@pytest.mark.parametrize(
    ("lines", "keywords"),
    [
        (np.zeros((2, 3)), {}),
        (np.array([[0.0, np.nan, 1.0, 1.0]]), {}),
        (np.zeros((1, 4)), {"max_distance": -1}),
        (np.zeros((1, 4)), {"max_angle": 91}),
        ([[0, 0, 1, 1], [0]], {}),
    ],
)
def test_coverage_refuses_bad_arguments(
    lines: NDArray[np.float64], keywords: dict[str, float]
) -> None:
    with pytest.raises(AnalyzerError):
        coverage(lines, np.zeros((1, 4)), **keywords)


def test_detectors_are_compared_with_scores_and_times() -> None:
    session = session_with_truth()

    entries = compare(session, ["LsdCC", "LsdEL"], repeats=2)

    assert [entry.candidate.detector for entry in entries] == ["LsdCC", "LsdEL"]
    for entry in entries:
        assert entry.error is None
        assert len(entry.lines) >= 4
        assert entry.length > 200
        assert entry.seconds > 0
        assert entry.evaluation is not None and entry.evaluation.truth_count == 4
        assert entry.coverage is not None and entry.coverage.recall > 0.8
        assert "nms_th_low" in entry.parameters


def test_the_session_stays_as_it_was() -> None:
    session = session_with_truth()
    session.detect()
    session.move_line(0, shift=1.0)
    before = session.lines
    values = session.parameters()

    compare(session, ["LsdEL", Candidate("LsdCC", preset="accurate")])

    assert session.detector == "LsdCC"
    np.testing.assert_array_equal(session.lines, before)
    assert session.steps == ["Move line 0"]
    assert session.parameters() == values


def test_a_candidate_starts_with_the_values_of_the_session() -> None:
    session = session_with_truth()
    session.set_parameters({"edge_min_pixels": 17})
    session.set_detector("LsdEL")

    plain, changed = compare(
        session, ["LsdCC", Candidate("LsdCC", values={"edge_min_pixels": 23})]
    )

    assert plain.parameters["edge_min_pixels"] == 17
    assert changed.parameters["edge_min_pixels"] == 23


def test_every_detector_runs_on_the_same_noisy_image() -> None:
    session = Session()
    session.set_preprocessing(noise=20)
    session.load_image(square())

    first, second = compare(session, ["LsdCC", "LsdCC"])

    np.testing.assert_array_equal(first.lines, second.lines)
    np.testing.assert_array_equal(first.lines, session.detect())


def test_without_ground_truth_there_are_no_scores() -> None:
    session = Session()
    session.load_image(square())

    (entry,) = compare(session, ["LsdCC"])

    assert entry.evaluation is None and entry.coverage is None and entry.error is None


def test_a_detector_that_fails_is_part_of_the_result() -> None:
    session = session_with_truth()

    color, missing, good = compare(
        session,
        ["LsdEL RCMG", Candidate("LsdED", preset="fast"), "LsdCC"],
    )

    assert color.error is not None and "color" in color.error
    assert missing.error is not None
    assert color.lines.shape == (0, 6) and color.length == 0
    assert good.error is None and len(good.lines) >= 4


def test_every_detector_of_the_session_is_the_default() -> None:
    session = session_with_truth()

    entries = compare(session)

    assert [entry.candidate.detector for entry in entries] == session.detectors


def test_progress_is_reported_and_a_comparison_is_cancelled() -> None:
    session = session_with_truth()
    stop = threading.Event()
    seen: list[tuple[int, int, str]] = []

    def progress(done: int, total: int, entry: ComparisonEntry) -> None:
        seen.append((done, total, entry.candidate.detector))
        stop.set()

    entries = compare(
        session, ["LsdCC", "LsdEL"], progress=progress, cancelled=stop.is_set
    )

    assert seen == [(1, 2, "LsdCC")]
    assert len(entries) == 1


def test_the_session_may_change_during_a_comparison() -> None:
    session = session_with_truth()

    def progress(done: int, total: int, entry: ComparisonEntry) -> None:
        session.load_image(np.zeros((40, 40), np.uint8))
        session.clear_ground_truth()
        session.set_parameters({"edge_min_pixels": 500})

    first, second = compare(session, ["LsdCC", "LsdCC"], progress=progress)

    np.testing.assert_array_equal(first.lines, second.lines)
    assert first.parameters == second.parameters
    assert second.evaluation is not None and second.coverage == first.coverage


def test_repeated_runs_end_on_request() -> None:
    asked: list[int] = []

    def cancelled() -> bool:
        asked.append(1)
        return len(asked) > 3

    entries = compare(
        session_with_truth(), ["LsdCC", "LsdEL"], repeats=50, cancelled=cancelled
    )

    assert len(entries) == 1 and len(entries[0].lines) >= 4
    assert len(asked) == 4


@pytest.mark.parametrize(
    "keywords",
    [
        {"candidates": ["NoSuchDetector"]},
        {"repeats": 0},
        {"repeats": 101},
        {"threshold": 100.0},
        {"max_distance": -1.0},
    ],
)
def test_bad_arguments_are_refused_before_a_detection(
    keywords: dict[str, object],
) -> None:
    with pytest.raises(AnalyzerError):
        compare(session_with_truth(), **keywords)  # type: ignore[arg-type]


def test_a_comparison_needs_an_image() -> None:
    with pytest.raises(AnalyzerError, match="no image"):
        compare(Session(), ["LsdCC"])


def lock_is_free(session: Session) -> bool:
    """Whether another thread gets the session's lock, as a live view does."""
    taken: list[bool] = []

    def take() -> None:
        taken.append(session.lock.acquire(timeout=5))
        if taken[0]:
            session.lock.release()

    thread = threading.Thread(target=take)
    thread.start()
    thread.join()
    return taken[0]


def test_the_session_is_free_while_candidates_run() -> None:
    session = session_with_truth()
    free: list[bool] = []

    def cancelled() -> bool:
        free.append(lock_is_free(session))
        return False

    compare(session, ["LsdCC"], cancelled=cancelled)

    assert free and all(free)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
