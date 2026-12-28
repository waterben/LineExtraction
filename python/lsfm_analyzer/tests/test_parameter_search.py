"""Tests of the parameter search against ground truth."""

from __future__ import annotations

import sys
import threading

import numpy as np
import pytest
from numpy.typing import NDArray

import le_lsd
from lsfm_analyzer import (
    DETECTORS,
    AnalyzerError,
    Range,
    Session,
    search_parameters,
    search_space,
)

#: The four sides of the square of :func:`square`, between its pixels.
TRUTH = np.array(
    [
        (29.5, 24.5, 89.5, 24.5),
        (89.5, 24.5, 89.5, 74.5),
        (89.5, 74.5, 29.5, 74.5),
        (29.5, 74.5, 29.5, 24.5),
    ]
)

#: A search with one setting that finds the sides and one that finds none.
MIN_PIXELS = {"edge_min_pixels": Range(10, 1000, 990)}


def square(level: int = 200) -> NDArray[np.uint8]:
    """A bright square on a dark ground."""
    image = np.full((100, 120), 30, np.uint8)
    image[25:75, 30:90] = level
    return image


def session_with_truth() -> Session:
    session = Session("LsdCC")
    session.load_image(square())
    text = "".join(f"{x1},{y1},{x2},{y2}\n" for x1, y1, x2, y2 in TRUTH.tolist())
    session.load_ground_truth(text)
    return session


def test_the_best_configuration_comes_first() -> None:
    session = session_with_truth()

    found = search_parameters(session, MIN_PIXELS, strategy="grid")

    assert found.detector == "LsdCC"
    assert found.total == 2 and found.failed == 0 and not found.cancelled
    assert [trial.values for trial in found.trials] == [
        {"edge_min_pixels": 10},
        {"edge_min_pixels": 1000},
    ]
    assert found.best is not None
    assert found.best.recall == pytest.approx(1.0)
    assert found.best.lines >= 4
    assert found.trials[1].score == 0 and found.trials[1].lines == 0


def test_the_session_values_are_the_baseline() -> None:
    session = session_with_truth()
    session.set_parameters({"edge_min_pixels": 1000})

    found = search_parameters(session, MIN_PIXELS, strategy="grid")

    assert found.baseline is not None and found.best is not None
    assert found.baseline.values == {"edge_min_pixels": 1000}
    assert found.baseline.score == 0
    assert found.best.score > found.baseline.score
    assert found.total == 2 and len(found.trials) == 2


def test_the_session_changes_only_on_apply() -> None:
    session = session_with_truth()
    session.set_parameters({"edge_min_pixels": 500})
    before = session.parameters()
    session.set_detector("LsdEL")

    found = search_parameters(session, MIN_PIXELS, detector="LsdCC", strategy="grid")

    assert session.detector == "LsdEL"
    found.apply(session)
    assert session.detector == "LsdCC"
    assert session.parameters() != before
    assert session.detect().shape[0] >= 4


def test_values_outside_of_the_space_are_those_of_the_session() -> None:
    session = session_with_truth()
    session.set_parameters({"edge_min_pixels": 1000})

    found = search_parameters(
        session, {"split_error_distance": Range(1, 2, 1)}, strategy="grid"
    )

    assert [trial.lines for trial in found.trials] == [0, 0]


def test_a_random_search_repeats_with_its_seed() -> None:
    session = session_with_truth()

    first = search_parameters(session, samples=12, seed=7)
    again = search_parameters(session, samples=12, seed=7)

    assert first.total == 12 and len(first.trials) == 12
    assert first.trials == again.trials
    scores = [trial.score for trial in first.trials]
    assert scores == sorted(scores, reverse=True)
    assert set(first.trials[0].values) == set(search_space("LsdCC"))


def test_coverage_is_the_other_measure() -> None:
    session = session_with_truth()

    found = search_parameters(session, MIN_PIXELS, strategy="grid", measure="coverage")

    assert found.best is not None and found.best.recall > 0.8


def test_several_images_give_the_mean_of_their_scores() -> None:
    session = session_with_truth()
    plain = np.full((100, 120), 30, np.uint8)

    found = search_parameters(
        session,
        {"edge_min_pixels": Range(10, 10)},
        strategy="grid",
        images=[(square(), TRUTH), (plain, TRUTH)],
    )

    assert found.best is not None and found.best.recall == pytest.approx(0.5)


def test_progress_is_reported_after_each_configuration() -> None:
    seen: list[tuple[int, int, float]] = []

    found = search_parameters(
        session_with_truth(),
        MIN_PIXELS,
        strategy="grid",
        progress=lambda done, total, best: seen.append((done, total, best)),
    )

    assert found.best is not None
    assert [(done, total) for done, total, _ in seen] == [(1, 2), (2, 2)]
    assert seen[-1][2] == pytest.approx(found.best.score)


def test_a_search_cancelled_between_configurations_keeps_them() -> None:
    stop = threading.Event()

    found = search_parameters(
        session_with_truth(),
        samples=50,
        progress=lambda done, total, best: stop.set() if done == 3 else None,
        cancelled=stop.is_set,
    )

    assert found.cancelled and found.total == 50 and len(found.trials) == 3
    assert found.baseline is not None


def test_a_configuration_cancelled_halfway_is_left_out() -> None:
    session = session_with_truth()
    asked = []

    def cancelled() -> bool:
        asked.append(1)
        # after the baseline's two images, then before each configuration and
        # its two images: in the second image of the second configuration
        return len(asked) > 7

    found = search_parameters(
        session,
        MIN_PIXELS,
        strategy="grid",
        images=[(square(), TRUTH), (square(120), TRUTH)],
        cancelled=cancelled,
    )

    assert found.cancelled
    assert [trial.values for trial in found.trials] == [{"edge_min_pixels": 10}]
    assert found.trials[0].recall == pytest.approx(1.0)


def test_cancelling_keeps_every_finished_configuration_of_equal_values() -> None:
    session = session_with_truth()
    done: list[int] = []
    asked: list[int] = []

    def cancelled() -> bool:
        if len(done) == 3:  # inside the fourth, which has the values of all
            asked.append(1)
        return len(asked) > 2

    found = search_parameters(
        session,
        {"edge_min_pixels": Range(10, 10)},
        samples=20,
        images=[(square(), TRUTH), (square(120), TRUTH)],
        progress=lambda count, total, best: done.append(count),
        cancelled=cancelled,
    )

    assert found.cancelled and len(found.trials) == 3


def test_every_refused_configuration_is_counted() -> None:
    found = search_parameters(
        session_with_truth(), {"edge_min_pixels": Range(-3, 3)}, samples=40
    )

    assert found.failed > 7  # more than the refused values there are
    assert len(found.trials) + found.failed == found.total == 40
    assert not found.cancelled


def test_the_reported_best_is_that_of_a_configuration_in_the_result() -> None:
    seen: list[float] = []
    color = np.stack([square()] * 3, axis=-1)

    found = search_parameters(
        Session("LsdEL RCMG"),
        {"edge_min_pixels": Range(10, 10)},
        samples=3,
        images=[(color, TRUTH), (square(), TRUTH)],
        progress=lambda count, total, best: seen.append(best),
    )

    assert found.best is None and found.failed == 3
    assert seen == [0.0, 0.0, 0.0]


def test_a_grid_reaches_the_upper_end_of_a_range() -> None:
    found = search_parameters(
        session_with_truth(),
        {"split_error_distance": Range(0.1, 0.3, 0.1)},
        strategy="grid",
    )

    tried = sorted(trial.values["split_error_distance"] for trial in found.trials)
    assert tried == pytest.approx([0.1, 0.2, 0.3])


def test_a_refused_configuration_is_counted_and_left_out() -> None:
    session = session_with_truth()

    found = search_parameters(
        session, {"edge_min_pixels": Range(-10, 10, 20)}, strategy="grid"
    )

    assert found.failed == 1 and len(found.trials) == 1
    assert found.error is not None and "edge_min_pixels" in found.error


def test_an_added_detector_needs_its_own_space() -> None:
    session = session_with_truth()
    session.add_detector("Mine", le_lsd.LsdCC_f64)

    with pytest.raises(AnalyzerError, match="no default search space"):
        search_parameters(session, detector="Mine")
    found = search_parameters(session, MIN_PIXELS, detector="Mine", strategy="grid")

    assert found.detector == "Mine" and len(found.trials) == 2


@pytest.mark.parametrize("detector", DETECTORS)
def test_the_default_spaces_fit_their_detectors(detector: str) -> None:
    session = Session(detector)
    try:
        space = search_space(detector)
    except AnalyzerError:
        assert detector in ("LsdED", "LsdES", "LsdHough")
        return

    assert set(space) <= {parameter.name for parameter in session.parameters()}


@pytest.mark.parametrize(
    ("space", "keywords"),
    [
        ({"no_such": Range(0, 1)}, {}),
        ({}, {}),
        ({"edge_min_pixels": Range(5, 1)}, {}),
        ({"edge_min_pixels": Range(1.5, 5)}, {}),
        ({"nms_th_low": Range(0, float("inf"))}, {}),
        ({"nms_th_low": Range(0, 1, 0)}, {}),
        (MIN_PIXELS, {"strategy": "best"}),
        (MIN_PIXELS, {"metric": "sap"}),
        (MIN_PIXELS, {"measure": "pixels"}),
        (MIN_PIXELS, {"samples": 0}),
        (MIN_PIXELS, {"threshold": 0.0}),
        (MIN_PIXELS, {"images": []}),
        (MIN_PIXELS, {"images": [(np.zeros((8, 8), np.uint8), np.zeros((0, 4)))]}),
        ({"nms_th_low": Range(0, 1, 1e-6)}, {"strategy": "grid"}),
        ({"nms_th_low": Range(0, 1, 1e-320)}, {"strategy": "grid"}),
        ({"nms_th_low": Range(-1e308, 1e308, 1.0)}, {}),
        ({"nms_th_low": Range("0", 1)}, {}),  # type: ignore[arg-type]
        (MIN_PIXELS, {"samples": 2.5}),
        (MIN_PIXELS, {"seed": -1}),
        (MIN_PIXELS, {"images": [(np.zeros((8, 8), np.uint8), [[0, 0, 1, 1], [0]])]}),
    ],
)
def test_bad_arguments_are_refused(
    space: dict[str, Range], keywords: dict[str, object]
) -> None:
    with pytest.raises(AnalyzerError):
        search_parameters(session_with_truth(), space, **keywords)  # type: ignore[arg-type]


def test_a_search_cancelled_at_once_has_nothing() -> None:
    found = search_parameters(session_with_truth(), MIN_PIXELS, cancelled=lambda: True)

    assert found.cancelled and found.best is None and found.baseline is None
    with pytest.raises(AnalyzerError, match="no configuration"):
        found.apply(session_with_truth())


def test_a_search_needs_ground_truth() -> None:
    session = Session()
    session.load_image(square())

    with pytest.raises(AnalyzerError, match="ground truth"):
        search_parameters(session)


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


def test_the_session_is_free_while_a_search_runs() -> None:
    session = session_with_truth()
    free: list[bool] = []

    search_parameters(
        session,
        MIN_PIXELS,
        strategy="grid",
        progress=lambda done, total, best: free.append(lock_is_free(session)),
    )

    assert free == [True, True]


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
