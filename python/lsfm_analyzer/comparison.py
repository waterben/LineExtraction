"""Several detectors compared on the image of one session.

Usage::

    from lsfm_analyzer import Candidate, Session, compare

    session = Session()
    session.load_image(image_file_bytes)
    session.load_ground_truth(csv_file_bytes)  # optional, for the scores
    for entry in compare(session, ["LsdCC", Candidate("LsdEL", preset="accurate")]):
        print(entry.candidate.detector, len(entry.lines), entry.seconds, entry.coverage)

The session itself is not changed: each candidate runs in a fork of it.
"""

from __future__ import annotations

import time
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass, field

import le_algorithm
import le_geometry
import numpy as np
from numpy.typing import NDArray

from lsfm_analyzer.session import (
    _MAX_PAIRS,
    _THRESHOLDS,
    AnalyzerError,
    Evaluation,
    Session,
)


@dataclass(frozen=True)
class Candidate:
    """A detector with the settings to run it with.

    It starts with the values the session holds for the detector, its defaults
    where the session never chose it. A preset is applied to them, and the
    values after it.

    :param detector: One of :attr:`~lsfm_analyzer.Session.detectors`.
    :param preset: ``"fast"``, ``"balanced"``, ``"accurate"`` or ``None``.
    :param values: Parameter values by name.
    """

    detector: str
    preset: str | None = None
    values: Mapping[str, object] = field(default_factory=dict)


@dataclass(frozen=True)
class Coverage:
    """How much of the length of lines and truth lines the other set covers.

    These are the scores of ``le_algorithm.CoverageMeasure``. They count length
    instead of whole lines, so a line found in pieces counts for what the pieces
    cover. They need ground truth that marks every line.

    :param precision: Share of the length of the lines that runs beside a truth
        line.
    :param recall: Share of the length of the truth lines that a line covers.
    :param f1: Harmonic mean of both.
    :param detected_length: Length of all lines in pixels.
    :param truth_length: Length of all truth lines in pixels.
    """

    precision: float
    recall: float
    f1: float
    detected_length: float
    truth_length: float


@dataclass(frozen=True, eq=False)
class ComparisonEntry:
    """What one candidate found.

    :param candidate: The candidate.
    :param parameters: The values the detector ran with, by name; empty where it
        could not be set up.
    :param lines: (n, 6) rows x1, y1, x2, y2, normal_x, normal_y; no rows after
        an error of the detector.
    :param length: Length of all lines in pixels.
    :param seconds: The shortest time a detection took.
    :param evaluation: The scores of :meth:`~lsfm_analyzer.Session.evaluate`,
        ``None`` without chosen ground truth or after an error.
    :param coverage: The scores by length, ``None`` like ``evaluation``.
    :param error: Why the detector or the scores failed, else ``None``.
    """

    candidate: Candidate
    parameters: Mapping[str, float | int | bool | str]
    lines: NDArray[np.float64]
    length: float
    seconds: float
    evaluation: Evaluation | None
    coverage: Coverage | None
    error: str | None


def _segments(rows: NDArray[np.float64]) -> list[le_geometry.LineSegment_f64]:
    """Turn rows that start with x1, y1, x2, y2 into the library's segments."""
    return [
        le_geometry.LineSegment_f64.from_endpoints(x1, y1, x2, y2)
        for x1, y1, x2, y2 in rows[:, :4].tolist()
    ]


def coverage(
    lines: NDArray[np.float64],
    truth: NDArray[np.float64],
    *,
    max_distance: float = 2.0,
    max_angle: float = 10.0,
) -> Coverage:
    """Score lines against truth lines by the length they share.

    :param lines: (n, 4) or (n, 6) rows that start with x1, y1, x2, y2.
    :param truth: Truth lines, rows of the same kind.
    :param max_distance: Largest distance of two lines that run beside each
        other, in pixels.
    :param max_angle: Largest angle between them in degrees, up to 90.
    :return: The scores; all 1 where both sets are empty.
    :raises AnalyzerError: If an argument is out of range, a row is not finite
        or the sets make more than 20,000,000 pairs.
    """
    if not 0 <= max_distance < np.inf or not 0 <= max_angle <= 90:
        raise AnalyzerError(
            "max_distance is 0 or more and max_angle from 0 to 90, not "
            f"{max_distance!r} and {max_angle!r}"
        )
    sets = []
    for name, rows in (("lines", lines), ("truth", truth)):
        array = np.asarray(rows, dtype=np.float64)
        if array.ndim != 2 or array.shape[1] not in (4, 6):
            raise AnalyzerError(f"{name} are rows of 4 or 6 values, not {array.shape}")
        if not np.isfinite(array[:, :4]).all():
            raise AnalyzerError(f"{name} hold a value that is not finite")
        sets.append(array)
    found, marked = sets
    if len(found) * len(marked) > _MAX_PAIRS:
        raise AnalyzerError(
            f"{len(marked)} truth lines and {len(found)} lines are more than "
            f"{_MAX_PAIRS} pairs"
        )
    measure = le_algorithm.CoverageMeasure(max_distance, max_angle)
    result = measure.evaluate(_segments(found), _segments(marked))
    return Coverage(
        precision=result.precision,
        recall=result.recall,
        f1=result.f1,
        detected_length=result.detected_length,
        truth_length=result.truth_length,
    )


def compare(
    session: Session,
    candidates: Iterable[str | Candidate] | None = None,
    *,
    repeats: int = 1,
    threshold: float = 5.0,
    max_distance: float = 2.0,
    max_angle: float = 10.0,
    progress: Callable[[int, int, ComparisonEntry], None] | None = None,
    cancelled: Callable[[], bool] | None = None,
) -> list[ComparisonEntry]:
    """Run several detectors on the prepared image of a session.

    :param session: The session with the image, and ground truth for the scores.
        It stays as it is.
    :param candidates: Detector names or :class:`Candidate` values, ``None`` for
        every detector of the session.
    :param repeats: How often each detector runs; the shortest time counts.
    :param threshold: Passed to :meth:`~lsfm_analyzer.Session.evaluate`.
    :param max_distance: Passed to :func:`coverage`.
    :param max_angle: Passed to :func:`coverage`.
    :param progress: Called after each candidate with the number done, the
        number of all and its entry.
    :param cancelled: Asked before each candidate; once it gives ``True``, the
        entries made so far are returned. ``threading.Event().is_set`` fits.
    :return: One entry per candidate that ran, in their order.
    :raises AnalyzerError: If no image is loaded, a candidate names no detector
        of the session or another argument is out of range.
    """
    chosen = [
        Candidate(entry) if isinstance(entry, str) else entry
        for entry in (session.detectors if candidates is None else candidates)
    ]
    for candidate in chosen:
        if candidate.detector not in session.detectors:
            raise AnalyzerError(f"unknown detector {candidate.detector!r}")
    count: object = repeats  # a caller without type checks may give anything
    if not isinstance(count, int) or count < 1:
        raise AnalyzerError(f"repeats is a whole number from 1, not {repeats!r}")
    low, high = _THRESHOLDS
    if not low <= threshold <= high:
        raise AnalyzerError(f"threshold is from {low:g} to {high:g}, not {threshold!r}")
    empty = np.empty((0, 4))
    coverage(empty, empty, max_distance=max_distance, max_angle=max_angle)
    session.prepared_image  # an image is needed, whatever the candidates
    truth = session.ground_truth

    entries: list[ComparisonEntry] = []
    for candidate in chosen:
        if cancelled is not None and cancelled():
            break
        entry = _run(
            session, candidate, truth, repeats, threshold, max_distance, max_angle
        )
        entries.append(entry)
        if progress is not None:
            progress(len(entries), len(chosen), entry)
    return entries


def _run(
    session: Session,
    candidate: Candidate,
    truth: NDArray[np.float64] | None,
    repeats: int,
    threshold: float,
    max_distance: float,
    max_angle: float,
) -> ComparisonEntry:
    """Run one candidate; a failure is part of its entry.

    :return: The entry.
    """
    parameters: dict[str, float | int | bool | str] = {}
    lines = np.empty((0, 6))
    seconds = 0.0
    evaluation = scores = None
    error = None
    try:
        fork = session.fork(candidate.detector)
        if candidate.preset is not None:
            fork.apply_preset(candidate.preset)
        if candidate.values:
            fork.set_parameters(candidate.values)
        parameters = {entry.name: entry.value for entry in fork.parameters()}
        times = []
        for _ in range(repeats):
            start = time.perf_counter()
            found = fork.detect()
            times.append(time.perf_counter() - start)
        lines, seconds = found, min(times)
        if truth is not None:
            evaluation = fork.evaluate(threshold)
            scores = coverage(
                lines, truth, max_distance=max_distance, max_angle=max_angle
            )
    except AnalyzerError as failure:
        error = str(failure)
    length = float(np.hypot(*(lines[:, 2:4] - lines[:, :2]).T).sum())
    return ComparisonEntry(
        candidate=candidate,
        parameters=parameters,
        lines=lines,
        length=length,
        seconds=seconds,
        evaluation=evaluation,
        coverage=scores,
        error=error,
    )
