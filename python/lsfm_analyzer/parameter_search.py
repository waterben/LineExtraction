"""Search the parameters of a detector against ground truth.

Usage::

    from lsfm_analyzer import Session, search_parameters

    session = Session("LsdCC")
    session.load_image(image_file_bytes)
    session.load_ground_truth(csv_file_bytes)
    found = search_parameters(session, samples=200)
    print(found.best.score, found.best.values)
    found.apply(session)

``le_algorithm.ParamOptimizer`` runs the search. The session is not changed
until :meth:`SearchOutcome.apply` is called.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
from pathlib import Path

import le_algorithm
import le_geometry
import numpy as np
from numpy.typing import NDArray

from lsfm_analyzer.session import (
    _MAX_PAIRS,
    _THRESHOLDS,
    AnalyzerError,
    Session,
)

#: The file of the default search spaces, which the preset optimizer reads too:
#: the copy an installed package holds, else the repository's.
_SPACES_FILE = Path(__file__).with_name("presets") / "lsd_search_spaces.json"
if not _SPACES_FILE.is_file():
    _SPACES_FILE = (
        Path(__file__).parents[2] / "resources/presets/lsd_search_spaces.json"
    )

_METRICS = {
    "f1": le_algorithm.OptimMetric.F1,
    "precision": le_algorithm.OptimMetric.PRECISION,
    "recall": le_algorithm.OptimMetric.RECALL,
}
_MEASURES = {
    "endpoints": le_algorithm.OptimMeasure.ENDPOINTS,
    "coverage": le_algorithm.OptimMeasure.COVERAGE,
}
_STRATEGIES = ("random", "grid")

#: The most configurations one search evaluates.
_MAX_CONFIGS = 100_000
#: The one parameter of the space that runs the session's own values.
_BASELINE = "baseline"

_Value = float | int | bool
_Image = NDArray[np.generic] | bytes
#: A parameter as ``le_algorithm`` hands it over: its name and its value.
_Parameters = dict[str, object]
_Key = tuple[tuple[str, object], ...]


@dataclass(frozen=True)
class Range:
    """The values of one parameter a search tries.

    The parameter's type says how the range is read: a whole number takes whole
    ends and a whole step, a switch ignores all three and tries both values.

    :param low: Smallest value.
    :param high: Largest value.
    :param step: Distance of the values of a grid search; a random search
        ignores it. ``None`` is 1 for a whole number and a tenth of the range
        otherwise.
    """

    low: float = 0.0
    high: float = 1.0
    step: float | None = None


@dataclass(frozen=True)
class Trial:
    """One configuration and what it scored.

    :param values: The values of the searched parameters.
    :param score: The value of the chosen metric.
    :param precision: Mean over the images.
    :param recall: Mean over the images.
    :param f1: Mean over the images.
    :param lines: Mean number of lines per image.
    """

    values: Mapping[str, float | int | bool]
    score: float
    precision: float
    recall: float
    f1: float
    lines: float


@dataclass(frozen=True)
class SearchOutcome:
    """The result of a parameter search.

    :param detector: The detector searched.
    :param baseline: What the session's own values score, to tell whether the
        search found something better; ``None`` where they fail or were not
        run on every image.
    :param trials: The configurations that ran on every image, the best first.
    :param total: How many configurations the search had to try.
    :param failed: How many of them the detector or the measure refused.
    :param cancelled: Whether the search was cancelled before its end.
    :param error: Why the first refused configuration was, or ``None``.
    """

    detector: str
    baseline: Trial | None
    trials: tuple[Trial, ...]
    total: int
    failed: int
    cancelled: bool
    error: str | None

    @property
    def best(self) -> Trial | None:
        """The configuration with the highest score, ``None`` without one."""
        return self.trials[0] if self.trials else None

    def apply(self, session: Session) -> None:
        """Choose the detector in a session and set the best values.

        :param session: The session to change.
        :raises AnalyzerError: If there is no best configuration, or the session
            refuses it.
        """
        if self.best is None:
            raise AnalyzerError("the search found no configuration")
        session.set_detector(self.detector)
        session.set_parameters(self.best.values)


def search_space(detector: str) -> dict[str, Range]:
    """Give the default search space of a detector.

    :param detector: The detector's name.
    :return: A range per searched parameter, a new dict to change at will.
    :raises AnalyzerError: If there is none for the detector.
    """
    spaces = json.loads(_SPACES_FILE.read_text(encoding="utf-8"))
    if detector not in spaces:
        raise AnalyzerError(f"{detector} has no default search space: give one")
    return {
        name: Range(low, high, step) for name, _, low, high, step in spaces[detector]
    }


def _param_range(name: str, kind: str, given: Range) -> le_algorithm.ParamRange:
    """Check a range against a parameter's type and make the library's one.

    :param name: The parameter's name.
    :param kind: The parameter's type.
    :param given: The range.
    :return: The library's range.
    :raises AnalyzerError: If the parameter cannot be searched or the range does
        not fit it.
    """
    if kind == "bool":
        return le_algorithm.ParamRange.make_bool(name)
    if kind not in ("int", "float"):
        raise AnalyzerError(f"{name} holds text, which cannot be searched")
    step = given.step
    if step is None:
        step = 1 if kind == "int" else (given.high - given.low) / 10 or 1.0
    numbers = (given.low, given.high, step)
    if not all(math.isfinite(number) for number in numbers):
        raise AnalyzerError(f"the range of {name} is not finite")
    if given.low > given.high or step <= 0:
        raise AnalyzerError(
            f"the range of {name} goes from low to high in steps above 0, not "
            f"from {given.low:g} to {given.high:g} in steps of {step:g}"
        )
    if kind == "float":
        return le_algorithm.ParamRange(name, given.low, given.high, step)
    if any(n != int(n) or not -(2**31) <= n < 2**31 for n in numbers):
        raise AnalyzerError(f"the range of {name} takes whole numbers of 32 bit")
    return le_algorithm.ParamRange.make_int(
        name, int(given.low), int(given.high), int(step)
    )


def _grid_size(kind: str, made: le_algorithm.ParamRange) -> int:
    """Count the values a grid search takes from a range, as the library does."""
    if kind == "bool":
        return 2
    return math.floor((made.max_val - made.min_val) / made.step) + 1


def _truth_rows(truth: object) -> NDArray[np.float64]:
    """Check the truth lines of one image.

    :return: Rows x1, y1, x2, y2.
    :raises AnalyzerError: If they are no such rows, or there is none.
    """
    rows = np.asarray(truth, dtype=np.float64)
    if rows.ndim != 2 or rows.shape[1] != 4 or len(rows) == 0:
        raise AnalyzerError(f"truth lines are rows x1, y1, x2, y2, not {rows.shape}")
    if not np.isfinite(rows).all():
        raise AnalyzerError("a truth line holds a value that is not finite")
    return rows


def _segments(rows: NDArray[np.float64]) -> list[le_geometry.LineSegment_f64]:
    """Turn rows that start with x1, y1, x2, y2 into the library's segments."""
    return [
        le_geometry.LineSegment_f64.from_endpoints(x1, y1, x2, y2)
        for x1, y1, x2, y2 in rows[:, :4].tolist()
    ]


def _values(params: Sequence[_Parameters]) -> dict[str, _Value]:
    """Turn a configuration of ``le_algorithm`` into values by name."""
    return {str(p["name"]): p["value"] for p in params}  # type: ignore[misc]


def _key(values: Mapping[str, _Value]) -> _Key:
    """Give what tells configurations apart."""
    return tuple(sorted(values.items()))


def search_parameters(
    session: Session,
    space: Mapping[str, Range] | None = None,
    *,
    detector: str | None = None,
    images: Sequence[tuple[_Image, NDArray[np.float64]]] | None = None,
    strategy: str = "random",
    samples: int = 100,
    seed: int = 42,
    metric: str = "f1",
    measure: str = "endpoints",
    threshold: float = 5.0,
    progress: Callable[[int, int, float], None] | None = None,
    cancelled: Callable[[], bool] | None = None,
) -> SearchOutcome:
    """Try values of a detector's parameters and score them against ground truth.

    The session's values run first, as the baseline of the result. Parameters outside of the space keep the values the session holds for the
    detector. A configuration the detector refuses is counted and left out.

    :param session: The session with the detectors and their values. Without
        ``images`` it also gives the image and its chosen ground truth.
    :param space: The ranges by parameter name, ``None`` for
        :func:`search_space` of the detector.
    :param detector: The detector to search, ``None`` for the chosen one.
    :param images: Pairs of an image and its truth lines to search on instead of
        the session's, the scores being the means over them. An image is what
        :meth:`~lsfm_analyzer.Session.load_image` takes and is preprocessed as
        the session's is; its truth lines are rows x1, y1, x2, y2 in pixels of
        the prepared image.
    :param strategy: ``"random"`` for ``samples`` random configurations,
        ``"grid"`` for every combination of the ranges' steps.
    :param samples: Number of random configurations, up to 100,000.
    :param seed: Seed of the random search, 0 for a new one each time.
    :param metric: ``"f1"``, ``"precision"`` or ``"recall"``.
    :param measure: ``"endpoints"`` pairs whole lines by their end points, as
        :meth:`~lsfm_analyzer.Session.evaluate` does; ``"coverage"`` compares
        lengths and needs ground truth that marks every line.
    :param threshold: Largest mean distance of the end points of a pair in
        pixels, for ``"endpoints"``.
    :param progress: Called after each configuration with the number done, the
        number of all and the best score so far.
    :param cancelled: Asked before each detection; once it gives ``True``, the
        search ends and gives what it has. ``threading.Event().is_set`` fits.
    :return: The configurations tried.
    :raises AnalyzerError: If there is no image or ground truth, an argument is
        out of range, the space does not fit the detector or a grid has more
        than 100,000 configurations.
    """
    name = session.detector if detector is None else detector
    for label, value, offered in (
        ("strategy", strategy, _STRATEGIES),
        ("metric", metric, tuple(_METRICS)),
        ("measure", measure, tuple(_MEASURES)),
    ):
        if value not in offered:
            raise AnalyzerError(
                f"{label} is one of {', '.join(offered)}, not {value!r}"
            )
    low, high = _THRESHOLDS
    if not low <= threshold <= high:
        raise AnalyzerError(f"threshold is from {low:g} to {high:g}, not {threshold!r}")
    if not 0 <= seed < 2**32:
        raise AnalyzerError(f"seed is from 0 to 2^32 - 1, not {seed!r}")
    if strategy == "random" and not 1 <= samples <= _MAX_CONFIGS:
        raise AnalyzerError(f"samples is from 1 to {_MAX_CONFIGS}, not {samples!r}")

    forks: list[Session] = []
    truths: list[NDArray[np.float64]] = []
    if images is None:
        chosen = session.ground_truth
        if chosen is None:
            raise AnalyzerError("there is no chosen ground truth to search against")
        forks.append(session.fork(name))
        forks[0].prepared_image  # an image is needed
        truths.append(_truth_rows(chosen))
    else:
        if not images:
            raise AnalyzerError("images holds no pair of an image and truth lines")
        for image, truth in images:
            fork = session.fork(name)
            fork.load_image(image)
            forks.append(fork)
            truths.append(_truth_rows(truth))

    kinds = {entry.name: entry.type for entry in forks[0].parameters()}
    given = search_space(name) if space is None else space
    if not given:
        raise AnalyzerError("the search space is empty")
    ranges = []
    size = 1
    for key, wanted in given.items():
        if key not in kinds:
            raise AnalyzerError(f"{name} has no parameter {key!r}")
        ranges.append(_param_range(key, kinds[key], wanted))
        size *= _grid_size(kinds[key], ranges[-1])
    if strategy == "grid":
        if size > _MAX_CONFIGS:
            raise AnalyzerError(
                f"the grid has {size} configurations, more than {_MAX_CONFIGS}: "
                "search fewer values or at random"
            )
        explorer: le_algorithm.SearchStrategy = le_algorithm.GridSearchStrategy()
    else:
        explorer = le_algorithm.RandomSearchStrategy(samples, seed)

    # configurations to leave out of the result: refused or not run to the end
    failed: set[_Key] = set()
    interrupted: set[_Key] = set()
    errors: list[str] = []

    def stopped() -> bool:
        return cancelled is not None and cancelled()

    def detect(
        src: NDArray[np.int32], params: list[_Parameters]
    ) -> list[le_geometry.LineSegment_f64]:
        # the optimizer only hands an image on, so each one is its index
        index = int(src[0, 0])
        values = _values(params)
        key = _key(values)
        if interrupted or stopped():
            interrupted.add(key)
            return []
        fork = forks[index]
        try:
            if _BASELINE not in values:
                fork.set_parameters(values)
            lines = fork.detect()
            if len(lines) * len(truths[index]) > _MAX_PAIRS:
                raise AnalyzerError(
                    f"{len(lines)} lines are too many to measure against "
                    f"{len(truths[index])} truth lines"
                )
        except AnalyzerError as error:
            failed.add(key)
            errors.append(str(error))
            return []
        return _segments(lines)

    def report(step: int, total: int, best: float) -> bool:
        if interrupted:
            return False
        if progress is not None:
            progress(step, total, best)
        return not stopped()

    optimizer = le_algorithm.ParamOptimizer(_METRICS[metric], threshold)
    optimizer.measure = _MEASURES[measure]
    entries = [
        le_algorithm.GroundTruthLoader.make_entry(str(i), _segments(truth))
        for i, truth in enumerate(truths)
    ]
    indices = [(str(i), np.full((1, 1), i, np.int32)) for i in range(len(forks))]

    def trials_of(result: le_algorithm.SearchResult) -> list[Trial]:
        trials = []
        for entry in result.all_results:
            values = _values(entry.params)
            if _key(values) in failed or _key(values) in interrupted:
                continue
            trials.append(
                Trial(
                    values=values,
                    score=entry.score,
                    precision=entry.accuracy.precision,
                    recall=entry.accuracy.recall,
                    f1=entry.accuracy.f1,
                    lines=entry.mean_detections,
                )
            )
        return trials

    # before the search changes the values of the forks
    own = trials_of(
        optimizer.optimize(
            le_algorithm.GridSearchStrategy(),
            [le_algorithm.ParamRange.make_int(_BASELINE, 0, 0, 1)],
            indices,
            entries,
            detect,
        )
    )
    baseline = None
    if own:
        current = {p.name: p.value for p in forks[0].parameters()}
        # text cannot be searched, so no value of a searched parameter is one
        searched = {key: current[key] for key in given}
        baseline = replace(own[0], values=searched)  # type: ignore[arg-type]
    failed.clear()
    errors.clear()

    result = optimizer.optimize(
        explorer, ranges, indices, entries, detect, progress=report
    )
    trials = trials_of(result)
    total = result.total_configs
    return SearchOutcome(
        detector=name,
        baseline=baseline,
        trials=tuple(trials),
        total=total,
        failed=len(failed),
        cancelled=bool(interrupted) or len(result.all_results) < total,
        error=errors[0] if errors else None,
    )
