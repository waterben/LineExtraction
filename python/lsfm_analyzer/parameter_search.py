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
    _finite,
    _inside,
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
#: The one parameter of the space that makes the optimizer score once.
_ONCE = "once"

_Value = float | int | bool
_Image = NDArray[np.generic] | bytes
#: A parameter as ``le_algorithm`` hands it over: its name and its value.
_Parameters = dict[str, object]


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
        with session.lock:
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
    label = f"the range of {name}"
    low, high = _finite(label, given.low), _finite(label, given.high)
    # an infinite width has no values to draw from
    width = _finite(label, high - low)
    default = 1.0 if kind == "int" else width / 10 or 1.0
    step = default if given.step is None else _finite(label, given.step)
    if width < 0 or step <= 0:
        raise AnalyzerError(
            f"{label} goes from low to high in steps above 0, not from {low:g} "
            f"to {high:g} in steps of {step:g}"
        )
    if kind == "float":
        return le_algorithm.ParamRange(name, low, high, step)
    if any(n != int(n) or not -(2**31) <= n < 2**31 for n in (low, high, step)):
        raise AnalyzerError(f"{label} takes whole numbers of 32 bit")
    return le_algorithm.ParamRange.make_int(name, int(low), int(high), int(step))


def _grid(
    ranges: list[le_algorithm.ParamRange], kinds: list[str]
) -> list[list[_Parameters]]:
    """Make every configuration of a grid search, within the bound.

    :raises AnalyzerError: If there are more than 100,000.
    """
    size = 1.0
    for made, kind in zip(ranges, kinds, strict=True):
        if kind == "bool":
            size *= 2
            continue
        # rounding must not lose the upper end, as 0.3 in steps of 0.1 from 0.1
        if kind == "float":
            made.max_val += made.step * 1e-9
        steps = (made.max_val - made.min_val) / made.step
        size *= math.floor(steps) + 1 if steps < _MAX_CONFIGS else steps
    if size > _MAX_CONFIGS:
        raise AnalyzerError(
            f"the grid has more than {_MAX_CONFIGS} configurations: search fewer "
            "values or at random"
        )
    return le_algorithm.GridSearchStrategy().generate(ranges)


def _truth_rows(truth: object) -> NDArray[np.float64]:
    """Check the truth lines of one image.

    :return: Rows x1, y1, x2, y2.
    :raises AnalyzerError: If they are no such rows, or there is none.
    """
    try:
        rows = np.asarray(truth, dtype=np.float64)
    except (TypeError, ValueError) as error:  # ragged rows, or no numbers
        raise AnalyzerError(f"truth lines are rows of numbers: {error}") from error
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
    _, run = _prepare(
        session,
        space,
        detector=detector,
        images=images,
        strategy=strategy,
        samples=samples,
        seed=seed,
        metric=metric,
        measure=measure,
        threshold=threshold,
    )
    return run(progress, cancelled)


#: What runs a prepared search, given ``progress`` and ``cancelled`` of
#: :func:`search_parameters`.
_Run = Callable[
    [Callable[[int, int, float], None] | None, Callable[[], bool] | None],
    SearchOutcome,
]


def _prepare(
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
) -> tuple[int, _Run]:
    """Check a search and fork the session for it, without running it.

    A front end runs the search in a thread of its own: what this reads of the
    session is read when the request arrives, and a faulty one is refused then.
    The parameters are those of :func:`search_parameters`.

    :return: The number of configurations, and what tries them; it may be
        called once.
    :raises AnalyzerError: As :func:`search_parameters`.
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
    if not low <= _finite("threshold", threshold) <= high:
        raise AnalyzerError(f"threshold is from {low:g} to {high:g}, not {threshold!r}")
    if not _inside(seed, 2**32):
        raise AnalyzerError(f"seed is from 0 to 2^32 - 1, not {seed!r}")
    if not _inside(samples, _MAX_CONFIGS + 1) or samples < 1:
        raise AnalyzerError(f"samples is from 1 to {_MAX_CONFIGS}, not {samples!r}")

    forks: list[Session] = []
    truths: list[NDArray[np.float64]] = []
    with session.lock:  # one state of the session, and free while the search runs
        base = session.fork(name)
        chosen = session.ground_truth
    if images is None:
        if chosen is None:
            raise AnalyzerError("there is no chosen ground truth to search against")
        forks.append(base)
        forks[0].prepared_image  # an image is needed
        truths.append(_truth_rows(chosen))
    else:
        if not images:
            raise AnalyzerError("images holds no pair of an image and truth lines")
        for image, truth in images:
            fork = base.fork()
            fork.load_image(image)
            forks.append(fork)
            truths.append(_truth_rows(truth))

    kinds = {entry.name: entry.type for entry in forks[0].parameters()}
    given = search_space(name) if space is None else space
    if not given:
        raise AnalyzerError("the search space is empty")
    ranges = []
    for key, wanted in given.items():
        if key not in kinds:
            raise AnalyzerError(f"{name} has no parameter {key!r}")
        ranges.append(_param_range(key, kinds[key], wanted))
    if strategy == "grid":
        configs = _grid(ranges, [kinds[key] for key in given])
    else:
        configs = le_algorithm.RandomSearchStrategy(samples, seed).generate(ranges)

    optimizer = le_algorithm.ParamOptimizer(_METRICS[metric], threshold)
    optimizer.measure = _MEASURES[measure]
    entries = [
        le_algorithm.GroundTruthLoader.make_entry(str(i), _segments(truth))
        for i, truth in enumerate(truths)
    ]
    indices = [(str(i), np.full((1, 1), i, np.int32)) for i in range(len(forks))]

    def run(
        progress: Callable[[int, int, float], None] | None,
        cancelled: Callable[[], bool] | None,
    ) -> SearchOutcome:
        stop = False

        def stopped() -> bool:
            nonlocal stop
            stop = stop or (cancelled is not None and cancelled())
            return stop

        def score(values: Mapping[str, _Value]) -> tuple[Trial | None, str | None]:
            """Run one configuration on every image, the library scoring it.

            :return: The trial, ``None`` if it was cancelled or refused, and the
                reason of a refusal.
            """
            refused: list[str] = []

            def detect(
                src: NDArray[np.int32], _: list[_Parameters]
            ) -> list[le_geometry.LineSegment_f64]:
                # the optimizer only hands an image on, so each one is its index
                index = int(src[0, 0])
                if refused or stopped():
                    return []
                fork = forks[index]
                try:
                    fork.set_parameters(values)
                    lines = fork.detect()
                    if len(lines) * len(truths[index]) > _MAX_PAIRS:
                        raise AnalyzerError(
                            f"{len(lines)} lines are too many to measure against "
                            f"{len(truths[index])} truth lines"
                        )
                except AnalyzerError as error:
                    refused.append(str(error))
                    return []
                return _segments(lines)

            # one configuration at a time, so that each result is known by its own
            once = [le_algorithm.ParamRange.make_int(_ONCE, 0, 0, 1)]
            entry = optimizer.optimize(
                le_algorithm.GridSearchStrategy(), once, indices, entries, detect
            ).all_results[0]
            if stop or refused:
                return None, None if stop else refused[0]
            trial = Trial(
                values=dict(values),
                score=entry.score,
                precision=entry.accuracy.precision,
                recall=entry.accuracy.recall,
                f1=entry.accuracy.f1,
                lines=entry.mean_detections,
            )
            return trial, None

        # before the search changes the values of the forks
        baseline, _ = score({})
        if baseline is not None:
            # text cannot be searched, so no value of a searched parameter is one
            current = {p.name: p.value for p in forks[0].parameters()}
            searched = {key: current[key] for key in given}
            baseline = replace(baseline, values=searched)  # type: ignore[arg-type]

        trials: list[Trial] = []
        failed = 0
        first_error = None
        best = 0.0
        for done, config in enumerate(configs, start=1):
            if stopped():
                break
            trial, error = score(_values(config))
            if trial is not None:
                trials.append(trial)
                best = max(best, trial.score)
            elif error is not None:
                failed += 1
                first_error = first_error or error
            else:  # cancelled on the way
                break
            if progress is not None:
                progress(done, len(configs), best)

        trials.sort(key=lambda trial: trial.score, reverse=True)
        return SearchOutcome(
            detector=name,
            baseline=baseline,
            trials=tuple(trials),
            total=len(configs),
            failed=failed,
            cancelled=len(trials) + failed < len(configs),
            error=first_error,
        )

    return len(configs), run
