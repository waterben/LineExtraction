"""Requests to a session as a header and binary buffers, for any host.

A request and its answer are both a header and a list of buffers. The header is
a dict that JSON can write. A buffer is a bytes-like object; an array in it lies
in C order, its numbers little-endian, and the header describes it. The
package's README lists the operations and their fields.

A handler that also has a :class:`~lsfm_analyzer.Pair` takes a ``side``,
``"left"`` or ``"right"``, in every operation on one picture, and the
operations on both pictures, such as ``match`` and ``reconstruct``.

Usage::

    from lsfm_analyzer import Pair, RequestHandler, Session

    handler = RequestHandler(Session())
    handler.handle({"op": "load_image"}, [image_file_bytes])
    header, buffers = handler.handle({"op": "detect", "layers": ["mag"]})
    # header["arrays"][i] describes buffers[i]: name, dtype and shape

    pair = Pair()
    handler = RequestHandler(pair.left, pair)
    handler.handle({"op": "load_image", "side": "right"}, [image_file_bytes])
    header, buffers = handler.handle({"op": "matches"})
"""

from __future__ import annotations

import itertools
import logging
import math
import threading
from collections import deque
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import asdict, dataclass, field
from typing import Any

import numpy as np
from numpy.typing import NDArray

from lsfm_analyzer import examples
from lsfm_analyzer.comparison import Candidate, ComparisonEntry
from lsfm_analyzer.export import comparison_latex
from lsfm_analyzer.jobs import Job, Jobs
from lsfm_analyzer.pair import Calibration, Pair
from lsfm_analyzer.parameter_search import Range, SearchOutcome, Trial, search_space
from lsfm_analyzer.results import Marks, Picture, Plot, Table, ToolResult
from lsfm_analyzer.session import AnalyzerError, Session

_LOG = logging.getLogger(__name__)

#: The largest id taken: every whole number up to it is exact in JavaScript.
_MAX_ID = 2**53

#: The pictures of a pair, as the ``side`` of a request names them.
_SIDES = ("left", "right")


@dataclass(frozen=True)
class _Array:
    """An array of an answer.

    :param name: What the array holds.
    :param values: The array, which nothing else writes into.
    :param extra: Further fields of its description.
    """

    name: str
    values: NDArray[np.generic]
    extra: dict[str, Any] = field(default_factory=dict)


#: What an operation returns: fields of the answer's header and its arrays.
_Result = tuple[dict[str, Any], list[_Array]]


@dataclass(frozen=True)
class _Operation:
    """One operation a request can name.

    :param run: Does it, given the session (or, for an operation on a pair,
        the pair), the header's fields and buffers; an operation on jobs is
        given the handler's jobs before them.
    :param required: The fields a request has to have.
    :param optional: The fields it may have besides.
    :param buffers: How many buffers it takes.
    :param check: Refuses a faulty field on arrival, before the request takes a
        place in the order: a detection refused there replaces no other.
    """

    run: Callable[..., _Result]
    required: tuple[str, ...] = ()
    optional: tuple[str, ...] = ()
    buffers: int = 0
    check: Callable[[dict[str, Any]], None] | None = None
    jobs: bool = False


def _number(value: object) -> object:
    """Make a value fit for JSON, which has no NaN and no infinity.

    :param value: A number, a bool or a text.
    :return: The value, or ``"NaN"``, ``"Infinity"`` or ``"-Infinity"``.
    """
    if not isinstance(value, float) or math.isfinite(value):
        return value
    if math.isnan(value):
        return "NaN"
    return "Infinity" if value > 0 else "-Infinity"


def _chosen(session: Session) -> dict[str, Any]:
    """Describe the chosen detector: its name and what it offers."""
    return {
        "detector": session.detector,
        "presets": session.presets,
        "profile": session.has_profile,
        "color": session.reads_color,
    }


def _detector(session: Session, *_: object) -> _Result:
    return {**_chosen(session), "detectors": session.detectors}, []


def _set_detector(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    session.set_detector(header["detector"])
    return _chosen(session), []


def _image_shape(description: object, size: int) -> tuple[int, ...]:
    """Check the description of a raw image against its buffer.

    :param description: The request's ``array`` field.
    :param size: The bytes of the request's buffer.
    :return: The shape.
    :raises AnalyzerError: If it describes no 8-bit array of that size.
    """
    if not isinstance(description, dict) or set(description) != {"dtype", "shape"}:
        raise AnalyzerError(f"array is a dict of dtype and shape, not {description!r}")
    if description["dtype"] != "uint8":
        raise AnalyzerError(f"an image's dtype is uint8, not {description['dtype']!r}")
    shape = description["shape"]
    if (
        not isinstance(shape, (list, tuple))
        or len(shape) not in (2, 3)
        or not all(type(side) is int and side >= 0 for side in shape)
    ):
        raise AnalyzerError(f"shape is [h, w] or [h, w, 3], not {shape!r}")
    if math.prod(shape) != size:
        raise AnalyzerError(f"the buffer has {size} bytes, not those of shape {shape}")
    return tuple(shape)


def _examples(*_: object) -> _Result:
    listed = [
        {"name": each.name, "truth": each.truth is not None}
        for each in examples.available()
    ]
    return {"examples": listed}, []


def _load_example(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    session.load_example(header["name"])
    return {}, []


def _reset_parameters(session: Session, *_: object) -> _Result:
    session.reset_parameters()
    return _parameters(session)


def _load_image(
    session: Session, header: dict[str, Any], buffers: list[memoryview]
) -> _Result:
    data = buffers[0]
    if "array" in header:
        shape = _image_shape(header["array"], data.nbytes)
        session.load_image(np.frombuffer(data, dtype=np.uint8).reshape(shape))
    else:
        session.load_image(data)
    return {}, []


def _image(session: Session, *_: object) -> _Result:
    return {}, [_Array("image", session.image)]


def _prepared_image(session: Session, *_: object) -> _Result:
    image = session.prepared_image
    return {"colored": session.has_colors}, [_Array("prepared_image", image)]


def _color_image(session: Session, *_: object) -> _Result:
    return {}, [_Array("color_image", session.prepared_colors)]


def _preprocessing(session: Session, *_: object) -> _Result:
    return {"preprocessing": asdict(session.preprocessing)}, []


def _set_preprocessing(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    session.set_preprocessing(
        scale=header.get("scale"),
        noise=header.get("noise"),
        blur=header.get("blur"),
        interpolation=header.get("interpolation"),
    )
    return _preprocessing(session)


def _parameters(session: Session, *_: object) -> _Result:
    listed = [
        {**asdict(parameter), "value": _number(parameter.value)}
        for parameter in session.parameters()
    ]
    return {"parameters": listed}, []


def _set_parameters(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    session.set_parameters(header["values"])
    return _parameters(session)


def _apply_preset(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    session.apply_preset(header["preset"])
    return _parameters(session)


def _suggest_profile(session: Session, *_: object) -> _Result:
    return asdict(session.suggest_profile()), []


#: The fields of a request that applies a profile.
_PROFILE_VALUES = (
    "detail",
    "gap_tolerance",
    "min_length",
    "precision",
    "contrast_factor",
    "noise_factor",
)


def _apply_profile(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    values = {name: header[name] for name in _PROFILE_VALUES if name in header}
    session.apply_profile(**values)
    return _parameters(session)


def _layers(session: Session, *_: object) -> _Result:
    return {"layers": [asdict(layer) for layer in session.layers()]}, []


def _shown(session: Session, name: str) -> _Array:
    shown = session.layer_image(name)
    extra = {"lowest": _number(shown.lowest), "highest": _number(shown.highest)}
    return _Array(name, shown.pixels, extra)


def _check_layer_names(header: dict[str, Any]) -> None:
    names = header.get("layers", [])
    if (
        not isinstance(names, list)
        or not all(isinstance(name, str) for name in names)
        or len(set(names)) != len(names)
    ):
        raise AnalyzerError(f"layers is a list of different names, not {names!r}")


def _detect(session: Session, header: dict[str, Any], _: list[memoryview]) -> _Result:
    names = header.get("layers", [])
    # checked before the detection, so that a faulty request changes nothing
    offered = [layer.name for layer in session.layers()]
    for name in names:
        if name not in offered:
            raise AnalyzerError(
                f"{session.detector} has no layer {name!r}, one of {', '.join(offered)}"
            )
    lines = session.detect()
    arrays = [_Array("lines", lines)] + [_shown(session, name) for name in names]
    return {"lines": len(lines)}, arrays


def _history(session: Session) -> dict[str, Any]:
    return {"steps": session.steps, "repeatable": session.repeatable}


def _lines(session: Session, *_: object) -> _Result:
    lines = session.lines
    if lines is None:
        return {"lines": None, **_history(session)}, []
    return {"lines": len(lines), **_history(session)}, [_Array("lines", lines)]


def _before(session: Session, *_: object) -> _Result:
    lines = session.previous_lines
    if lines is None:
        return {"lines": None}, []
    return {"lines": len(lines)}, [_Array("lines", lines)]


#: The fields of a request that hold the values of a move.
_MOVE_FIELDS = ("shift", "rotate", "start", "end")


def _move_of(header: dict[str, Any]) -> dict[str, Any]:
    return {name: header[name] for name in _MOVE_FIELDS if name in header}


def _preview_line(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    moved = session.moved_line(header["line"], **_move_of(header))
    return {}, [_Array("line", moved)]


def _move_line(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    session.move_line(header["line"], **_move_of(header))
    return _lines(session)


def _set_line(session: Session, header: dict[str, Any], _: list[memoryview]) -> _Result:
    endpoints = header["endpoints"]
    if not isinstance(endpoints, (list, tuple)) or len(endpoints) != 4:
        raise AnalyzerError(f"endpoints is [x1, y1, x2, y2], not {endpoints!r}")
    session.set_line(header["line"], *endpoints)
    return _lines(session)


def _undo(session: Session, *_: object) -> _Result:
    session.undo()
    return _lines(session)


def _repeat_steps(session: Session, *_: object) -> _Result:
    session.repeat_steps()
    return _lines(session)


def _steps(session: Session, *_: object) -> _Result:
    return _history(session), []


def _script(session: Session, *_: object) -> _Result:
    return {"script": session.script()}, []


def _ground_truth(session: Session, *_: object) -> _Result:
    truth = session.ground_truth
    fields = {
        "images": session.ground_truth_images,
        "image": session.ground_truth_image,
        "truth_count": None if truth is None else len(truth),
    }
    return fields, [] if truth is None else [_Array("truth", truth)]


def _load_ground_truth(
    session: Session, header: dict[str, Any], buffers: list[memoryview]
) -> _Result:
    session.load_ground_truth(buffers[0], header.get("normalized"))
    return _ground_truth(session)


def _select_ground_truth(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    session.select_ground_truth(header["name"])
    return _ground_truth(session)


def _clear_ground_truth(session: Session, *_: object) -> _Result:
    session.clear_ground_truth()
    return _ground_truth(session)


#: The scores of an evaluation that are fields of the answer.
_SCORES = (
    "precision",
    "recall",
    "f1",
    "sap",
    "true_positives",
    "false_positives",
    "false_negatives",
    "truth_count",
)


def _evaluate(session: Session, header: dict[str, Any], _: list[memoryview]) -> _Result:
    values = {name: header[name] for name in ("threshold",) if name in header}
    result = session.evaluate(**values)
    fields = {name: getattr(result, name) for name in _SCORES}
    partners = [
        _Array("line_truth", result.line_truth),
        _Array("truth_line", result.truth_line),
    ]
    return fields, partners


#: The fields of a request that hold the checks of a match with ground truth.
_CHECK_FIELDS = ("distance", "angle", "error")


def _match_ground_truth(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    checks = {name: header[name] for name in _CHECK_FIELDS if name in header}
    found = session.match_ground_truth(**checks)
    arrays = [
        _Array("pairs", found.pairs),
        _Array("values", found.values),
        _Array("lines", found.lines),
    ]
    return {"matches": len(found.pairs)}, arrays


def _compare_to_truth(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    values = session.compare_to_truth(header["truth"], header["line"])
    return {}, [_Array("values", values)]


def _text(text: str) -> _Array:
    """Hand on a file's content, as UTF-8."""
    return _Array("text", np.frombuffer(text.encode(), dtype=np.uint8))


def _csv(session: Session, *_: object) -> _Result:
    return {}, [_text(session.csv())]


#: The buffers of a request for LaTeX, in their order, with the numbers per row.
_LATEX_BUFFERS = (
    ("before_values", 5),
    ("before_lines", 6),
    ("after_values", 5),
    ("after_lines", 6),
)


def _latex(session: Session, _: dict[str, Any], buffers: list[memoryview]) -> _Result:
    rows = []
    for (name, width), data in zip(_LATEX_BUFFERS, buffers, strict=True):
        if data.nbytes % (8 * width):
            raise AnalyzerError(f"{name} is rows of {width} float64")
        rows.append(np.frombuffer(data, dtype="<f8").reshape(-1, width))
    before_values, before_lines, after_values, after_lines = rows
    for name, values, lines in (
        ("before", before_values, before_lines),
        ("after", after_values, after_lines),
    ):
        if len(values) != len(lines):
            raise AnalyzerError(f"{name}_values and {name}_lines differ in rows")
    image = session.ground_truth_image or ""
    text = comparison_latex(
        before_values, before_lines, after_values, after_lines, image
    )
    return {}, [_text(text)]


def _tools(session: Session, *_: object) -> _Result:
    return {"tools": [asdict(info) for info in session.tools()]}, []


def _describe_result(
    result: ToolResult, prefix: str
) -> tuple[dict[str, Any], list[_Array]]:
    """Describe what a tool shows, its numbers as arrays named from ``prefix``."""
    described: dict[str, Any] = {"type": result.kind, "title": result.title}
    arrays: list[_Array] = []

    def array(part: str, values: NDArray[np.generic]) -> str:
        arrays.append(_Array(f"{prefix}.{part}", values))
        return arrays[-1].name

    if isinstance(result, Table):
        described["columns"] = [
            {"name": name, "texts": column}
            if isinstance(column, list)
            else {"name": name, "array": array(f"c{index}", column)}
            for index, (name, column) in enumerate(result.columns.items())
        ]
    elif isinstance(result, Plot):
        described.update(x_label=result.x_label, y_label=result.y_label)
        described["series"] = [
            {
                "name": series.name,
                "style": series.style,
                "x": array(f"s{index}.x", series.x),
                "y": array(f"s{index}.y", series.y),
            }
            for index, series in enumerate(result.series)
        ]
    elif isinstance(result, Picture):
        described["array"] = array("pixels", result.pixels)
    elif isinstance(result, Marks):
        described.update(
            color=result.color,
            points=array("points", result.points),
            segments=array("segments", result.segments),
            labels=[{"x": x, "y": y, "text": text} for x, y, text in result.labels],
        )
    return described, arrays


def _describe_results(
    results: tuple[ToolResult, ...], prefix: str
) -> tuple[list[dict[str, Any]], list[_Array]]:
    described, arrays = [], []
    for index, result in enumerate(results):
        one, more = _describe_result(result, f"{prefix}{index}")
        described.append(one)
        arrays += more
    return described, arrays


def _run_tool(session: Session, header: dict[str, Any], _: list[memoryview]) -> _Result:
    results = session.run_tool(
        header["name"], header.get("values"), selected=header.get("selected")
    )
    fields, arrays = _lines(session)
    described, more = _describe_results(results, "result")
    return {**fields, "results": described}, arrays + more


def _tool_results(session: Session, *_: object) -> _Result:
    listed, arrays = [], []
    for index, (name, results) in enumerate(session.tool_results.items()):
        described, more = _describe_results(results, f"tool{index}.result")
        listed.append({"tool": name, "results": described})
        arrays += more
    return {"tool_results": listed}, arrays


def _layer_image(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    return {}, [_shown(session, header["layer"])]


def _layer_value(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    value = session.layer_value(header["layer"], header["x"], header["y"])
    return {"value": _number(value)}, []


#: The fields of a profile request besides the line and the offsets.
_PROFILE_FIELDS = ("layer", "move", "step", "interpolation")

#: The fields of a line samples request besides the line and the points.
_SAMPLE_FIELDS = ("layer", "interpolation", "move")


def _profile(session: Session, header: dict[str, Any], _: list[memoryview]) -> _Result:
    values = {name: header[name] for name in _PROFILE_FIELDS if name in header}
    mean, deviation = session.profile(header["line"], header["offsets"], **values)
    return {}, [_Array("mean", mean), _Array("deviation", deviation)]


def _line_samples(
    session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    values = {name: header[name] for name in _SAMPLE_FIELDS if name in header}
    samples = session.line_samples(
        header["line"], header["positions"], header["offsets"], **values
    )
    return {}, [_Array("values", samples)]


#: The fields of a surface request besides the line.
_SURFACE_FIELDS = (
    "shift",
    "rotation",
    "samples",
    "interpolation",
    "move",
    "layer",
    "step",
    "points",
    "fast",
)


def _surface(session: Session, header: dict[str, Any], _: list[memoryview]) -> _Result:
    values = {name: header[name] for name in _SURFACE_FIELDS if name in header}
    surface = session.quality_surface(header["line"], **values)
    fields = {
        name: _number(getattr(surface, name))
        for name in ("value", "best_shift", "best_rotation", "best_value")
    }
    return fields, [_Array("values", surface.values)]


#: The fields of an arrows request that the methods take.
_ARROW_FIELDS = ("cell", "threshold", "scaled")

#: What the arrows of a request show, the gradient where it names none.
_ARROW_SOURCES = ("gradient", "phase", "phase_direction")


def _arrows(session: Session, header: dict[str, Any], _: list[memoryview]) -> _Result:
    values = {name: header[name] for name in _ARROW_FIELDS if name in header}
    source = header.get("source", "gradient")
    if source not in _ARROW_SOURCES:
        offered = ", ".join(_ARROW_SOURCES)
        raise AnalyzerError(f"source is one of {offered}, not {source!r}")
    if source == "gradient":
        arrows = session.gradient_arrows(**values)
    else:
        arrows = session.phase_arrows(**values, direction=source == "phase_direction")
    return {}, [_Array("arrows", arrows)]


def _line_graph(session: Session, *_: object) -> _Result:
    graph = session.line_graph()
    arrays = [_Array("positions", graph.positions), _Array("links", graph.links)]
    return {"types": list(graph.types)}, arrays


#: The most candidates one comparison of a front end runs.
_MAX_CANDIDATES = 200

#: The most configurations of a search that an answer lists, the best first.
_MAX_TRIALS = 50


def _candidates(listed: object) -> list[Candidate]:
    """Read the candidates of a request.

    :raises AnalyzerError: If they are no list of detectors with their settings.
    """
    if not isinstance(listed, list) or not 0 < len(listed) <= _MAX_CANDIDATES:
        raise AnalyzerError(f"candidates is a list of 1 to {_MAX_CANDIDATES}")
    candidates = []
    for entry in listed:
        if not (
            isinstance(entry, dict)
            and isinstance(entry.get("detector"), str)
            and set(entry) <= {"detector", "preset", "values"}
            and isinstance(entry.get("preset"), (str, type(None)))
            and isinstance(entry.get("values", {}), dict)
        ):
            raise AnalyzerError(
                f"a candidate has a detector and may have a preset and values, "
                f"not {entry!r}"
            )
        candidates.append(Candidate(**entry))
    return candidates


def _space(given: object) -> dict[str, Range]:
    """Read the search space of a request.

    :raises AnalyzerError: If it is no dict of ranges by parameter name; what a
        range holds is checked with the parameter it is for.
    """
    if not isinstance(given, dict) or not all(
        isinstance(name, str)
        and isinstance(entry, dict)
        and set(entry) <= {"low", "high", "step"}
        for name, entry in given.items()
    ):
        raise AnalyzerError("space holds low, high and step by parameter name")
    return {name: Range(**entry) for name, entry in given.items()}


def _search_space(session: Session, *_: object) -> _Result:
    try:
        ranges = search_space(session.detector)
    except AnalyzerError:  # an added detector may have none
        return {"detector": session.detector, "space": None}, []
    return {
        "detector": session.detector,
        "space": {name: asdict(entry) for name, entry in ranges.items()},
    }, []


def _start_comparison(
    jobs: Jobs, session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    values = {name: header[name] for name in ("repeats", "threshold") if name in header}
    job = jobs.compare(session, _candidates(header["candidates"]), **values)
    return {"job": job.id, "total": job.total}, []


#: The fields of a request for a search.
_SEARCH_FIELDS = ("strategy", "samples", "seed", "metric", "measure", "threshold")


def _start_search(
    jobs: Jobs, session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    values = {name: header[name] for name in _SEARCH_FIELDS if name in header}
    space = _space(header["space"]) if "space" in header else None
    job = jobs.search(session, space, **values)
    return {"job": job.id, "total": job.total}, []


def _entry(entry: ComparisonEntry) -> dict[str, Any]:
    """Describe one entry of a comparison, without its lines."""
    scores = entry.evaluation
    covered = entry.coverage
    return {
        "detector": entry.candidate.detector,
        "preset": entry.candidate.preset,
        "parameters": {name: _number(v) for name, v in entry.parameters.items()},
        "count": len(entry.lines),
        "length": _number(entry.length),
        "seconds": entry.seconds,
        "evaluation": None
        if scores is None
        else {
            name: _number(getattr(scores, name))
            for name in ("precision", "recall", "f1", "sap")
        },
        "coverage": None
        if covered is None
        else {
            name: _number(getattr(covered, name))
            for name in ("precision", "recall", "f1")
        },
        "error": entry.error,
    }


def _trial(trial: Trial) -> dict[str, Any]:
    return {
        "values": {name: _number(v) for name, v in trial.values.items()},
        **{
            name: _number(getattr(trial, name))
            for name in ("score", "precision", "recall", "f1", "lines")
        },
    }


def _outcome(outcome: SearchOutcome) -> dict[str, Any]:
    baseline = outcome.baseline
    return {
        "detector": outcome.detector,
        "failed": outcome.failed,
        "refused": outcome.error,
        "baseline": None if baseline is None else _trial(baseline),
        "trials": [_trial(trial) for trial in outcome.trials[:_MAX_TRIALS]],
    }


def _status(session: Session, job: Job | None, have: int) -> _Result:
    """Describe a job: how far it has come and what it has found.

    :param have: How many entries of a comparison the front end has the lines
        of; only those of later ones are sent.
    """
    if job is None:
        return {"job": None}, []
    with job.lock:
        described: dict[str, Any] = {
            "job": job.id,
            "kind": job.kind,
            "state": job.state,
            "done": job.done,
            "total": job.total,
            "failure": job.error,
            "current_image": job.image is session._image_key(),
        }
        entries = list(job.entries)
        outcome = job.outcome
        best = job.best
    if job.kind == "search":
        described["best"] = _number(best)
        described["result"] = None if outcome is None else _outcome(outcome)
        return described, []
    described["entries"] = [_entry(entry) for entry in entries]
    described["first"] = have
    arrays = [
        _Array(f"lines{index}", entry.lines)
        for index, entry in enumerate(entries)
        if index >= have
    ]
    return described, arrays


def _job(
    jobs: Jobs, session: Session, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    have = header.get("have", 0)
    if type(have) is not int or have < 0:
        raise AnalyzerError(f"have is a count, not {have!r}")
    return _status(session, jobs.current, have)


def _cancel_job(jobs: Jobs, *_: object) -> _Result:
    jobs.cancel()
    return {}, []


def _calibration_of(calibration: Calibration) -> dict[str, Any]:
    """Describe the two cameras of a pair."""
    left, right = calibration.left, calibration.right
    return {
        "rectified": calibration.is_rectified,
        "focal": list(left.focal),
        "center": list(left.offset),
        "center_right": list(right.offset),
        "baseline": float(np.linalg.norm(np.subtract(right.origin, left.origin))),
        "width": calibration.width,
        "height": calibration.height,
        "origins": [list(left.origin), list(right.origin)],
    }


def _pair_state(pair: Pair, *_: object) -> _Result:
    """Describe what lies between the two pictures, in one step."""
    with pair.lock:
        matches, lines3d = pair.matches, pair.lines3d
        calibration = pair.calibration
        matchers = pair.matchers()
        try:
            height, width = pair.left.image.shape
            size = [width, height]
        except AnalyzerError:  # no picture yet
            size = None
    fields: dict[str, Any] = {
        # of the loaded picture, the pixels a calibration is about
        "size": size,
        "matcher": None if matches is None else matches.matcher,
        "matches": None if matches is None else len(matches.pairs),
        "lines3d": None if lines3d is None else len(lines3d.segments),
        "skipped": [] if lines3d is None else list(lines3d.skipped.items()),
        "calibration": None if calibration is None else _calibration_of(calibration),
        "matchers": [asdict(matcher) for matcher in matchers],
    }
    arrays = []
    if matches is not None:
        arrays.append(_Array("pairs", matches.pairs))
        arrays.append(_Array("distances", matches.distances))
    if lines3d is not None:
        arrays.append(_Array("segments", lines3d.segments))
        arrays.append(_Array("segment_matches", lines3d.matches))
    return fields, arrays


def _match(pair: Pair, header: dict[str, Any], _: list[memoryview]) -> _Result:
    values = header.get("values", {})
    if not isinstance(values, dict) or not all(
        isinstance(name, str) and name != "matcher" for name in values
    ):
        raise AnalyzerError(f"values is a dict of a matcher's values, not {values!r}")
    pair.match(header.get("matcher", "lbd"), **values)
    return _pair_state(pair)


def _one_of(header: dict[str, Any], names: tuple[str, ...]) -> str:
    """Give the one field of ``names`` that a request has."""
    given = [name for name in names if name in header]
    if len(given) != 1:
        raise AnalyzerError(f"{header['op']} takes one of {', '.join(names)}")
    return given[0]


def _row(value: object) -> int:
    if type(value) is not int:
        raise AnalyzerError(f"a line is a whole number, not {value!r}")
    return value


def _set_matches(pair: Pair, header: dict[str, Any], _: list[memoryview]) -> _Result:
    field_name = _one_of(header, ("pairs", "add", "remove"))
    value = header[field_name]
    if field_name == "remove":
        pair.remove_match(_row(value))
    elif field_name == "add":
        if not isinstance(value, (list, tuple)) or len(value) != 2:
            raise AnalyzerError(f"add is [left, right], not {value!r}")
        pair.add_match(_row(value[0]), _row(value[1]))
    else:
        try:
            pairs = np.asarray(value)
        except (TypeError, ValueError) as error:
            raise AnalyzerError(f"pairs is a list of [left, right]: {error}") from error
        pair.set_matches(pairs)
    return _pair_state(pair)


#: The values of a rectified pair that a request has to have, and may have.
_RECTIFIED = ("focal", "cx", "cy", "baseline")
_RECTIFIED_MORE = ("cx_right", "fy", "width", "height")


def _set_calibration(
    pair: Pair, header: dict[str, Any], _: list[memoryview]
) -> _Result:
    kind = _one_of(header, ("rectified", "middlebury", "clear"))
    value = header[kind]
    if kind == "clear":
        pair.set_calibration(None)
    elif kind == "middlebury":
        if not isinstance(value, str):
            raise AnalyzerError("middlebury is the text of a calib.txt")
        pair.set_calibration(Calibration.middlebury(value))
    else:
        if not isinstance(value, dict) or not (
            set(_RECTIFIED) <= set(value) <= {*_RECTIFIED, *_RECTIFIED_MORE}
        ):
            raise AnalyzerError(
                f"rectified holds {', '.join(_RECTIFIED)} and may hold "
                f"{', '.join(_RECTIFIED_MORE)}"
            )
        pair.set_calibration(Calibration.rectified(**value))
    return _pair_state(pair)


def _reconstruct(pair: Pair, header: dict[str, Any], _: list[memoryview]) -> _Result:
    values = {name: header[name] for name in ("min_angle",) if name in header}
    pair.reconstruct(**values)
    return _pair_state(pair)


#: What ``export`` writes.
_EXPORTS: dict[str, Callable[[Pair], str]] = {
    "matches_csv": Pair.matches_csv,
    "lines3d_csv": Pair.lines3d_csv,
    "lines3d_obj": Pair.lines3d_obj,
}


def _export(pair: Pair, header: dict[str, Any], _: list[memoryview]) -> _Result:
    what = header["what"]
    if not isinstance(what, str) or what not in _EXPORTS:
        raise AnalyzerError(f"what is one of {', '.join(_EXPORTS)}, not {what!r}")
    return {}, [_text(_EXPORTS[what](pair))]


#: The operations on the two pictures of a pair; their ``run`` takes the pair.
_PAIR_OPERATIONS = {
    "matches": _Operation(_pair_state),
    "match": _Operation(_match, optional=("matcher", "values")),
    "set_matches": _Operation(_set_matches, optional=("pairs", "add", "remove")),
    "set_calibration": _Operation(
        _set_calibration, optional=("rectified", "middlebury", "clear")
    ),
    "reconstruct": _Operation(_reconstruct, optional=("min_angle",)),
    "export": _Operation(_export, ("what",)),
}


_OPERATIONS = {
    "line_graph": _Operation(_line_graph),
    "search_space": _Operation(_search_space),
    "start_comparison": _Operation(
        _start_comparison,
        ("candidates",),
        ("repeats", "threshold"),
        jobs=True,
    ),
    "start_search": _Operation(
        _start_search, optional=("space", *_SEARCH_FIELDS), jobs=True
    ),
    "job": _Operation(_job, optional=("have",), jobs=True),
    "cancel_job": _Operation(_cancel_job, jobs=True),
    "detector": _Operation(_detector),
    "set_detector": _Operation(_set_detector, ("detector",)),
    "load_image": _Operation(_load_image, optional=("array",), buffers=1),
    "examples": _Operation(_examples),
    "load_example": _Operation(_load_example, ("name",)),
    "image": _Operation(_image),
    "prepared_image": _Operation(_prepared_image),
    "color_image": _Operation(_color_image),
    "preprocessing": _Operation(_preprocessing),
    "set_preprocessing": _Operation(
        _set_preprocessing, optional=("scale", "noise", "blur", "interpolation")
    ),
    "parameters": _Operation(_parameters),
    "set_parameters": _Operation(_set_parameters, ("values",)),
    "reset_parameters": _Operation(_reset_parameters),
    "apply_preset": _Operation(_apply_preset, ("preset",)),
    "suggest_profile": _Operation(_suggest_profile),
    "apply_profile": _Operation(_apply_profile, optional=_PROFILE_VALUES),
    "detect": _Operation(_detect, optional=("layers",), check=_check_layer_names),
    "lines": _Operation(_lines),
    "layers": _Operation(_layers),
    "layer_image": _Operation(_layer_image, ("layer",)),
    "layer_value": _Operation(_layer_value, ("layer", "x", "y")),
    "profile": _Operation(_profile, ("line", "offsets"), _PROFILE_FIELDS),
    "line_samples": _Operation(
        _line_samples, ("line", "positions", "offsets"), _SAMPLE_FIELDS
    ),
    "surface": _Operation(_surface, ("line",), _SURFACE_FIELDS),
    "arrows": _Operation(_arrows, optional=(*_ARROW_FIELDS, "source")),
    "preview_line": _Operation(_preview_line, ("line",), _MOVE_FIELDS),
    "move_line": _Operation(_move_line, ("line",), _MOVE_FIELDS),
    "set_line": _Operation(_set_line, ("line", "endpoints")),
    "undo": _Operation(_undo),
    "before": _Operation(_before),
    "repeat_steps": _Operation(_repeat_steps),
    "steps": _Operation(_steps),
    "script": _Operation(_script),
    "tools": _Operation(_tools),
    "run_tool": _Operation(_run_tool, ("name",), ("values", "selected")),
    "tool_results": _Operation(_tool_results),
    "load_ground_truth": _Operation(
        _load_ground_truth, optional=("normalized",), buffers=1
    ),
    "ground_truth": _Operation(_ground_truth),
    "select_ground_truth": _Operation(_select_ground_truth, ("name",)),
    "clear_ground_truth": _Operation(_clear_ground_truth),
    "evaluate": _Operation(_evaluate, optional=("threshold",)),
    "match_ground_truth": _Operation(_match_ground_truth, optional=_CHECK_FIELDS),
    "compare_to_truth": _Operation(_compare_to_truth, ("truth", "line")),
    "csv": _Operation(_csv),
    "latex": _Operation(_latex, buffers=len(_LATEX_BUFFERS)),
}


def _id_of(header: object) -> dict[str, Any]:
    """Get the id an answer repeats, so that a host can match the two.

    :param header: The request's header.
    :return: The ``id`` field alone, empty if the request has none that fits.
    """
    if isinstance(header, dict):
        given = header.get("id")
        if isinstance(given, str) or (type(given) is int and abs(given) <= _MAX_ID):
            return {"id": given}
    return {}


def _bytes_of(buffer: object) -> memoryview:
    """View a buffer as plain bytes, without copying it.

    :param buffer: A bytes-like object in C order.
    :return: The view.
    :raises AnalyzerError: If it is no such object.
    """
    try:
        view = memoryview(buffer)  # type: ignore[arg-type]
        # a view with a side of 0 cannot be cast
        return view.cast("B") if view.nbytes else memoryview(b"")
    except (TypeError, ValueError) as error:
        raise AnalyzerError(f"a buffer is bytes-like in C order: {error}") from error


def _parsed(
    header: object, buffers: object
) -> tuple[_Operation, dict[str, Any], list[memoryview]]:
    """Check what a request has to have, without looking at the session.

    :param header: The request's header.
    :param buffers: The request's buffers.
    :return: The operation, the header and the buffers as bytes.
    :raises AnalyzerError: If the header or the buffers do not fit an operation.
    """
    if not isinstance(header, dict):
        raise AnalyzerError(f"a header is a dict, not {type(header).__name__}")
    name = header.get("op")
    sided: tuple[str, ...]
    if isinstance(name, str) and name in _OPERATIONS:
        operation, sided = _OPERATIONS[name], ("side",)
    elif isinstance(name, str) and name in _PAIR_OPERATIONS:
        operation, sided = _PAIR_OPERATIONS[name], ()
    else:
        offered = ", ".join([*_OPERATIONS, *_PAIR_OPERATIONS])
        raise AnalyzerError(f"unknown op {name!r}, one of {offered}")
    if "id" in header and not _id_of(header):
        # the value is not shown: Python refuses to write a huge number
        raise AnalyzerError(
            f"id is a text or a whole number up to 2**53, not this "
            f"{type(header['id']).__name__}"
        )
    missing = [key for key in operation.required if key not in header]
    if missing:
        raise AnalyzerError(f"{name} needs the field {missing[0]}")
    known = {"op", "id", *sided, *operation.required, *operation.optional}
    unknown = [key for key in header if key not in known]
    if unknown:
        raise AnalyzerError(f"{name} has no field {unknown[0]!r}")
    if "side" in header and header["side"] not in _SIDES:
        raise AnalyzerError(f"side is left or right, not {header['side']!r}")
    if not isinstance(buffers, (list, tuple)) or len(buffers) != operation.buffers:
        raise AnalyzerError(f"{name} takes a list of {operation.buffers} buffers")
    if operation.check is not None:
        operation.check(header)
    return operation, header, [_bytes_of(buffer) for buffer in buffers]


def _buffer(values: NDArray[np.generic]) -> memoryview:
    """View an array's bytes, little-endian and in C order.

    :param values: The array; it is not copied if it lies that way already.
    :return: The bytes.
    """
    ordered = np.ascontiguousarray(values, dtype=values.dtype.newbyteorder("<"))
    return memoryview(ordered.reshape(-1).view(np.uint8))


#: The longest error text an answer carries.
_MAX_MESSAGE = 500


class _Turns:
    """Lets one request run at a time, in the order of their arrival."""

    def __init__(self) -> None:
        self._changed = threading.Condition()
        self._tickets = itertools.count()
        self._waiting: deque[int] = deque()
        # of each queued detection, its ticket and the picture it detects
        self._detections: dict[int, str] = {}

    @contextmanager
    def take(self, *, detection: str | None) -> Iterator[bool]:
        """Wait for the turn of a request that arrives now.

        :param detection: For a detection the picture it detects, such as a
            side of a pair, and None for another request.
        :return: Yields True for a detection after which a newer one of the same
            picture arrived while it waited.
        """
        ticket = -1
        try:
            with self._changed:
                # numbered and queued in one step, so the order is the queue's
                ticket = next(self._tickets)
                self._waiting.append(ticket)
                if detection is not None:
                    self._detections[ticket] = detection
                self._changed.wait_for(lambda: self._waiting[0] == ticket)
                # a newer detection that gave up its place replaces nothing
                superseded = detection is not None and any(
                    other > ticket and picture == detection
                    for other, picture in self._detections.items()
                )
            yield superseded
        finally:
            # an interrupted request leaves the queue too, wherever it was
            with self._changed:
                if ticket in self._waiting:
                    self._waiting.remove(ticket)
                self._detections.pop(ticket, None)
                self._changed.notify_all()


class RequestHandler:
    """Answers requests for one session, one at a time.

    :meth:`handle` may be called from several threads. The requests run in the
    order of the calls, and a detection that still waits when a newer one
    arrives is not run. A request holds the session's lock, so that a script or
    another handler that shares the session changes nothing in between.
    """

    def __init__(
        self, session: Session, pair: Pair | Callable[[], Pair] | None = None
    ) -> None:
        """Answer requests for a session, and for a pair of pictures.

        :param session: The session the requests without a ``side`` act on.
        :param pair: The pair the requests with a ``side`` and those on both
            pictures act on, or what makes it at the first such request. Without
            one, they are refused.
        """
        self._session = session
        self._pair = pair if isinstance(pair, Pair) else None
        self._make_pair = None if isinstance(pair, Pair) else pair
        self._making = threading.Lock()
        self._turns = _Turns()
        self._jobs = Jobs()

    def close(self) -> None:
        """End the comparison or search that runs for this handler's front end."""
        self._jobs.cancel()

    def _the_pair(self) -> Pair:
        with self._making:
            if self._pair is None:
                if self._make_pair is None:
                    raise AnalyzerError("this session has no pair of pictures")
                self._pair = self._make_pair()
            return self._pair

    def handle(
        self, header: object, buffers: object = ()
    ) -> tuple[dict[str, Any], list[memoryview]]:
        """Answer one request.

        A faulty request is answered too, not raised.

        :param header: A dict with ``op``, the operation's fields and, if the
            answer should repeat it, ``id``.
        :param buffers: The operation's buffers, a list or tuple.
        :return: The answer's header and buffers. ``status`` is ``"ok"``,
            ``"error"`` with a message in ``error``, or ``"superseded"`` for a
            detection that a newer one replaced. ``arrays`` describes the
            buffers in their order. The buffers are the caller's to keep.
        """
        answer = _id_of(header)
        try:
            operation, fields, views = _parsed(header, buffers)
            side = fields.get("side")
            paired = fields["op"] in _PAIR_OPERATIONS
            pair = self._the_pair() if paired or side else None
            detection = side or "" if fields["op"] == "detect" else None
            with self._turns.take(detection=detection) as superseded:
                if superseded:
                    return {**answer, "status": "superseded", "arrays": []}, []
                if paired:
                    # the pair locks itself, and matches without its lock
                    result, arrays = operation.run(pair, fields, views)
                else:
                    session = self._session if side is None else getattr(pair, side)
                    with session.lock:
                        given = (self._jobs,) if operation.jobs else ()
                        result, arrays = operation.run(*given, session, fields, views)
            described = [
                {
                    "name": array.name,
                    "dtype": array.values.dtype.name,
                    "shape": list(array.values.shape),
                    **array.extra,
                }
                for array in arrays
            ]
            answer.update(status="ok", **result, arrays=described)
            return answer, [_buffer(array.values) for array in arrays]
        except AnalyzerError as error:
            message = str(error)
        except Exception as error:  # a host gets an answer, whatever went wrong
            _LOG.exception("a request failed")
            message = f"the request failed: {type(error).__name__}: {error}"
        # a message may quote a value of the request, whatever its size
        if len(message) > _MAX_MESSAGE:
            message = message[:_MAX_MESSAGE] + "..."
        return {**answer, "status": "error", "error": message, "arrays": []}, []
