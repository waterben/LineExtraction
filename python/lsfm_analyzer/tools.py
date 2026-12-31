"""Tools that work on the lines of a session.

A tool is a Python class. It reads a view of the session and returns new lines,
which the session makes one step of, or a table, a plot, a picture or marks to
show (:mod:`lsfm_analyzer.results`). It never draws: a front end builds its
controls from the descriptions of its values. The module needs ``numpy`` and
the ``le_algorithm``, ``le_geometry`` and ``le_imgproc`` bindings.

Usage::

    from lsfm_analyzer import Lines, Number, Session, Tool, ToolView

    class Longer(Tool):
        \"\"\"Keep the lines longer than a value.\"\"\"

        name = "Keep longer lines"
        length = Number(20.0, "The length a line has to exceed.", minimum=0.0)

        def run(self, view: ToolView) -> Lines:
            lines = view.lines
            across = lines[:, 2:4] - lines[:, :2]
            return Lines(lines[(across**2).sum(axis=1) > self.length**2])

    session.add_tool(Longer)
    session.run_tool("Keep longer lines", {"length": 30.0})
"""

from __future__ import annotations

import abc
import inspect
import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any, ClassVar, Self, overload

import numpy as np
from numpy.typing import ArrayLike, NDArray

import le_algorithm
import le_geometry
import le_imgproc

from lsfm_analyzer.results import ToolResult

#: The most results besides lines that one run of a tool returns.
MAX_RESULTS = 8

#: The most bytes all results of one run have together.
MAX_RESULT_BYTES = 32 * 1024 * 1024

#: A line or a normal of at most this length has no direction.
_MIN_LENGTH = 1e-9

#: A normal this close to length 1 is kept as it is, bit for bit.
_UNIT_TOLERANCE = 1e-12

#: How far a normal may lean along its line, as a share of the line's length.
_SLANT_TOLERANCE = 1e-6

#: The attributes of a tool that no value may take the name of.
_RESERVED = ("name", "tab", "description", "follows", "run")

#: A detector's layers of the gradient magnitude, the one to take first.
_MAGNITUDES = ("qmag", "nmag", "mag")

#: The interpolations of the precision optimizer, in the order of its numbers.
_INTERPOLATIONS = ("nearest", "nearest_round", "bilinear", "bicubic")

#: The merge strategies of the continuity optimizer.
_MERGES = {
    "endpoints": le_algorithm.ContinuityMergeType.STANDARD,
    "average": le_algorithm.ContinuityMergeType.AVG,
}


@overload
def segment_of(
    row: NDArray[np.float64],
) -> tuple[le_geometry.LineSegment_f64, bool]: ...


@overload
def segment_of[S](
    row: NDArray[np.float64], kind: Callable[..., S]
) -> tuple[S, bool]: ...


def segment_of(
    row: NDArray[np.float64],
    kind: Callable[..., Any] = le_geometry.LineSegment_f64,
) -> tuple[Any, bool]:
    """Make the library's segment of one row of lines.

    The segment has the row's own normal, so the order of the end points does
    not turn its sides. The library keeps the start of a segment before its end
    along the direction (normal_y, -normal_x), and turns the normal to get
    there, so the ends of a row that runs against it are swapped here.

    :param row: x1, y1, x2, y2, normal_x and normal_y.
    :param kind: The segment class to make, ``le_geometry.LineSegment_f64`` or
        the single precision ``le_geometry.LineSegment``.
    :return: The segment, and whether the row's second point comes first.
    """
    x1, y1, x2, y2, nx, ny = row.tolist()
    beg, end = ny * x1 - nx * y1, ny * x2 - nx * y2
    backwards = end < beg
    if backwards:
        beg, end = end, beg
    distance = nx * x1 + ny * y1
    return kind(nx, ny, distance, beg, end), backwards


def row_of(segment: le_geometry.LineSegment_f64, backwards: bool) -> list[float]:
    """Make a row of lines of a segment, the reverse of :func:`segment_of`.

    :param segment: The segment.
    :param backwards: Whether the row runs from the segment's end to its start.
    :return: x1, y1, x2, y2, normal_x and normal_y.
    """
    first, second = segment.start_point(), segment.end_point()
    if backwards:
        first, second = second, first
    return [*first, *second, segment.normal_x, segment.normal_y]


class Value[V](abc.ABC):
    """The description of one value of a tool, declared as a class attribute.

    Read through the class it is the description itself, read through a tool it
    is the value: the one of the run that is going on, else the default.
    """

    #: ``"float"``, ``"int"``, ``"bool"`` or ``"str"``.
    kind: ClassVar[str]
    minimum: V | None = None
    maximum: V | None = None
    choices: tuple[str, ...] | None = None

    def __init__(self, default: V, description: str) -> None:
        """Describe a value.

        :param default: What a run takes if it is given none.
        :param description: What the value does.
        :raises ValueError: If the default is no such value.
        """
        self.description = description
        self.default = self.checked(default)

    def __set_name__(self, owner: type, name: str) -> None:
        if name in _RESERVED:
            raise ValueError(f"a value cannot have the name {name}, a tool's own")

    @overload
    def __get__(self, tool: None, owner: type) -> Self: ...

    @overload
    def __get__(self, tool: object, owner: type) -> V: ...

    def __get__(self, tool: object, owner: type) -> Self | V:
        # no __set__: a run's value in the tool's own attributes comes first
        return self if tool is None else self.default

    @abc.abstractmethod
    def checked(self, value: object) -> V:
        """Turn a value into the plain Python type, and check its range.

        :param value: The value given.
        :return: The value as that type.
        :raises ValueError: If it is of another type or out of range.
        """

    def _wrong(self, value: object) -> ValueError:
        return ValueError(f"takes a value of type {self.kind}, not {value!r}")


class _Ranged[V: float](Value[V]):
    """A number with a range, either end of which may be open."""

    def __init__(
        self,
        default: V,
        description: str,
        minimum: V | None = None,
        maximum: V | None = None,
    ) -> None:
        """Describe a number.

        :param default: What a run takes if it is given none.
        :param description: What the value does.
        :param minimum: The least value, ``None`` for no limit.
        :param maximum: The largest value, ``None`` for no limit.
        :raises ValueError: If a limit or the default is no such number, or the
            default is outside the limits.
        """
        # the limits are numbers of the type, checked before they are limits
        low = None if minimum is None else self.checked(minimum)
        high = None if maximum is None else self.checked(maximum)
        if low is not None and high is not None and low > high:
            raise ValueError(f"the minimum {low} is above the maximum {high}")
        self.minimum, self.maximum = low, high
        super().__init__(default, description)

    def _within(self, value: V) -> V:
        if self.minimum is not None and value < self.minimum:
            raise ValueError(f"is at least {self.minimum}, not {value}")
        if self.maximum is not None and value > self.maximum:
            raise ValueError(f"is at most {self.maximum}, not {value}")
        return value


class Number(_Ranged[float]):
    """A finite number; a whole number is taken too."""

    kind = "float"

    def checked(self, value: object) -> float:
        # a bool is a number to Python, not to a tool
        numbers = (int, float, np.integer, np.floating)
        if not isinstance(value, bool) and isinstance(value, numbers):
            try:
                number = float(value)
            except OverflowError:
                number = math.inf
            if math.isfinite(number):
                return self._within(number)
        raise self._wrong(value)


class Integer(_Ranged[int]):
    """A whole number."""

    kind = "int"

    def checked(self, value: object) -> int:
        if not isinstance(value, bool) and isinstance(value, (int, np.integer)):
            return self._within(int(value))
        raise self._wrong(value)


class Flag(Value[bool]):
    """A switch."""

    kind = "bool"

    def checked(self, value: object) -> bool:
        if isinstance(value, (bool, np.bool_)):
            return bool(value)
        raise self._wrong(value)


class Choice(Value[str]):
    """One text of a list."""

    kind = "str"
    choices: tuple[str, ...]

    def __init__(self, default: str, choices: Sequence[str], description: str) -> None:
        """Describe a choice.

        :param default: What a run takes if it is given none.
        :param choices: The texts to choose from.
        :param description: What the value does.
        :raises ValueError: If the choices are no list of texts, or the default
            is none of them.
        """
        if isinstance(choices, str) or not all(isinstance(one, str) for one in choices):
            raise ValueError(f"choices are a list of texts, not {choices!r}")
        self.choices = tuple(choices)
        super().__init__(default, description)

    def checked(self, value: object) -> str:
        if not isinstance(value, str):
            raise self._wrong(value)
        if value not in self.choices:
            raise ValueError(f"is one of {', '.join(self.choices)}, not {value!r}")
        return str(value)


class ToolView:
    """What a tool reads of a session.

    Every array is a new copy, so writing into it changes nothing.
    """

    def __init__(
        self,
        lines: NDArray[np.float64],
        image: NDArray[np.uint8],
        selected: int | None,
        layer: Callable[[str], NDArray[np.generic]],
        layers: Sequence[str] = (),
        parameters: Mapping[str, object] | None = None,
    ) -> None:
        """Show a session to a tool.

        :param lines: The lines, of shape (n, 6).
        :param image: The prepared image.
        :param selected: The selected line, ``None`` for none.
        :param layer: Gives a layer by its name.
        :param layers: The names of the layers there are.
        :param parameters: The values of the detector's parameters by name.
        """
        self._lines = lines
        self._image = image
        self._selected = selected
        self._selected_read = False
        self._layer = layer
        self._layers = tuple(layers)
        self._parameters = dict(parameters or {})

    @property
    def lines(self) -> NDArray[np.float64]:
        """The lines, (n, 6): x1, y1, x2, y2, normal_x and normal_y."""
        return self._lines.copy()

    @property
    def image(self) -> NDArray[np.uint8]:
        """The prepared image the lines were detected on."""
        return self._image.copy()

    @property
    def selected(self) -> int | None:
        """The row of the selected line, ``None`` for none."""
        self._selected_read = True
        return self._selected

    @property
    def selected_read(self) -> bool:
        """Whether :attr:`selected` has been read."""
        return self._selected_read

    @property
    def parameters(self) -> dict[str, object]:
        """The values of the detector's parameters by name."""
        return dict(self._parameters)

    @property
    def layers(self) -> tuple[str, ...]:
        """The names of the detector's layers."""
        return self._layers

    def layer(self, name: str) -> NDArray[np.generic]:
        """Get a layer of the detection.

        :param name: The name of one of the session's layers.
        :return: A copy of the layer.
        :raises AnalyzerError: If there is no such layer.
        """
        return np.array(self._layer(name))


class Lines:
    """The lines a tool returns."""

    def __init__(self, lines: ArrayLike) -> None:
        """Take lines as a copy of their own.

        :param lines: An array of shape (n, 6), x1, y1, x2, y2, normal_x and
            normal_y per line, or of shape (n, 4), the end points alone. A
            normal is perpendicular to its line and is brought to length 1. A
            line of end points alone runs from the first point to the second and
            gets the normal of the library's segment through them.
        :raises ValueError: If it is no such array of finite numbers, a normal,
            or a line of end points alone, has no finite length above 0, or a
            normal is not perpendicular to its line.
        """
        array = np.asarray(lines)
        if (
            array.ndim != 2
            or array.shape[1] not in (4, 6)
            or array.dtype.kind not in "iuf"
        ):
            raise ValueError(
                "lines are numbers of shape (n, 6) or (n, 4), not "
                f"{array.dtype} of shape {array.shape}"
            )
        values = array.astype(np.float64)
        if not np.isfinite(values).all():
            raise ValueError("lines are finite numbers")
        ends_only = values.shape[1] == 4
        with np.errstate(over="ignore"):
            across = values[:, 2:4] - values[:, :2] if ends_only else values[:, 4:]
            length = np.hypot(across[:, 0], across[:, 1])
        if not ((length > _MIN_LENGTH) & (length < math.inf)).all():
            what = "line of end points" if ends_only else "normal"
            raise ValueError(f"a {what} has a finite length above 0")
        if ends_only:
            segments = [
                le_geometry.LineSegment_f64.from_endpoints(*row)
                for row in values.tolist()
            ]
            normals = np.array(
                [(segment.normal_x, segment.normal_y) for segment in segments]
            ).reshape(-1, 2)
            values = np.hstack((values, normals))
        else:
            off = np.abs(length - 1.0) > _UNIT_TOLERANCE
            values[off, 4:] /= length[off, np.newaxis]
            with np.errstate(over="ignore", invalid="ignore"):
                along = values[:, 2:4] - values[:, :2]
                slant = np.abs(np.sum(along * values[:, 4:], axis=1))
                allowed = _SLANT_TOLERANCE * np.maximum(
                    np.hypot(along[:, 0], along[:, 1]), 1.0
                )
            if not (slant <= allowed).all():
                raise ValueError("a normal is perpendicular to its line")
        self._lines: NDArray[np.float64] = values

    @property
    def lines(self) -> NDArray[np.float64]:
        """The lines, (n, 6), a new copy."""
        return self._lines.copy()


#: What a run of a tool returns.
ToolReturn = Lines | ToolResult | Sequence[Lines | ToolResult] | None


def split(returned: object) -> tuple[Lines | None, tuple[ToolResult, ...]]:
    """Part what a tool returned into its lines and its other results.

    :param returned: What :meth:`Tool.run` gave.
    :return: The lines, ``None`` for none, and the other results in their order.
    :raises TypeError: If something else is returned.
    :raises ValueError: If it holds lines twice, too many results or too many
        bytes.
    """
    if returned is None:
        return None, ()
    listed = returned if isinstance(returned, (list, tuple)) else [returned]
    lines: Lines | None = None
    results: list[ToolResult] = []
    for one in listed:
        if isinstance(one, Lines):
            if lines is not None:
                raise ValueError("a tool returns Lines once")
            lines = one
        elif isinstance(one, ToolResult):
            results.append(one)
        else:
            raise TypeError(
                "a tool returns Lines, Table, Plot, Picture, Marks, a list of "
                f"them or None, not {type(one).__name__}"
            )
    if len(results) > MAX_RESULTS:
        raise ValueError(f"a tool returns at most {MAX_RESULTS} results")
    if sum(result.nbytes for result in results) > MAX_RESULT_BYTES:
        raise ValueError(f"results have at most {MAX_RESULT_BYTES} bytes together")
    return lines, tuple(results)


class Tool(abc.ABC):
    """The base class of a tool.

    A subclass sets :attr:`name`, declares its values as class attributes with
    :class:`Number`, :class:`Integer`, :class:`Flag` and :class:`Choice`, and
    defines :meth:`run`. A session runs a shallow copy of the tool, so what a
    run sets on itself does not stay; what it changes inside an object does.
    """

    #: The name a tool is listed and run by.
    name: str = ""
    #: The tab of a front end that holds its controls. The page of this package
    #: shows the built-in tools under Lines and every added one under Tools.
    tab: ClassVar[str] = "tools"
    #: What it does; the class's docstring if empty.
    description: str = ""
    #: Whether a front end runs it again when the selected line or the lines
    #: change. A following tool only shows things: it returns no lines.
    follows: ClassVar[bool] = False

    @abc.abstractmethod
    def run(self, view: ToolView) -> ToolReturn:
        """Work on the lines, or show something about them.

        ``self.<name>`` of a declared value gives the value of this run.

        :param view: What the session shows the tool.
        :return: The new :class:`Lines`, a :class:`~lsfm_analyzer.Table`,
            :class:`~lsfm_analyzer.Plot`, :class:`~lsfm_analyzer.Picture` or
            :class:`~lsfm_analyzer.Marks`, a list of these, or ``None`` to
            change and show nothing.
        """


class FlipNormals(Tool):
    """Give every line the opposite normal and swap its end points."""

    name = "Flip normals"
    tab = "lines"

    def run(self, view: ToolView) -> Lines:
        lines = view.lines[:, [2, 3, 0, 1, 4, 5]]
        lines[:, 4:] = -lines[:, 4:]
        return Lines(lines)


class FlipDirection(Tool):
    """Swap the end points of every line and keep its normal."""

    name = "Flip direction"
    tab = "lines"

    def run(self, view: ToolView) -> Lines:
        return Lines(view.lines[:, [2, 3, 0, 1, 4, 5]])


def _sobel(view: ToolView) -> le_imgproc.SobelGradient:
    """Compute the Sobel gradient of the prepared image.

    :param view: The session.
    :return: The gradient; a step of one gray value has the magnitude 4.
    """
    gradient = le_imgproc.SobelGradient()
    gradient.process(view.image)
    return gradient


def _magnitude(view: ToolView) -> NDArray[np.generic]:
    """Get the detector's gradient magnitude, else compute it.

    A detector's layer may hold the squared magnitude, so this serves only where
    the order of the values counts and not their size.

    :param view: The session.
    :return: The first of the detector's magnitude layers, else the magnitude
        of a Sobel gradient of the prepared image.
    """
    for name in _MAGNITUDES:
        if name in view.layers:
            return view.layer(name)
    return np.asarray(_sobel(view).magnitude())


#: The search methods of the position optimizer, in the order of
#: ``le_algorithm.PrecisionSearchStrategy``, and those this build has: BFGS and
#: conjugate gradient come with cppoptlib alone.
_SEARCHES = ("bfgs", "l-bfgs-b", "cg")
_BUILT_SEARCHES = (
    _SEARCHES if le_algorithm.line_optimizer_has_cppoptlib else ("l-bfgs-b",)
)


class OptimizePosition(Tool):
    """Move and turn lines to the highest mean gradient magnitude near them."""

    name = "Optimize position"
    tab = "lines"

    shift = Number(
        1.0,
        "How far a line may move along its normal, in pixels either way.",
        minimum=0.0,
        maximum=20.0,
    )
    rotation = Number(
        1.0,
        "How far a line may turn about its center, in degrees either way.",
        minimum=0.0,
        maximum=45.0,
    )
    interpolation = Choice(
        "bilinear",
        _INTERPOLATIONS,
        "How the gradient magnitude is read between the pixels. With the two "
        "nearest ones it changes in jumps, which seldom moves a line.",
    )
    search = Choice(
        _BUILT_SEARCHES[0],
        _BUILT_SEARCHES,
        "How the best position is searched: BFGS, box-constrained L-BFGS-B or "
        "conjugate gradient. BFGS and CG need bindings built with "
        "--//tools/bazel/features:cppoptlib=true; without it L-BFGS-B is the one.",
    )
    selected_only = Flag(False, "Optimize the selected line alone, not every line.")
    source = Choice(
        "sobel",
        ("sobel", "mag"),
        "What is maximized: the linear Sobel magnitude of the prepared image, or "
        "the detector's layer mag, which some detectors hold squared.",
    )
    auto_rotation = Flag(
        False,
        "Turn by at most atan(1 / floor(size / 2)) degrees, for the detector's "
        "gradient kernel size, in place of rotation.",
    )
    step = Number(
        1.0,
        "Pixels between two samples along a line.",
        minimum=0.1,
        maximum=1000.0,
    )
    points = Integer(
        0,
        "Samples along each line in place of one every step pixels, 0 for none.",
        minimum=0,
        maximum=10_000,
    )
    fast = Flag(False, "Sample at whole pixels, faster and slightly different.")
    stop = Choice(
        "delta",
        ("delta", "gradient"),
        "Stop where the value or the gradient changes less than stop_delta.",
    )
    stop_delta = Number(
        1e-7,
        "The change below which the optimizer stops.",
        minimum=1e-12,
        maximum=1.0,
    )
    max_iterations = Integer(
        0,
        "The most iterations per line, 0 for the library's own limit.",
        minimum=0,
        maximum=10_000,
    )

    def run(self, view: ToolView) -> Lines | None:
        lines = view.lines
        rows = range(len(lines))
        if self.selected_only:
            if view.selected is None:
                raise ValueError("no line is selected")
            rows = range(view.selected, view.selected + 1)
        if not rows:
            return None
        segments = [segment_of(lines[row]) for row in rows]
        rotation = self.rotation
        if self.auto_rotation:
            size = view.parameters.get("grad_kernel_size")
            if not isinstance(size, int) or size < 2:
                raise ValueError("the detector has no gradient kernel size")
            rotation = math.degrees(math.atan(1 / (size // 2)))
        optimizer = le_algorithm.PrecisionOptimize(
            {
                "search_range_d": self.shift,
                "search_range_r": rotation,
                "search_strategy": _SEARCHES.index(self.search),
                "interpolation": _INTERPOLATIONS.index(self.interpolation),
                "mean_param": float(self.points) if self.points else self.step,
                "use_sampled": self.points > 0,
                "use_fast": self.fast,
                "stop_strategy": int(self.stop == "gradient"),
                "stop_delta": self.stop_delta,
                "max_iterations": self.max_iterations,
            }
        )
        # not a detector's layer by default: the highest mean of a squared
        # magnitude can lie elsewhere
        if self.source == "sobel":
            magnitude = np.asarray(_sobel(view).magnitude())
        else:
            magnitude = view.layer(self.source)
            if magnitude.dtype != np.int32:
                magnitude = magnitude.astype(np.float32)
        _, optimized = optimizer.optimize_all(
            magnitude, [segment for segment, _ in segments]
        )
        for row, segment, (_, backwards) in zip(rows, optimized, segments):
            moved = row_of(segment, backwards)
            # a line that did not move keeps its row, bit for bit
            if not np.allclose(moved[:4], lines[row, :4], rtol=0.0, atol=1e-9):
                lines[row] = moved
        return Lines(lines)


class JoinBrokenLines(Tool):
    """Join nearly collinear lines, the pieces of a broken one."""

    name = "Join broken lines"
    tab = "lines"

    max_dist = Number(
        20.0,
        "The largest distance between an end of one line and an end of the "
        "other, in pixels.",
        minimum=0.01,
        maximum=1000.0,
    )
    angle_error = Number(
        5.0,
        "The largest angle between two lines, in degrees.",
        minimum=0.001,
        maximum=90.0,
    )
    distance_error = Number(
        3.0,
        "The largest distance of one line's middle from the other line, in pixels.",
        minimum=0.1,
        maximum=50.0,
    )
    parallel_error = Number(
        10.0,
        "The largest gap along the lines that is joined without the gradient, "
        "in pixels.",
        minimum=0.0,
        maximum=100.0,
    )
    merge = Choice(
        "endpoints",
        tuple(_MERGES),
        "What a joined line is: from one outermost end to the other, or the "
        "average of the two.",
    )
    use_gradient = Flag(
        False, "Join across a larger gap too where the gradient along it is strong."
    )
    accuracy = Number(
        2.0,
        "With the gradient: the pixels between two samples along a gap.",
        minimum=0.5,
        maximum=100.0,
    )
    threshold = Number(
        50.0,
        "With the gradient: the least mean Sobel magnitude of the prepared image "
        "along a gap; a step of one gray value has the magnitude 4.",
        minimum=0.0,
        maximum=1e9,
    )

    def run(self, view: ToolView) -> Lines | None:
        lines = view.lines
        if len(lines) < 2:
            return None
        segments = [segment_of(row)[0] for row in lines]
        optimizer = le_algorithm.LineContinuityOptimizer(
            self.max_dist,
            self.angle_error,
            self.distance_error,
            self.parallel_error,
            _MERGES[self.merge],
            self.accuracy,
            self.threshold,
        )
        if self.use_gradient:
            # not a detector's layer: some hold the squared magnitude
            magnitude = np.asarray(_sobel(view).magnitude())
            joined = optimizer.optimize(segments, magnitude)
        else:
            joined = optimizer.optimize(segments)
        if len(joined) == len(segments):
            return None

        def key(segment: le_geometry.LineSegment_f64) -> tuple[float, ...]:
            values = (segment.normal_x, segment.normal_y, segment.origin_dist)
            return (*values, segment.start, segment.end)

        # a line that was not joined keeps its row, end points in their order
        rows = {key(segment): row for segment, row in zip(segments, lines.tolist())}
        return Lines(
            np.reshape(
                [rows.get(key(one)) or row_of(one, False) for one in joined], (-1, 6)
            )
        )


class FilterBySignificance(Tool):
    """Keep the lines that noise would hardly give.

    A line's value is the negative decimal logarithm of its number of false
    alarms: the higher it is, the more significant is the line.
    """

    name = "Filter by significance"
    tab = "lines"

    measure = Choice(
        "contrast",
        ("contrast", "orientation"),
        "What a line is judged by: the smallest gradient magnitude along it, or "
        "how many gradients along it are square to it, all towards the same side.",
    )
    mode = Choice(
        "threshold",
        ("threshold", "best"),
        "Keep the lines at or above the threshold, or the count of best ones.",
    )
    threshold = Number(
        0.0,
        "With mode threshold: the least value kept; 0 allows one false alarm, "
        "1 a tenth of one.",
        minimum=-1e9,
        maximum=1e9,
    )
    count = Integer(
        50,
        "With mode best: how many lines are kept.",
        minimum=1,
        maximum=1_000_000,
    )
    tau = Number(
        22.5,
        "With measure orientation: how far a gradient may turn from the line's "
        "and still agree, in degrees.",
        minimum=0.1,
        maximum=180.0,
    )
    p = Number(
        0.125,
        "With measure orientation: how likely a gradient agrees by chance, "
        "tau / 180 to match the tolerance.",
        minimum=0.001,
        maximum=0.999,
    )

    def run(self, view: ToolView) -> Lines:
        lines = view.lines
        segments = [segment_of(row)[0] for row in lines]
        if self.measure == "contrast":
            values = le_algorithm.line_nfa_contrast(segments, _magnitude(view))
        else:
            if "gx" in view.layers and "gy" in view.layers:
                gx, gy = view.layer("gx"), view.layer("gy")
            else:
                gradient = _sobel(view)
                gx, gy = np.asarray(gradient.gx()), np.asarray(gradient.gy())
            # which side a normal points to differs between the detectors, so
            # the better of the two sides counts
            flipped = [segment.normal_flipped() for segment in segments]
            values = np.maximum(
                le_algorithm.line_nfa_orientation(segments, gx, gy, self.tau, self.p),
                le_algorithm.line_nfa_orientation(flipped, gx, gy, self.tau, self.p),
            ).tolist()
        significance = np.array(values, dtype=np.float64)
        if self.mode == "threshold":
            return Lines(lines[significance >= self.threshold])
        # among equal values the earlier line; the kept ones stay in their order
        best = np.argsort(-significance, kind="stable")[: self.count]
        return Lines(lines[np.sort(best)])


@dataclass(frozen=True)
class ToolParameter:
    """One value of a tool.

    :param name: The name to set it by.
    :param type: ``"float"``, ``"int"``, ``"bool"`` or ``"str"``.
    :param default: What a run takes if it is given none.
    :param description: What it does.
    :param minimum: The least value of a number, ``None`` for no limit.
    :param maximum: The largest value of a number, ``None`` for no limit.
    :param choices: The texts to choose from, ``None`` for no choice.
    """

    name: str
    type: str
    default: float | int | bool | str
    description: str
    minimum: float | int | None
    maximum: float | int | None
    choices: list[str] | None


@dataclass(frozen=True)
class ToolInfo:
    """One tool a session offers.

    :param name: The name to run it by.
    :param tab: The tab of a front end that holds its controls.
    :param description: What it does.
    :param parameters: Its values, in the order they are declared.
    :param follows: Whether it is run again when the selected line or the lines
        change, see :attr:`Tool.follows`.
    """

    name: str
    tab: str
    description: str
    parameters: list[ToolParameter]
    follows: bool = False


def declared(tool: type[Tool]) -> dict[str, Value[Any]]:
    """Collect the values a tool class declares, its base classes' first.

    :param tool: The class.
    :return: The descriptions by name, in the order they are declared.
    """
    found: dict[str, Value[Any]] = {}
    for base in reversed(tool.__mro__):
        for name, member in vars(base).items():
            if isinstance(member, Value):
                found[name] = member
            else:  # a subclass may take a value away
                found.pop(name, None)
    return found


def describe(tool: Tool) -> ToolInfo:
    """Tell what a session lists of a tool.

    :param tool: The tool.
    :return: Its name, tab, description and values.
    """
    kind = type(tool)
    parameters = [
        ToolParameter(
            name,
            value.kind,
            value.default,
            value.description,
            value.minimum,
            value.maximum,
            None if value.choices is None else list(value.choices),
        )
        for name, value in declared(kind).items()
    ]
    description = tool.description or inspect.cleandoc(kind.__doc__ or "")
    return ToolInfo(tool.name, tool.tab, description, parameters, bool(kind.follows))
