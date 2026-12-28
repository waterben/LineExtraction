"""What a tool shows besides lines: a table, a plot, a picture and marks.

A tool returns these from :meth:`~lsfm_analyzer.Tool.run`. They are data: a
front end draws them. Each takes copies of what it is given, checks its size
and hands out copies. The module needs ``numpy`` alone.

Usage::

    from lsfm_analyzer import Marks, Picture, Plot, Series, Table

    Table({"line": [0, 1], "length": [31.0, 12.5]}, title="Lengths")
    Plot(Series([0, 1, 2], [3, 1, 2], name="count", style="bars"), x_label="bin")
    Picture(gray_uint8_array, title="Magnitude")
    Marks(points=[[10, 20]], segments=[[0, 0, 5, 5]], labels=[(10, 20, "start")])

Positions are pixels of the prepared image, as those of the lines.
"""

from __future__ import annotations

import math
import re
from collections.abc import Iterable, Mapping, Sequence
from typing import ClassVar

import numpy as np
from numpy.typing import ArrayLike, NDArray

#: The most characters of a title, a name or a label.
MAX_NAME = 200

#: The most columns and rows of a table, and characters of all its texts.
MAX_TABLE_COLUMNS = 32
MAX_TABLE_ROWS = 50_000
MAX_TABLE_TEXT = 1_000_000

#: The most series of a plot, and points of all of them.
MAX_PLOT_SERIES = 16
MAX_PLOT_POINTS = 100_000

#: The most bytes of a picture's pixels.
MAX_PICTURE_BYTES = 16 * 1024 * 1024

#: The most points and segments of marks together, and the most labels.
MAX_MARKS = 100_000
MAX_LABELS = 1_000

#: How a series of a plot is drawn.
PLOT_STYLES = ("line", "points", "bars")

_COLOR = re.compile(r"#[0-9a-fA-F]{6}")


def _name(what: str, value: object) -> str:
    if not isinstance(value, str):
        raise ValueError(f"{what} is a text, not {type(value).__name__}")
    if len(value) > MAX_NAME:
        raise ValueError(f"{what} has at most {MAX_NAME} characters")
    return str(value)


def _numbers(what: str, values: ArrayLike, limit: int) -> NDArray[np.float64]:
    """Copy a list of numbers, at most ``limit`` of them."""
    array = np.asarray(values)
    # an empty list has no type of its own
    if array.ndim != 1 or (array.size and array.dtype.kind not in "iuf"):
        raise ValueError(f"{what} is a list of numbers")
    if len(array) > limit:
        raise ValueError(f"{what} has at most {limit} values, not {len(array)}")
    return np.array(array, dtype=np.float64)


class Table:
    """Named columns of equal length, each of numbers or of texts."""

    kind: ClassVar[str] = "table"

    def __init__(self, columns: Mapping[str, ArrayLike], *, title: str = "") -> None:
        """Take the columns, in their order.

        :param columns: The columns by name, each a list or array of numbers or
            of texts, all of one length.
        :param title: What the table shows.
        :raises ValueError: If there is no column, the columns are no such
            lists, or there are too many columns, rows or characters.
        """
        self._title = _name("a title", title)
        given: object = columns  # a tool may hand in anything
        if not isinstance(given, Mapping) or not given:
            raise ValueError("a table takes a mapping of at least one column")
        if len(columns) > MAX_TABLE_COLUMNS:
            raise ValueError(f"a table has at most {MAX_TABLE_COLUMNS} columns")
        self._columns: dict[str, NDArray[np.float64] | tuple[str, ...]] = {}
        characters = 0
        lengths = set()
        for key, values in columns.items():
            name = _name("a column's name", key)
            array = np.asarray(values)
            if array.ndim != 1:
                raise ValueError(f"column {name} is a list of numbers or texts")
            if len(array) > MAX_TABLE_ROWS:
                raise ValueError(f"a table has at most {MAX_TABLE_ROWS} rows")
            lengths.add(len(array))
            if not array.size or array.dtype.kind in "iuf":
                self._columns[name] = np.array(array, dtype=np.float64)
                continue
            # as given: numpy turns a number among texts into a text
            items = values.tolist() if isinstance(values, np.ndarray) else values
            texts = tuple(items)  # type: ignore[arg-type]
            if not all(isinstance(one, str) for one in texts):
                raise ValueError(f"column {name} is a list of numbers or texts")
            characters += sum(map(len, texts))
            if characters > MAX_TABLE_TEXT:
                raise ValueError(
                    f"a table's texts have at most {MAX_TABLE_TEXT} characters"
                )
            self._columns[name] = tuple(str(one) for one in texts)
        if len(lengths) != 1:
            raise ValueError("the columns of a table have one length")
        self._nbytes = characters + sum(
            column.nbytes
            for column in self._columns.values()
            if isinstance(column, np.ndarray)
        )

    @property
    def title(self) -> str:
        """What the table shows."""
        return self._title

    @property
    def columns(self) -> dict[str, NDArray[np.float64] | list[str]]:
        """The columns by name, numbers as float64, all new copies."""
        return {
            name: column.copy() if isinstance(column, np.ndarray) else list(column)
            for name, column in self._columns.items()
        }

    @property
    def nbytes(self) -> int:
        """The bytes of the numbers and the characters of the texts."""
        return self._nbytes


class Series:
    """The points of one series of a plot."""

    def __init__(
        self,
        x: ArrayLike,
        y: ArrayLike,
        *,
        name: str = "",
        style: str = "line",
    ) -> None:
        """Take the points as copies.

        :param x: The places along the horizontal axis.
        :param y: A value for each of them; NaN leaves a gap.
        :param name: The series' name in a legend.
        :param style: ``"line"``, ``"points"`` or ``"bars"``.
        :raises ValueError: If they are no two lists of numbers of one length,
            a number is infinite, there are too many or the style is none.
        """
        self._name = _name("a series' name", name)
        if style not in PLOT_STYLES:
            raise ValueError(
                f"a style is one of {', '.join(PLOT_STYLES)}, not {style!r}"
            )
        self._style = str(style)
        self._x = _numbers("x", x, MAX_PLOT_POINTS)
        self._y = _numbers("y", y, MAX_PLOT_POINTS)
        if len(self._x) != len(self._y):
            raise ValueError("x and y have one length")
        if np.isinf(self._x).any() or np.isinf(self._y).any():
            raise ValueError("x and y are not infinite")

    @property
    def name(self) -> str:
        """The series' name."""
        return self._name

    @property
    def style(self) -> str:
        """How it is drawn."""
        return self._style

    @property
    def x(self) -> NDArray[np.float64]:
        """The places, a new copy."""
        return self._x.copy()

    @property
    def y(self) -> NDArray[np.float64]:
        """The values, a new copy."""
        return self._y.copy()

    def __len__(self) -> int:
        return len(self._x)


class Plot:
    """Series of points over two axes."""

    kind: ClassVar[str] = "plot"

    def __init__(
        self,
        series: Series | Iterable[Series],
        *,
        title: str = "",
        x_label: str = "",
        y_label: str = "",
    ) -> None:
        """Take one series or several.

        :param series: A series, or a list of them.
        :param title: What the plot shows.
        :param x_label: The name of the horizontal axis.
        :param y_label: The name of the vertical axis.
        :raises ValueError: If there is no series, too many of them or of their
            points, or something else among them.
        """
        self._title = _name("a title", title)
        self._x_label = _name("a label", x_label)
        self._y_label = _name("a label", y_label)
        listed = (series,) if isinstance(series, Series) else tuple(series)
        if not listed or not all(isinstance(one, Series) for one in listed):
            raise ValueError("a plot takes a Series or a list of at least one")
        if len(listed) > MAX_PLOT_SERIES:
            raise ValueError(f"a plot has at most {MAX_PLOT_SERIES} series")
        if sum(map(len, listed)) > MAX_PLOT_POINTS:
            raise ValueError(f"a plot has at most {MAX_PLOT_POINTS} points")
        self._series = listed

    @property
    def title(self) -> str:
        """What the plot shows."""
        return self._title

    @property
    def x_label(self) -> str:
        """The name of the horizontal axis."""
        return self._x_label

    @property
    def y_label(self) -> str:
        """The name of the vertical axis."""
        return self._y_label

    @property
    def series(self) -> tuple[Series, ...]:
        """The series in their order."""
        return self._series

    @property
    def nbytes(self) -> int:
        """The bytes of the points."""
        return 16 * sum(map(len, self._series))


class Picture:
    """An 8-bit image of its own, such as a map a tool computes."""

    kind: ClassVar[str] = "picture"

    def __init__(self, pixels: NDArray[np.uint8], *, title: str = "") -> None:
        """Take the pixels as a copy.

        :param pixels: Gray values of shape (h, w) or RGB of shape (h, w, 3), 8
            bit; ``le_imgproc.to_display`` maps other values to them.
        :param title: What the picture shows.
        :raises ValueError: If it is no such array, it has no pixel or too many.
        """
        self._title = _name("a title", title)
        array = np.asarray(pixels)
        color = array.ndim == 3 and array.shape[2] == 3
        if array.dtype != np.uint8 or not (array.ndim == 2 or color) or not array.size:
            raise ValueError(
                "a picture is 8 bit, of shape (h, w) or (h, w, 3), not "
                f"{array.dtype} of shape {array.shape}"
            )
        if array.nbytes > MAX_PICTURE_BYTES:
            raise ValueError(f"a picture has at most {MAX_PICTURE_BYTES} bytes")
        self._pixels = np.array(array, dtype=np.uint8)

    @property
    def title(self) -> str:
        """What the picture shows."""
        return self._title

    @property
    def pixels(self) -> NDArray[np.uint8]:
        """The pixels, a new copy."""
        return self._pixels.copy()

    @property
    def nbytes(self) -> int:
        """The bytes of the pixels."""
        return self._pixels.nbytes


def _places(what: str, values: ArrayLike | None, width: int) -> NDArray[np.float64]:
    """Copy rows of ``width`` finite numbers, none for ``None``."""
    array = np.asarray([] if values is None else values)
    if not array.size:
        return np.empty((0, width), dtype=np.float64)
    if array.ndim != 2 or array.shape[1] != width or array.dtype.kind not in "iuf":
        raise ValueError(f"{what} are numbers of shape (n, {width})")
    if len(array) > MAX_MARKS:
        raise ValueError(f"marks have at most {MAX_MARKS} points and segments")
    rows = np.array(array, dtype=np.float64)
    if not np.isfinite(rows).all():
        raise ValueError(f"{what} are finite numbers")
    return rows


class Marks:
    """Points, segments and texts to draw on the image."""

    kind: ClassVar[str] = "marks"

    def __init__(
        self,
        *,
        points: ArrayLike | None = None,
        segments: ArrayLike | None = None,
        labels: Sequence[tuple[float, float, str]] = (),
        color: str | None = None,
        title: str = "",
    ) -> None:
        """Take the marks as copies; with none of them, nothing is drawn.

        :param points: x and y per point, shape (n, 2).
        :param segments: x1, y1, x2 and y2 per segment, shape (n, 4).
        :param labels: x, y and a text each.
        :param color: ``"#rrggbb"``, ``None`` for the front end's own.
        :param title: What the marks show.
        :raises ValueError: If they are no such values, not finite or too many.
        """
        self._title = _name("a title", title)
        given: object = color  # a tool may hand in anything
        if given is not None and not (
            isinstance(given, str) and _COLOR.fullmatch(given)
        ):
            raise ValueError(f"a color is #rrggbb, not {color!r}")
        self._color = color
        self._points = _places("points", points, 2)
        self._segments = _places("segments", segments, 4)
        if len(self._points) + len(self._segments) > MAX_MARKS:
            raise ValueError(f"marks have at most {MAX_MARKS} points and segments")
        if len(labels) > MAX_LABELS:
            raise ValueError(f"marks have at most {MAX_LABELS} labels")
        listed = []
        for label in labels:
            try:
                x, y, text = label
                place = float(x), float(y)
            except (TypeError, ValueError, OverflowError) as error:
                raise ValueError(f"a label is (x, y, text), not {label!r}") from error
            if not all(map(math.isfinite, place)):
                raise ValueError("a label's place is finite")
            listed.append((*place, _name("a label", text)))
        self._labels = tuple(listed)

    @property
    def title(self) -> str:
        """What the marks show."""
        return self._title

    @property
    def color(self) -> str | None:
        """``"#rrggbb"``, ``None`` for the front end's own."""
        return self._color

    @property
    def points(self) -> NDArray[np.float64]:
        """The points, (n, 2), a new copy."""
        return self._points.copy()

    @property
    def segments(self) -> NDArray[np.float64]:
        """The segments, (n, 4), a new copy."""
        return self._segments.copy()

    @property
    def labels(self) -> tuple[tuple[float, float, str], ...]:
        """The texts and their places."""
        return self._labels

    @property
    def nbytes(self) -> int:
        """The bytes of the places and the characters of the texts."""
        texts = sum(len(text) + 16 for _, _, text in self._labels)
        return self._points.nbytes + self._segments.nbytes + texts


#: Everything a tool shows besides lines.
ToolResult = Table | Plot | Picture | Marks
