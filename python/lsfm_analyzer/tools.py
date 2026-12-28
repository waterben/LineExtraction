"""Tools that work on the lines of a session.

A tool is a Python class. It reads a view of the session and returns new lines,
which the session makes one step of. It never draws: a front end builds its
controls from the descriptions of its values. The module needs ``numpy`` and
the ``le_geometry`` binding.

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
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Any, ClassVar, Self, overload

import numpy as np
from numpy.typing import ArrayLike, NDArray

import le_geometry

#: A line or a normal of at most this length has no direction.
_MIN_LENGTH = 1e-9

#: A normal this close to length 1 is kept as it is, bit for bit.
_UNIT_TOLERANCE = 1e-12

#: How far a normal may lean along its line, as a share of the line's length.
_SLANT_TOLERANCE = 1e-6

#: The attributes of a tool that no value may take the name of.
_RESERVED = ("name", "tab", "description", "run")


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
    ) -> None:
        """Show a session to a tool.

        :param lines: The lines, of shape (n, 6).
        :param image: The prepared image.
        :param selected: The selected line, ``None`` for none.
        :param layer: Gives a layer by its name.
        """
        self._lines = lines
        self._image = image
        self._selected = selected
        self._layer = layer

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
        return self._selected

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

    @abc.abstractmethod
    def run(self, view: ToolView) -> Lines | None:
        """Work on the lines.

        ``self.<name>`` of a declared value gives the value of this run.

        :param view: What the session shows the tool.
        :return: The new lines, ``None`` to change nothing.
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
    """

    name: str
    tab: str
    description: str
    parameters: list[ToolParameter]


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
    return ToolInfo(tool.name, tool.tab, description, parameters)
