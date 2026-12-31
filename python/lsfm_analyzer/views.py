"""The parts of the Line Analyzer on their own, as notebook widgets.

A view shows a session in the kernel, or numbers it is handed and then needs
none; a panel changes a session. :class:`MatchesView` and :class:`Lines3DView`
show a :class:`~lsfm_analyzer.Pair` of pictures. Parts of one session follow it; ``follow`` links
a part's selected line to another's, marks in the lines where a profile's
cross-section lies and draws in them what an evaluation or a tool shows.

Usage::

    from lsfm_analyzer import Session
    from lsfm_analyzer.views import LineView, ProfileView, SurfaceView

    session = Session("LsdEL")
    session.load_image(Path("resources/windmill.jpg").read_bytes())

    lines = LineView(session)
    surface = SurfaceView(session, follow=lines)  # the line selected there
    profile = ProfileView(session, follow=lines, full=True)
    ipywidgets.VBox([ipywidgets.HBox([lines, surface]), profile])

    LineView(image, segments)  # your own picture and lines, without a session

    ToolPanel(session, tools=["Optimize position"], follow=lines)  # one tool alone
    EvaluationView(session, follow=lines)  # ground truth, drawn in the lines

    matches = MatchesView(pair)  # a Pair: its two pictures and their matches
    Lines3DView(pair, follow=matches)  # the 3D lines, with the same selection
"""

from __future__ import annotations

import contextlib
import os
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import numpy as np
import traitlets
from numpy.typing import ArrayLike, NDArray

from lsfm_analyzer.installed import add_installed_tools
from lsfm_analyzer.pair import Pair
from lsfm_analyzer.session import AnalyzerError, QualitySurface, Session
from lsfm_analyzer.widget import SessionWidget, picture_of

__all__ = [
    "DetectorPanel",
    "EvaluationView",
    "LineTable",
    "LineView",
    "Lines3DView",
    "MatchesView",
    "ProfileView",
    "SurfaceView",
    "ToolPanel",
]


class _View(SessionWidget):
    """One view on its own, of a session or of numbers.

    :ivar height: The height of the view in CSS pixels.
    """

    #: Which view the front end shows.
    _part = traitlets.Unicode().tag(sync=True)
    #: The layer shown, "image" or the name of one of the detector's.
    layer = traitlets.Unicode("image").tag(sync=True)
    height = traitlets.Int().tag(sync=True)
    #: The numbers of a view without a session.
    data = traitlets.Dict().tag(sync=True)
    #: Where a profile's cross-section lies in the image, x1, y1, x2, y2.
    mark = traitlets.List(traitlets.Float()).tag(sync=True)
    #: What an evaluation draws over the picture, as the front end holds it.
    overlay = traitlets.Dict().tag(sync=True)
    #: What the tools of a panel draw over the picture, the same way.
    marks = traitlets.Dict().tag(sync=True)

    def __init__(
        self,
        part: str,
        session: Session | None,
        *,
        follow: _View | None,
        layer: str,
        height: int,
        data: dict[str, Any] | None = None,
    ) -> None:
        if follow is not None:
            if session is None or follow.session_or_none is not session:
                raise ValueError("follow takes a view of the same session")
        if session is not None:
            self._open(session)
        super().__init__(_part=part, layer=layer, height=height, data=data or {})
        self._shown = session
        self._links: list[traitlets.link] = []
        if session is not None:
            self._serve(session)
        if follow is not None:
            for name in ("selected", "layer", "mark", "overlay", "marks"):
                self._links.append(traitlets.link((follow, name), (self, name)))

    @staticmethod
    def _open(session: Session) -> None:
        """Detect where a session has an image and no lines, once for all views."""
        with contextlib.suppress(AnalyzerError):  # no image, or it is refused
            _ = session.prepared_image
            if session.lines is None:
                session.detect()

    @property
    def session_or_none(self) -> Session | None:
        """The session the view shows, ``None`` for a view of numbers."""
        return self._shown

    @property
    def session(self) -> Session:
        """The session the view shows and changes.

        :raises ValueError: For a view of numbers.
        """
        if self._shown is None:
            raise ValueError("this view has no session")
        return self._shown

    def close(self) -> None:
        """Close the view and its links; the session stays as it is."""
        links, self._links = getattr(self, "_links", []), []
        for link in links:
            link.unlink()
        super().close()

    def refresh(self) -> None:
        """Let the view read its session anew and drop the selection."""
        if self._shown is not None:
            super().refresh()

    def _still(self) -> str | None:
        return None


class _LinesView(_View):
    """A part that shows lines, of a session or of numbers."""

    @property
    def lines(self) -> NDArray[np.float64] | None:
        """The lines shown, ``(n, 6)``; set them for a view of numbers."""
        if self.session_or_none is not None:
            return super().lines
        return np.frombuffer(self.data["lines"], dtype="<f8").reshape(-1, 6).copy()

    @lines.setter
    def lines(self, value: ArrayLike) -> None:
        if self.session_or_none is not None:
            raise ValueError("a session has its own lines")
        self.selected = -1
        self.data = {**self.data, "lines": _rows(value).tobytes()}


class LineView(_LinesView):
    """An image or a layer with its lines, which a person selects and drags.

    Of a session, a drag is a step that ``undo`` takes back, and :attr:`lines`
    are the session's. Of numbers, :attr:`lines` can be set and a drag does
    nothing.

    :ivar arrows: Whether gradient arrows are drawn over the image.
    """

    arrows = traitlets.Bool(False).tag(sync=True)

    def __init__(
        self,
        source: Session
        | str
        | os.PathLike[str]
        | bytes
        | bytearray
        | memoryview
        | NDArray[np.uint8],
        lines: ArrayLike | None = None,
        *,
        follow: _View | None = None,
        layer: str = "image",
        arrows: bool = False,
        height: int = 480,
    ) -> None:
        """Make the view.

        :param source: A session, or an image as :meth:`Session.load_image`
            takes it (a path too), shown as it is with ``lines``.
        :param lines: The lines to show over an image: ``(n, 6)`` rows of x1,
            y1, x2, y2 and a normal, or ``(n, 4)``, whose normals are those of
            the direction. Not with a session.
        :param follow: A view of the same session, whose selected line and layer
            this one shows.
        :param layer: The layer to show, of a session.
        :param arrows: Draw gradient arrows, of a session.
        :param height: The height in CSS pixels.
        :raises ValueError: If lines come with a session, or an image without
            lines, or ``follow`` is of another session.
        :raises AnalyzerError: If the image is refused.
        """
        if isinstance(source, Session):
            if lines is not None:
                raise ValueError("a session has its own lines")
            session: Session | None = source
            data = None
        else:
            if lines is None:
                raise ValueError("an image comes with its lines")
            session = None
            data = _picture_data(_gray(source), lines)
        super().__init__(
            "lines", session, follow=follow, layer=layer, height=height, data=data
        )
        self.arrows = arrows

    def _still(self) -> str | None:
        if self.session_or_none is None:
            image = self.data["image"]
            pixels = np.frombuffer(image["pixels"], dtype=np.uint8)
            shape = (image["height"], image["width"])
            return picture_of(pixels.reshape(shape), self.lines)
        return SessionWidget._still(self)


class SurfaceView(_View):
    """The quality surface of the selected line, which a person turns."""

    def __init__(
        self,
        source: Session | QualitySurface | ArrayLike,
        *,
        follow: _View | None = None,
        shift: float = 1.0,
        rotation: float = 1.0,
        height: int = 320,
    ) -> None:
        """Make the view.

        :param source: A session, whose selected line the surface is of, or a
            surface: a :class:`QualitySurface` or a square grid of values, rows
            of rotations and columns of shifts.
        :param follow: A view of the same session, whose selected line this one
            shows.
        :param shift: The shifts of a surface's grid run from minus to plus
            this, in pixels. A session's view has its own control.
        :param rotation: The same for the rotations, in degrees.
        :param height: The height in CSS pixels.
        :raises ValueError: If ``follow`` is of another session, or the grid is
            not square.
        """
        data: dict[str, Any] | None = None
        session: Session | None = None
        if isinstance(source, Session):
            session = source
        else:
            data = _surface_data(source, shift, rotation)
        super().__init__(
            "surface", session, follow=follow, layer="image", height=height, data=data
        )


class ProfileView(_View):
    """The profile across the selected line and, in full, the values along it.

    :ivar full: Whether the values along the line and a cross-section at one
        position of it are drawn too.
    """

    full = traitlets.Bool(False).tag(sync=True)

    def __init__(
        self,
        source: Session | ArrayLike,
        *,
        offsets: ArrayLike | None = None,
        deviation: ArrayLike | None = None,
        along: ArrayLike | None = None,
        follow: _View | None = None,
        full: bool = False,
        height: int | None = None,
    ) -> None:
        """Make the view.

        :param source: A session, whose selected line the profile is of, or the
            mean of a profile, one value per offset.
        :param offsets: The sideways offsets of a profile's values in pixels,
            increasing, by default one pixel apart around 0.
        :param deviation: The standard deviations, by default none.
        :param along: Values along the line, one pixel apart.
        :param follow: A view of the same session, whose selected line this one
            shows, and in whose lines the cross-section is marked.
        :param full: Draw the values along the line too, of a session.
        :param height: The height in CSS pixels, by default 240, and 420 with
            the values along the line.
        :raises ValueError: If numbers come with a session, their lengths
            differ, or ``follow`` is of another session.
        """
        data: dict[str, Any] | None = None
        session: Session | None = None
        if isinstance(source, Session):
            if not (offsets is None and deviation is None and along is None):
                raise ValueError("a session samples its own profile")
            session = source
        else:
            data = _profile_data(source, offsets, deviation, along)
        super().__init__(
            "profile",
            session,
            follow=follow,
            layer="image",
            height=height or (420 if full or along is not None else 240),
            data=data,
        )
        self.full = full


class LineTable(_LinesView):
    """The lines as a table, whose rows select them.

    Of a session the table follows it; of numbers, :attr:`lines` can be set.
    """

    def __init__(
        self,
        source: Session | ArrayLike,
        *,
        follow: _View | None = None,
        height: int = 300,
    ) -> None:
        """Make the table.

        :param source: A session, or lines of your own: ``(n, 6)`` rows of x1,
            y1, x2, y2 and a normal, or ``(n, 4)``.
        :param follow: A part of the same session, whose selected line this one
            shows.
        :param height: The height in CSS pixels.
        :raises ValueError: If the lines are no rows of 4 or 6, or ``follow`` is
            of another session.
        """
        data: dict[str, Any] | None = None
        session: Session | None = None
        if isinstance(source, Session):
            session = source
        else:
            data = {"lines": _rows(source).astype("<f8").tobytes()}
        super().__init__(
            "table", session, follow=follow, layer="image", height=height, data=data
        )


class _Panel(_View):
    """A panel, which changes a session and so takes no numbers."""

    def __init__(
        self,
        part: str,
        session: Session,
        *,
        follow: _View | None,
        height: int,
    ) -> None:
        if not isinstance(session, Session):
            raise ValueError("a panel works on a session")
        super().__init__(
            part, session, follow=follow, layer="image", height=height, data=None
        )


class DetectorPanel(_Panel):
    """The preprocessing and the detector with its preset, profile and parameters.

    A change detects again, and the other parts of the session show the lines.
    """

    def __init__(
        self,
        session: Session,
        *,
        follow: _View | None = None,
        height: int = 560,
    ) -> None:
        """Make the panel.

        :param session: The session to change.
        :param follow: A part of the same session, whose selected line this one
            shares.
        :param height: The height in CSS pixels.
        :raises ValueError: If ``follow`` is of another session.
        """
        super().__init__("detector", session, follow=follow, height=height)


class ToolPanel(_Panel):
    """The forms of a session's tools, of all of them or of the named ones.

    A run is a step that **Undo** takes back, and works on the selected line
    where the tool asks for it. What a tool shows is in the panel, and its marks
    are drawn by the line views that follow it, or that it follows. The tools that installed packages declare are
    added to the session.
    """

    #: The names of the tools shown, all of them where empty.
    tools = traitlets.List(traitlets.Unicode()).tag(sync=True)

    def __init__(
        self,
        session: Session,
        *,
        tools: Sequence[str] | None = None,
        follow: _View | None = None,
        height: int = 360,
    ) -> None:
        """Make the panel.

        :param session: The session to work on.
        :param tools: The names of the tools to show, such as ``["Optimize
            position"]``, by default all of them.
        :param follow: A part of the same session, whose selected line the tools
            work on.
        :param height: The height in CSS pixels.
        :raises ValueError: If a name is no tool of the session, or ``follow``
            is of another session.
        """
        add_installed_tools(session)
        names = [] if tools is None else list(tools)
        known = {info.name for info in session.tools()}
        unknown = [name for name in names if name not in known]
        if unknown:
            raise ValueError(f"the session has no tool {', '.join(unknown)}")
        super().__init__("tools", session, follow=follow, height=height)
        self.tools = names


class EvaluationView(_Panel):
    """The ground truth of a session, the scores and the inspector.

    The truth lines and the colors are drawn by the line views that follow this
    one, or that this one follows. A truth line is chosen in the list.
    """

    def __init__(
        self,
        session: Session,
        *,
        follow: _View | None = None,
        height: int = 560,
    ) -> None:
        """Make the view.

        :param session: The session to evaluate.
        :param follow: A part of the same session, such as the lines, which then
            draw the ground truth.
        :param height: The height in CSS pixels.
        :raises ValueError: If ``follow`` is of another session.
        """
        super().__init__("evaluation", session, follow=follow, height=height)


class _PairView(SessionWidget):
    """A view of both pictures of a pair and of what lies between them.

    :ivar selected: The selected line of the left picture, -1 for none.
    :ivar selected_right: That of the right picture, -1 for none.
    :ivar height: The height of the view in CSS pixels.
    """

    _part = traitlets.Unicode().tag(sync=True)
    selected_right = traitlets.Int(-1).tag(sync=True)
    height = traitlets.Int().tag(sync=True)

    def __init__(
        self, part: str, pair: Pair, *, follow: _PairView | None, height: int
    ) -> None:
        if not isinstance(pair, Pair):
            raise ValueError(f"this view shows a Pair, not {type(pair).__name__}")
        if follow is not None and follow.pair is not pair:
            raise ValueError("follow takes a view of the same pair")
        for session in (pair.left, pair.right):
            _View._open(session)
        super().__init__(_part=part, height=height)
        self._shown = pair
        self._links: list[traitlets.link] = []
        self._serve(pair.left, pair)
        if follow is not None:
            for name in ("selected", "selected_right"):
                self._links.append(traitlets.link((follow, name), (self, name)))

    @property
    def pair(self) -> Pair:
        """The pair the view shows and changes."""
        return self._shown

    def close(self) -> None:
        """Close the view and its links; the pair stays as it is."""
        links, self._links = getattr(self, "_links", []), []
        for link in links:
            link.unlink()
        super().close()

    def _drop_selection(self, side: str | None) -> None:
        if side == "right":
            self.selected_right = -1
        else:
            self.selected = -1


class MatchesView(_PairView):
    """The two pictures side by side with their matched lines.

    A person selects a line and sees its partner, matches, joins two lines or
    removes a match, and loads a picture into either side.
    """

    def __init__(
        self, pair: Pair, *, follow: _PairView | None = None, height: int = 520
    ) -> None:
        """Make the view.

        :param pair: The pair to show and change.
        :param follow: A view of the same pair, whose selected lines this one
            shows.
        :param height: The height in CSS pixels.
        :raises ValueError: If it is no pair, or ``follow`` is of another one.
        """
        super().__init__("matches", pair, follow=follow, height=height)


class Lines3DView(_PairView):
    """The 3D lines of a pair's matches, which a person turns and zooms.

    The calibration is set here too, and a selected 3D line is the selected
    match.
    """

    def __init__(
        self, pair: Pair, *, follow: _PairView | None = None, height: int = 480
    ) -> None:
        """Make the view.

        :param pair: The pair to show and change.
        :param follow: A view of the same pair, whose selected lines this one
            shows.
        :param height: The height in CSS pixels.
        :raises ValueError: If it is no pair, or ``follow`` is of another one.
        """
        super().__init__("lines3d", pair, follow=follow, height=height)


def _gray(
    source: str | os.PathLike[str] | bytes | bytearray | memoryview | NDArray[np.uint8],
) -> NDArray[np.uint8]:
    """The gray values of an image, as a session reads it."""
    session = Session()
    if isinstance(source, (str, os.PathLike)):
        source = Path(source).read_bytes()
    session.load_image(source)
    return session.image


def _rows(lines: ArrayLike) -> NDArray[np.float64]:
    """Lines as ``(n, 6)`` rows, the normals added where the rows lack them."""
    rows = np.asarray(lines, dtype=np.float64)
    if rows.size == 0:
        return np.zeros((0, 6))
    if rows.ndim != 2 or rows.shape[1] not in (4, 6):
        raise ValueError(f"lines are (n, 4) or (n, 6), not {rows.shape}")
    if rows.shape[1] == 6:
        return np.ascontiguousarray(rows)
    across = np.column_stack([rows[:, 1] - rows[:, 3], rows[:, 2] - rows[:, 0]])
    length = np.hypot(across[:, 0], across[:, 1])
    normals = across / np.where(length == 0, 1.0, length)[:, None]
    return np.column_stack([rows, normals])


def _picture_data(image: NDArray[np.uint8], lines: ArrayLike) -> dict[str, Any]:
    """An image and lines as the front end takes them."""
    height, width = image.shape
    return {
        "image": {"pixels": image.tobytes(), "width": width, "height": height},
        "lines": _rows(lines).astype("<f8").tobytes(),
    }


def _surface_data(
    source: QualitySurface | ArrayLike, shift: float, rotation: float
) -> dict[str, Any]:
    """A surface's grid and marks as the front end takes them."""
    surface = source if isinstance(source, QualitySurface) else None
    values = np.asarray(
        surface.values if surface is not None else source, dtype=np.float64
    )
    if values.ndim != 2 or values.shape[0] != values.shape[1] or len(values) < 2:
        raise ValueError(f"a surface is a square grid, not {values.shape}")
    data: dict[str, Any] = {
        "values": values.astype("<f8").tobytes(),
        "shift": float(shift),
        "rotation": float(rotation),
    }
    if surface is not None:
        data.update(
            value=surface.value,
            bestShift=surface.best_shift,
            bestRotation=surface.best_rotation,
            bestValue=surface.best_value,
        )
    return data


def _profile_data(
    mean: ArrayLike,
    offsets: ArrayLike | None,
    deviation: ArrayLike | None,
    along: ArrayLike | None,
) -> dict[str, Any]:
    """A profile's numbers as the front end takes them."""
    values = np.asarray(mean, dtype=np.float64)
    if values.ndim != 1 or len(values) < 2:
        raise ValueError(f"a mean is a row of at least 2 values, not {values.shape}")
    rows = {
        "mean": values,
        "offsets": np.arange(len(values)) - (len(values) - 1) / 2
        if offsets is None
        else np.asarray(offsets, dtype=np.float64),
        "deviation": np.zeros_like(values)
        if deviation is None
        else np.asarray(deviation, dtype=np.float64),
    }
    for name, row in rows.items():
        if row.shape != values.shape:
            raise ValueError(f"{name} has one value per offset of the mean")
    if not np.all(np.diff(rows["offsets"]) > 0):
        raise ValueError("offsets increase from one value to the next")
    data: dict[str, Any] = {
        name: row.astype("<f8").tobytes() for name, row in rows.items()
    }
    if along is not None:
        line = np.asarray(along, dtype=np.float64)
        if line.ndim != 1 or len(line) < 2:
            raise ValueError(f"along is a row of at least 2 values, not {line.shape}")
        data["along"] = {
            "values": line.astype("<f8").tobytes(),
            "step": 1.0,
            "length": float(len(line) - 1),
        }
    return data
