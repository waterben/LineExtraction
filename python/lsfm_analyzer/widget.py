"""The Line Analyzer as a notebook widget.

The widget shows the front end of ``static/viewer.js`` in a cell's output. Its
requests travel over the notebook's own messages to a
:class:`~lsfm_analyzer.Session` in the kernel, so it needs no server and no
port, and what is tuned and selected there is at hand in Python.

Usage::

    from lsfm_analyzer.widget import AnalyzerWidget

    widget = AnalyzerWidget("resources/windmill.jpg")
    widget  # the last line of a cell shows it

and in a later cell::

    widget.lines  # the current lines, (n, 6)
    widget.selected  # the selected line, -1 for none
"""

from __future__ import annotations

import base64
import contextlib
import functools
import io
import logging
import os
import threading
from pathlib import Path
from typing import Any

import anywidget
import numpy as np
import traitlets
from numpy.typing import NDArray
from PIL import Image

import le_geometry
import le_imgproc

from lsfm_analyzer.installed import add_installed_tools
from lsfm_analyzer.pair import Pair, PairChange
from lsfm_analyzer.protocol import RequestHandler
from lsfm_analyzer.session import AnalyzerError, Change, Session
from lsfm_analyzer.uploads import Uploads

_LOG = logging.getLogger(__name__)

#: The longer side of the still picture, at most.
_PICTURE_SIDE = 1024

#: The color of a line in the still picture, the front end's, as RGB.
_INK = [255, 176, 0]


def picture_of(image: NDArray[np.uint8], lines: NDArray[np.float64] | None) -> str:
    """Draw lines into an image, for where a widget cannot be rendered.

    :param image: Gray values.
    :param lines: Rows of x1, y1, x2, y2 and a normal in the image's pixels, or
        ``None`` for the image alone.
    :return: A PNG in base64, its longer side at most :data:`_PICTURE_SIDE`.
    """
    height, width = image.shape
    share = min(1.0, _PICTURE_SIDE / max(height, width))
    if share < 1.0:
        shrunk = (max(1, round(width * share)), max(1, round(height * share)))
        resize = le_imgproc.ResizeOperator(*shrunk)
        image = np.asarray(resize.apply_copy(image), dtype=np.uint8)
    shown = np.dstack([image, image, image])
    if lines is not None and len(lines):
        across = image.shape[1] / width
        down = image.shape[0] / height
        ends = lines[:, :4][np.isfinite(lines[:, :4]).all(axis=1)]
        # pixel (x, y) has its middle at (x, y), the corner half a pixel before
        ends = (ends + 0.5) * [across, down, across, down] - 0.5
        segments = [
            le_geometry.LineSegment_f64.from_endpoints(*row) for row in ends.tolist()
        ]
        shown = le_geometry.draw_lines_f64(shown, segments, color=_INK, line_type=16)
    stream = io.BytesIO()
    Image.fromarray(np.asarray(shown, dtype=np.uint8)).save(stream, format="PNG")
    return base64.b64encode(stream.getvalue()).decode("ascii")


class SessionWidget(anywidget.AnyWidget):
    """A widget whose views work on a session in the kernel.

    A view's requests travel over the notebook's messages, and what changes the
    session is told to the views.
    """

    _esm = Path(__file__).with_name("static") / "viewer.js"

    #: The index of the line selected in a view, among :attr:`lines`; -1 for
    #: none. It is -1 again once the lines are others, but stays through a move,
    #: a set, an undo, a tool run or a repeat of the steps that keeps their
    #: number.
    selected = traitlets.Int(-1).tag(sync=True)

    def _serve(self, session: Session, pair: Pair | None = None) -> None:
        """Answer the views' requests with this session and follow its changes.

        With a pair, whose left picture ``session`` is, the requests may name a
        side and the changes of both pictures are told. Call it once the traits
        are set up.
        """
        self._session = session
        self._requests = RequestHandler(session, pair)
        self._uploads = Uploads()
        # in a thread that answers a request: the notices due after the answer
        self._asked = threading.local()
        if pair is None:
            ends = [session.subscribe(self._changed)]
        else:
            ends = [
                pair.left.subscribe(functools.partial(self._changed, side="left")),
                pair.right.subscribe(functools.partial(self._changed, side="right")),
                pair.subscribe(self._pair_changed),
            ]

        def unsubscribe() -> None:
            for end in ends:
                end()

        self._unsubscribe = unsubscribe
        self.on_msg(self._receive)

    def close(self) -> None:
        """Close the widget and its views; the session stays as it is."""
        # a widget whose constructor was refused is closed too, when collected
        unsubscribe = getattr(self, "_unsubscribe", None)
        if unsubscribe is not None:
            unsubscribe()
            self._requests.close()
        super().close()

    @property
    def session(self) -> Session:
        """The session the views show and change."""
        return self._session

    @property
    def lines(self) -> NDArray[np.float64] | None:
        """The session's lines, ``None`` if there are none."""
        return self._session.lines

    def refresh(self) -> None:
        """Let the views read the session anew and drop the selection.

        The views follow the session by themselves. After this they also detect
        where it holds no lines, which following never does.
        """
        self.selected = -1
        self.send({"refresh": True})

    def _changed(self, change: Change, side: str | None = None) -> None:
        """Tell the views of a change of the session, or of one side of a pair.

        A view whose request made the change knows it by the request's id; the
        others read the session anew.
        """
        if not change.keeps_selection:
            self._drop_selection(side)
        # what a listener changes during a request is news to the asking view too
        given = None if change.from_listener else getattr(self._asked, "id", None)
        notice: dict[str, object] = {"changed": given}
        if change.keeps_selection:
            notice["edited"] = True
        if side is not None:
            notice["side"] = side
        self._notify(notice)

    def _pair_changed(self, change: PairChange) -> None:
        """Tell the views of a change between the two pictures of a pair."""
        if change.parts <= {"left", "right"}:
            return  # the session of the side tells of it
        given = getattr(self._asked, "id", None)
        self._notify({"changed": given, "pair": True})

    def _drop_selection(self, side: str | None) -> None:
        self.selected = -1

    def _notify(self, notice: dict[str, object]) -> None:
        """Send a notice, after the answer of a request that is being answered."""
        due = getattr(self._asked, "due", None)
        if due is None:
            self.send(notice)
        else:
            due.append(notice)

    def _receive(self, _: object, content: object, buffers: list[Any]) -> None:
        """Answer the request of a view, in the order the requests arrive.

        A large upload arrives in parts, and is answered with its last one.

        :param content: The request's header.
        :param buffers: The request's buffers.
        """
        due: list[dict[str, object]] = []
        given = content.get("id") if isinstance(content, dict) else None
        try:
            whole = self._uploads.take(content, buffers or [])
            if whole is None:
                return
            self._asked.id, self._asked.due = given, due
            try:
                header, answered = self._requests.handle(*whole)
            finally:
                self._asked.id, self._asked.due = None, None
            self.send(header, answered)
            for notice in due:
                self.send(notice)
        except Exception as error:  # a view waits for an answer, whatever
            if isinstance(error, AnalyzerError):  # a part that does not fit
                message = str(error)
            else:
                _LOG.exception("a request failed")
                message = f"the request failed: {type(error).__name__}: {error}"
            self.send(
                {
                    **({"id": given} if isinstance(given, str) else {}),
                    "status": "error",
                    "error": message,
                    "arrays": [],
                }
            )

    def _repr_mimebundle_(
        self, **kwargs: Any
    ) -> tuple[dict[str, Any], dict[str, Any]] | None:
        """Add a still picture to what a display of the widget holds."""
        bundle: tuple[dict[str, Any], dict[str, Any]] | None
        bundle = super()._repr_mimebundle_(**kwargs)
        if bundle is None:
            return None
        picture = self._still()
        if picture is None:
            return bundle
        data, metadata = bundle
        return {**data, "image/png": picture}, metadata

    def _still(self) -> str | None:
        """A picture of what the views show, for where none can be rendered."""
        try:
            image = self._session.prepared_image
        except AnalyzerError:  # no image is loaded
            return None
        return picture_of(image, self._session.lines)


class AnalyzerWidget(SessionWidget):
    """One analyzer in a notebook: a session in the kernel and views on it.

    Every display of the widget is a view on the same :attr:`session`. What one
    view or Python changes shows in the others at once, or as soon as the
    running cell ends.
    """

    def __init__(
        self,
        image: str
        | os.PathLike[str]
        | bytes
        | bytearray
        | memoryview
        | NDArray[np.uint8]
        | None = None,
        *,
        detector: str | None = None,
        session: Session | None = None,
    ) -> None:
        """Make the widget, with an image to start with if one is given.

        :param image: A file's path, the content of an image file or an 8-bit
            array, as :meth:`Session.load_image` takes it. It is loaded and
            detected at once, so :attr:`lines` is there without a view.
        :param detector: One of :data:`~lsfm_analyzer.DETECTORS`.
        :param session: A session to show and change, instead of a new one.
        :raises ValueError: If both a detector and a session are given.
        :raises AnalyzerError: If the image or the detector is refused.
        :raises OSError: If the path cannot be read.
        """
        if session is not None and detector is not None:
            raise ValueError("give a detector or a session, not both")
        if session is None:
            session = Session() if detector is None else Session(detector)
        add_installed_tools(session)
        if image is not None:
            if isinstance(image, (str, os.PathLike)):
                image = Path(image).read_bytes()
            session.load_image(image)
            with contextlib.suppress(AnalyzerError):  # a view says why
                session.detect()
        super().__init__()
        self._serve(session)
