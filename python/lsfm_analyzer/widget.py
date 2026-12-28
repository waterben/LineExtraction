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
import io
import logging
import os
from pathlib import Path
from typing import Any

import anywidget
import numpy as np
import traitlets
from numpy.typing import NDArray
from PIL import Image

import le_geometry
import le_imgproc

from lsfm_analyzer.protocol import RequestHandler
from lsfm_analyzer.session import AnalyzerError, Session

_LOG = logging.getLogger(__name__)

#: The longer side of the still picture, at most.
_PICTURE_SIDE = 1024

#: The color of a line in the still picture, the front end's, as RGB.
_INK = [255, 176, 0]

#: The operations that change the ground truth, which leaves the lines as they
#: are.
_TRUTH_CHANGES = ("load_ground_truth", "select_ground_truth", "clear_ground_truth")

#: The operations that change what a view shows, besides a detection that finds
#: other lines.
_CHANGES = (
    "load_image",
    "set_preprocessing",
    "set_detector",
    "set_parameters",
    "apply_preset",
    "apply_profile",
    *_TRUTH_CHANGES,
)

#: The operations that change lines, which a view's selection stays through as
#: long as the number of lines does.
_EDITS = ("move_line", "set_line", "undo", "run_tool", "repeat_steps")


def _same(
    first: NDArray[np.float64] | None, second: NDArray[np.float64] | None
) -> bool:
    """Tell whether two results of a session's ``lines`` are the same."""
    if first is None or second is None:
        return first is second
    return np.array_equal(first, second, equal_nan=True)


def _picture(image: NDArray[np.uint8], lines: NDArray[np.float64] | None) -> str:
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


class AnalyzerWidget(anywidget.AnyWidget):
    """One analyzer in a notebook: a session in the kernel and views on it.

    Every display of the widget is a view on the same :attr:`session`. What one
    view changes shows in the others at once, a change made from Python after
    :meth:`refresh`.
    """

    _esm = Path(__file__).with_name("static") / "viewer.js"

    #: The index of the line selected in a view, among :attr:`lines`; -1 for
    #: none. It is -1 again once the lines are others, but stays through a move,
    #: a set, an undo, a tool run or a repeat of the steps of a view that keeps
    #: their number.
    selected = traitlets.Int(-1).tag(sync=True)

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
        if image is not None:
            if isinstance(image, (str, os.PathLike)):
                image = Path(image).read_bytes()
            session.load_image(image)
            with contextlib.suppress(AnalyzerError):  # a view says why
                session.detect()
        super().__init__()
        self._session = session
        self._requests = RequestHandler(session)
        self.on_msg(self._receive)

    @property
    def session(self) -> Session:
        """The session the views show and change."""
        return self._session

    @property
    def lines(self) -> NDArray[np.float64] | None:
        """The session's lines, ``None`` if there are none."""
        return self._session.lines

    def refresh(self) -> None:
        """Let the views read the session anew, after a change from Python.

        The views show the session's lines and detect only where there are none,
        and drop the selection.
        """
        self.selected = -1
        self.send({"refresh": True})

    def _receive(self, _: object, content: object, buffers: list[Any]) -> None:
        """Answer the request of a view, in the order the requests arrive.

        Where the request has changed the session, every view is told so, with
        the request's id and whether it may keep its selection -- an edit that
        keeps the number of lines, a detection that finds the same ones and
        drops their steps, or a change of the ground truth -- and all but the
        one that sent it read it anew.

        :param content: The request's header.
        :param buffers: The request's buffers.
        """
        try:
            before = self._session.lines
            history = self._session.steps, self._session.repeatable
            header, answered = self._requests.handle(content, buffers or [])
            after = self._session.lines
            asked = content.get("op") if isinstance(content, dict) else None
            other = history != (self._session.steps, self._session.repeatable)
            # a repeated step, and the undo of one, may change no line
            changed = not _same(before, after) or (asked in _EDITS and other)
            # a detection may find the same lines and drop their steps
            dropped = asked == "detect" and other and not changed
            edited = (
                asked in _EDITS
                and before is not None
                and after is not None
                and len(before) == len(after)
            )
            if changed and not edited:
                self.selected = -1
            self.send(header, answered)
            ok = header["status"] == "ok"
            if changed or dropped or (ok and asked in _CHANGES):
                told = {"changed": header.get("id")}
                kept = dropped or (changed and edited) or asked in _TRUTH_CHANGES
                self.send({**told, "edited": True} if kept else told)
        except Exception as error:  # a view waits for an answer, whatever
            _LOG.exception("a request failed")
            given = content.get("id") if isinstance(content, dict) else None
            self.send(
                {
                    **({"id": given} if isinstance(given, str) else {}),
                    "status": "error",
                    "error": f"the request failed: {type(error).__name__}: {error}",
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
        try:
            image = self._session.prepared_image
        except AnalyzerError:  # no image is loaded
            return bundle
        data, metadata = bundle
        return {**data, "image/png": _picture(image, self._session.lines)}, metadata
