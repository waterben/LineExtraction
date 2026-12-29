"""Two pictures of one scene: matched lines and, with calibrated cameras, 3D lines.

A :class:`Pair` holds one :class:`~lsfm_analyzer.Session` for each picture, the
matches between their lines, a calibration and the 3D lines made of them.

Usage::

    from lsfm_analyzer import Calibration, Pair

    pair = Pair("LsdCC")
    pair.left.load_image(left_bytes)
    pair.right.load_image(right_bytes)
    pair.detect()
    found = pair.match()  # found.pairs: a left and a right line per match
    pair.set_calibration(Calibration.middlebury(calib_bytes))
    lines3d = pair.reconstruct()  # lines3d.segments: (n, 6), two points per line
    Path("lines.obj").write_text(pair.lines3d_obj())
"""

from __future__ import annotations

import logging
import threading
from collections.abc import Callable, Iterator, Mapping, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, replace
from typing import Any

import le_geometry
import le_lfd
import le_lsd
import numpy as np
from numpy.typing import NDArray

from lsfm_analyzer.export import number_text
from lsfm_analyzer.session import AnalyzerError, Change, Session, _finite, _inside
from lsfm_analyzer.tools import (
    Flag,
    Integer,
    Number,
    ToolParameter,
    Value,
    segment_of,
)

_LOG = logging.getLogger(__name__)

#: The two pictures of a pair, as changes and errors name them.
_SIDES = ("left", "right")

#: The most candidate pairs the pairwise matcher takes: its time and memory
#: grow with their square.
_MAX_CANDIDATES = 10_000

#: The most pairs of a left and a right line one matching compares.
_MAX_LINE_PAIRS = 25_000_000

#: The least angle between a line and the epipolar line through its middle that
#: still gives a 3D line, in degrees.
_MIN_ANGLE = 5.0

#: A rotation or an off-axis offset below this counts as none, for a rectified
#: pair.
_STRAIGHT = 1e-6


class _Matcher:
    """One way of matching, with the values it takes as class attributes."""

    name: str
    description: str
    min_length = Number(
        15.0, "Lines shorter than this many pixels are not matched.", minimum=0.0
    )


class _LbdMatcher(_Matcher):
    name = "lbd"
    description = (
        "Compares the look of each line (LBD descriptor) and keeps the pairs that "
        "are each other's best, after removing those that fit no common rotation."
    )
    max_distance = Number(
        0.6, "The largest descriptor distance of a match.", minimum=0.0
    )
    ratio = Number(
        0.95,
        "A match is kept if its distance is below this share of the second best "
        "one; 1 keeps all.",
        minimum=0.0,
        maximum=1.0,
    )
    rotation = Flag(True, "Remove pairs that fit no common rotation.")


class _PairwiseMatcher(_Matcher):
    name = "pairwise"
    description = (
        "Keeps the largest group of look-alike pairs whose lines lie to each "
        "other in both pictures alike (Zhang and Koch)."
    )
    neighbors = Integer(
        2, "Candidates per left line, the look-alikes.", minimum=1, maximum=50
    )
    rotation = Flag(True, "Remove candidates that fit no common rotation.")


class _GraphMatcher(_Matcher):
    name = "graph"
    description = (
        "Compares each line with its neighborhood in the graph of connected lines "
        "too, for pictures of a similar scale."
    )


class _StereoMatcher(_Matcher):
    name = "stereo"
    description = (
        "For rectified pairs: looks only in the same rows, at lines that lie "
        "further left in the right picture."
    )
    angle = Number(
        10.0,
        "The largest angle between matched lines in degrees.",
        minimum=0.1,
        maximum=90.0,
    )
    overlap = Number(
        0.5,
        "The least share of rows the two lines have in common.",
        minimum=0.01,
        maximum=1.0,
    )
    max_disparity = Number(
        0.0,
        "The largest shift between the pictures in pixels, 0 for no limit.",
        minimum=0.0,
    )
    max_distance = Number(
        0.6, "The largest descriptor distance of a match.", minimum=0.0
    )


_MATCHERS: dict[str, type[_Matcher]] = {
    kind.name: kind
    for kind in (_LbdMatcher, _PairwiseMatcher, _GraphMatcher, _StereoMatcher)
}

#: The names of the matchers of :meth:`Pair.match`.
MATCHERS = tuple(_MATCHERS)


def _settings_of(kind: type[_Matcher]) -> dict[str, Value[Any]]:
    """Collect the values a matcher class declares, its base class's first."""
    found: dict[str, Value[Any]] = {}
    for base in reversed(kind.__mro__):
        found.update(
            {
                key: value
                for key, value in vars(base).items()
                if isinstance(value, Value)
            }
        )
    return found


@dataclass(frozen=True)
class MatcherInfo:
    """One matcher of a pair.

    :param name: The name to choose it by.
    :param description: What it does.
    :param parameters: Its values, in the order they are declared.
    """

    name: str
    description: str
    parameters: list[ToolParameter]


@dataclass(frozen=True, eq=False)
class LineMatches:
    """The lines of the left picture and their partners in the right one.

    :param pairs: int32, (k, 2): the left and the right line of each match, by
        their rows in :attr:`~lsfm_analyzer.Session.lines`. No line is in two
        matches. A matcher gives the closest descriptors first.
    :param distances: float64, (k,): the descriptor distance of each match, NaN
        for a match set by hand.
    :param matcher: The matcher that made them, ``"manual"`` after a change by
        hand.
    """

    pairs: NDArray[np.int32]
    distances: NDArray[np.float64]
    matcher: str


@dataclass(frozen=True, eq=False)
class Lines3D:
    """The 3D lines of the matches.

    :param segments: float64, (n, 6): x1, y1, z1, x2, y2, z2 of each line, in
        the units of the cameras' positions.
    :param matches: int32, (n,): the row of :attr:`LineMatches.pairs` each line
        was made of.
    :param skipped: By the row of a match without a 3D line, why it has none:
        ``"epipolar"`` (it runs nearly along the epipolar line, a row of a
        rectified pair, so its depth is open) or ``"behind"`` (the line would
        not be in front of both cameras).
    """

    segments: NDArray[np.float64]
    matches: NDArray[np.int32]
    skipped: dict[int, str]


def _camera(value: object, side: str) -> le_geometry.Camera_f64:
    if not isinstance(value, le_geometry.Camera_f64):
        raise AnalyzerError(
            f"the {side} camera is a le_geometry.Camera_f64, not {type(value).__name__}"
        )
    focal = np.array(value.focal)
    if not (np.isfinite(focal).all() and (focal > 0).all()):
        raise AnalyzerError(f"the {side} camera needs a focal length above 0")
    numbers = [*value.offset, *value.origin, *value.orientation]
    if not np.isfinite(numbers).all():
        raise AnalyzerError(f"the {side} camera holds a value that is not finite")
    return value


@dataclass(frozen=True)
class Calibration:
    """The two cameras that took the pictures.

    Their intrinsics are those of the pictures as loaded; a session's
    preprocessing scale is taken into account.

    :param left: The camera of the left picture.
    :param right: The camera of the right picture, at another position.
    :param width: The width of both pictures the intrinsics belong to, 0 to
        leave it unchecked. The cameras' own image size is not read, since a
        camera without one derives it from its principal point.
    :param height: Their height, likewise.
    :raises AnalyzerError: If a camera is unusable or both are at one place.
    """

    left: le_geometry.Camera_f64
    right: le_geometry.Camera_f64
    width: float = 0.0
    height: float = 0.0

    def __post_init__(self) -> None:
        _camera(self.left, "left")
        _camera(self.right, "right")
        for name, value in (("width", self.width), ("height", self.height)):
            if _finite(name, value) < 0:
                raise AnalyzerError(f"{name} is at least 0, not {value!r}")
        if np.linalg.norm(np.subtract(self.left.origin, self.right.origin)) <= 0:
            raise AnalyzerError("the two cameras are at one place: no depth is seen")

    @classmethod
    def rectified(
        cls,
        *,
        focal: float,
        cx: float,
        cy: float,
        baseline: float,
        cx_right: float | None = None,
        fy: float | None = None,
        width: float = 0.0,
        height: float = 0.0,
    ) -> Calibration:
        """Describe a rectified pair: the right camera beside the left one.

        :param focal: The focal length of both cameras in pixels.
        :param cx: The principal point of the left camera, x.
        :param cy: The principal point of both cameras, y.
        :param baseline: The distance of the cameras; it sets the unit of the
            3D lines.
        :param cx_right: The principal point of the right camera, x, where it
            differs from ``cx``.
        :param fy: The focal length in y, where it differs from ``focal``.
        :param width: The width of the pictures, 0 to leave it unchecked.
        :param height: Their height, likewise.
        :raises AnalyzerError: If a value is unusable.
        """
        values = {"focal": focal, "cx": cx, "cy": cy, "baseline": baseline}
        for name, value in values.items():
            _finite(name, value)
        if not baseline > 0:
            raise AnalyzerError(f"baseline is above 0, not {baseline!r}")
        focal_y = focal if fy is None else fy
        first = le_geometry.Camera_f64(focal, focal_y, cx, cy, width, height)
        second = le_geometry.Camera_f64(
            focal,
            focal_y,
            cx if cx_right is None else cx_right,
            cy,
            width,
            height,
            baseline,
        )
        return cls(first, second, width, height)

    @classmethod
    def middlebury(cls, data: bytes | str) -> Calibration:
        """Read the ``calib.txt`` of a Middlebury stereo scene.

        :param data: The content of the file, never a path.
        :raises AnalyzerError: If it is no such file.
        """
        # here, so that the package imports without its Python neighbors
        from lsfm.data import parse_middlebury_calibration

        try:
            text = data.decode("utf-8") if isinstance(data, bytes) else data
            values: Mapping[str, Any] = parse_middlebury_calibration(text)
            left, right = values["cam0"], values["cam1"]
            return cls.rectified(
                focal=left[0][0],
                fy=left[1][1],
                cx=left[0][2],
                cy=left[1][2],
                cx_right=right[0][2],
                baseline=values["baseline"],
                width=values.get("width", 0.0),
                height=values.get("height", 0.0),
            )
        except (KeyError, IndexError, TypeError, ValueError) as error:
            raise AnalyzerError(f"not a Middlebury calib.txt: {error}") from error

    @property
    def is_rectified(self) -> bool:
        """Whether the right camera is the left one moved to the right."""
        first, second = self.left, self.right
        offset = np.subtract(second.origin, first.origin)
        return bool(
            np.abs(np.subtract(first.orientation, second.orientation)).max() < _STRAIGHT
            and np.abs(np.array(first.orientation)).max() < _STRAIGHT
            and offset[0] > 0
            and np.abs(offset[1:]).max() < _STRAIGHT * offset[0]
            and abs(first.focal[1] - second.focal[1]) < _STRAIGHT * first.focal[1]
            and abs(first.offset[1] - second.offset[1]) < 1e-3
        )


@dataclass(frozen=True)
class PairChange:
    """What a call has changed in a pair, as :meth:`Pair.subscribe` tells.

    :param revision: The pair's :attr:`~Pair.revision` after the call.
    :param parts: What changed, of ``"left"`` and ``"right"`` (a side's session,
        see :meth:`~lsfm_analyzer.Session.subscribe` for what of it),
        ``"matches"``, ``"calibration"`` and ``"lines3d"``.
    """

    revision: int
    parts: frozenset[str]


class Pair:
    """Two pictures of one scene, their matched lines and 3D lines.

    Each side is a full :class:`~lsfm_analyzer.Session`: load, detect, tune and
    edit it as usual. The pair and both sides share one :attr:`lock`.

    Matches refer to the lines by their rows. A change that keeps the rows, such
    as a moved line, keeps the matches and drops the 3D lines; anything else,
    such as a new detection, drops both.
    """

    def __init__(
        self, detector: str = "LsdCC", *, preset_file: str | None = None
    ) -> None:
        """Open a pair without pictures.

        :param detector: The detector of both sides, see
            :data:`~lsfm_analyzer.DETECTORS`.
        :param preset_file: The preset file of both sides, see
            :class:`~lsfm_analyzer.Session`.
        :raises AnalyzerError: If the detector is not offered.
        """
        self._lock = threading.RLock()
        self._revision = 0
        self._listeners: list[Callable[[PairChange], None]] = []
        self._depth = 0
        self._touched: set[str] = set()
        # rises whenever a side's lines change, so that a matching made of
        # older ones is not stored
        self._token = 0
        self._matches: LineMatches | None = None
        self._calibration: Calibration | None = None
        self._lines3d: Lines3D | None = None
        sides = []
        for name in _SIDES:
            session = Session(detector, preset_file=preset_file)
            # one lock for the pair and both sides, so that no two calls can
            # wait for each other; set before anyone else has the session
            session._lock = self._lock
            session.subscribe(self._side_listener(name))
            sides.append(session)
        self._left, self._right = sides

    # ------------------------------------------------------------------ state

    @property
    def left(self) -> Session:
        """The session of the left picture."""
        return self._left

    @property
    def right(self) -> Session:
        """The session of the right picture."""
        return self._right

    @property
    def lock(self) -> threading.RLock:
        """Holds the pair and both sides over several calls."""
        return self._lock

    @property
    def revision(self) -> int:
        """Rises with every call that changes the pair or a side."""
        return self._revision

    def subscribe(self, listener: Callable[[PairChange], None]) -> Callable[[], None]:
        """Be told of every change of the pair or a side.

        The listener runs in the thread that made the change, while it holds
        :attr:`lock`, so it has to be quick. What it raises is logged.

        :param listener: Called with a :class:`PairChange`.
        :return: What ends the subscription.
        """
        with self._lock:
            self._listeners.append(listener)
        subscribed = True

        def unsubscribe() -> None:
            nonlocal subscribed
            with self._lock:
                if subscribed:
                    subscribed = False
                    self._listeners.remove(listener)

        return unsubscribe

    @contextmanager
    def _changing(self) -> Iterator[None]:
        """Hold the lock and report once what the outermost call changed."""
        with self._lock:
            self._depth += 1
            try:
                yield
            finally:
                self._depth -= 1
                if self._depth == 0 and self._touched:
                    self._report()

    def _report(self) -> None:
        parts, self._touched = frozenset(self._touched), set()
        self._revision += 1
        change = PairChange(self._revision, parts)
        for listener in list(self._listeners):
            try:
                listener(change)
            except Exception:  # a view's own fault, which the call outlives
                _LOG.exception("a listener of the pair failed")

    def _side_listener(self, side: str) -> Callable[[Change], None]:
        def changed(change: Change) -> None:
            with self._changing():
                self._touched.add(side)
                if not change.keeps_selection:
                    self._token += 1
                    self._drop_matches()
                elif "lines" in change.parts:
                    self._token += 1
                    self._drop_lines3d()

        return changed

    def _drop_matches(self) -> None:
        if self._matches is not None:
            self._matches = None
            self._touched.add("matches")
        self._drop_lines3d()

    def _drop_lines3d(self) -> None:
        if self._lines3d is not None:
            self._lines3d = None
            self._touched.add("lines3d")

    # ------------------------------------------------------------- detection

    def detect(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Detect the lines of both pictures, see :meth:`Session.detect`.

        :return: The lines of the left and of the right picture.
        :raises AnalyzerError: If a picture is missing or its detector fails.
        """
        with self._changing():
            found = []
            for name, session in zip(_SIDES, (self._left, self._right)):
                try:
                    found.append(session.detect())
                except AnalyzerError as error:
                    raise AnalyzerError(f"{name} picture: {error}") from error
            return found[0], found[1]

    # -------------------------------------------------------------- matching

    def matchers(self) -> list[MatcherInfo]:
        """List the matchers, with the values each takes."""
        return [
            MatcherInfo(
                kind.name,
                kind.description,
                [
                    ToolParameter(
                        name,
                        value.kind,
                        value.default,
                        value.description,
                        value.minimum,
                        value.maximum,
                        None,
                    )
                    for name, value in _settings_of(kind).items()
                ],
            )
            for kind in _MATCHERS.values()
        ]

    @property
    def matches(self) -> LineMatches | None:
        """The matches, ``None`` before :meth:`match` or :meth:`set_matches`."""
        with self._lock:
            return None if self._matches is None else _copied(self._matches)

    def match(self, matcher: str = "lbd", **settings: object) -> LineMatches:
        """Match the lines of the two pictures.

        The lines and pictures are read in one step, and the matching then runs
        without :attr:`lock`. A side that changes meanwhile makes the call fail
        rather than store matches of lines that are gone.

        :param matcher: One of :data:`MATCHERS`: ``"lbd"`` (descriptors, any
            two pictures), ``"pairwise"`` (descriptors and the lines' layout),
            ``"graph"`` (descriptors and connected lines) or ``"stereo"``
            (rectified pairs only). :meth:`matchers` lists their values.
        :param settings: Values of the matcher by name.
        :return: The matches, which the pair keeps.
        :raises AnalyzerError: If there is no such matcher or value, a side has
            no lines, the sets are too large or the lines changed meanwhile.
        """
        if matcher not in MATCHERS:
            raise AnalyzerError(
                f"unknown matcher {matcher!r}, one of {', '.join(MATCHERS)}"
            )
        values = self._checked_settings(matcher, settings)
        with self._lock:
            token = self._token
            sides = [self._side(name) for name in _SIDES]
            if matcher == "stereo" and self._calibration is not None:
                if not self._calibration.is_rectified:
                    raise AnalyzerError(
                        "stereo matching needs a rectified pair; choose another matcher"
                    )
            scales = {side.preprocessing.scale for side in (self._left, self._right)}
            if matcher == "stereo" and len(scales) > 1:
                # rows and disparities of the prepared pictures are compared
                raise AnalyzerError(
                    "stereo matching needs the same preprocessing scale in both "
                    "pictures"
                )
        pairs, distances = _match(matcher, values, sides[0], sides[1])
        with self._changing():
            if token != self._token:
                raise AnalyzerError("the lines changed while matching; match again")
            self._set(LineMatches(pairs, distances, matcher))
            assert self._matches is not None
            return _copied(self._matches)

    def set_matches(self, pairs: NDArray[np.integer[Any]] | Sequence[Any]) -> None:
        """Set the matches by hand, or those of a matcher of your own.

        :param pairs: (k, 2): a left and a right line per match, by their rows.
            No line may be in two matches.
        :raises AnalyzerError: If a side has no lines or the rows do not fit.
        """
        with self._changing():
            sizes = [len(self._lines_of(name)) for name in _SIDES]
            array = np.asarray(pairs)
            if array.size == 0:
                array = np.empty((0, 2), np.int32)
            if (
                array.ndim != 2
                or array.shape[1] != 2
                or not np.issubdtype(array.dtype, np.integer)
            ):
                raise AnalyzerError("matches are whole numbers of shape (k, 2)")
            for column, (name, size) in enumerate(zip(_SIDES, sizes)):
                rows = array[:, column]
                if len(rows) and (rows.min() < 0 or rows.max() >= size):
                    raise AnalyzerError(
                        f"a {name} line is none of the {size} there are"
                    )
                if len(np.unique(rows)) != len(rows):
                    raise AnalyzerError(f"a {name} line is in two matches")
            self._set(
                LineMatches(
                    array.astype(np.int32), np.full(len(array), np.nan), "manual"
                )
            )

    def add_match(self, left: int, right: int) -> None:
        """Match two lines by hand, in place of the matches either is in.

        :param left: The row of the left line.
        :param right: The row of the right line.
        :raises AnalyzerError: If there is no such line.
        """
        with self._changing():
            for name, line in zip(_SIDES, (left, right)):
                size = len(self._lines_of(name))
                if not _inside(line, size):
                    raise AnalyzerError(f"no {name} line {line!r} among the {size}")
            found = self._matches
            pairs, distances = np.empty((0, 2), np.int32), np.empty(0)
            if found is not None:
                keep = (found.pairs[:, 0] != left) & (found.pairs[:, 1] != right)
                pairs, distances = found.pairs[keep], found.distances[keep]
            self._set(
                LineMatches(
                    np.vstack([pairs, [[left, right]]]).astype(np.int32),
                    np.append(distances, np.nan),
                    "manual",
                )
            )

    def remove_match(self, left: int) -> None:
        """Remove the match of a left line.

        :param left: The row of the left line.
        :raises AnalyzerError: If the line is in no match.
        """
        with self._changing():
            found = self._matches
            if found is None or left not in found.pairs[:, 0]:
                raise AnalyzerError(f"left line {left!r} is in no match")
            keep = found.pairs[:, 0] != left
            self._set(LineMatches(found.pairs[keep], found.distances[keep], "manual"))

    def _set(self, matches: LineMatches) -> None:
        self._drop_lines3d()
        self._matches = matches
        self._touched.add("matches")

    def _lines_of(self, name: str) -> NDArray[np.float64]:
        lines = (self._left if name == "left" else self._right).lines
        if lines is None:
            raise AnalyzerError(f"the {name} picture has no lines: detect() first")
        return lines

    def _side(self, name: str) -> _Side:
        session = self._left if name == "left" else self._right
        lines = self._lines_of(name)
        gradient = session._sobel()
        return _Side(
            lines,
            np.asarray(gradient.gx(), np.float32),
            np.asarray(gradient.gy(), np.float32),
        )

    def _checked_settings(
        self, matcher: str, settings: Mapping[str, object]
    ) -> dict[str, Any]:
        known = _settings_of(_MATCHERS[matcher])
        values = {name: value.default for name, value in known.items()}
        for name, value in settings.items():
            if name not in known:
                raise AnalyzerError(f"the {matcher} matcher has no value {name!r}")
            try:
                values[name] = known[name].checked(value)
            except ValueError as error:
                raise AnalyzerError(f"{matcher}: {name} {error}") from error
        return values

    # -------------------------------------------------------------------- 3D

    @property
    def calibration(self) -> Calibration | None:
        """A copy of the two cameras, ``None`` until :meth:`set_calibration`."""
        with self._lock:
            found = self._calibration
            return None if found is None else _copied_calibration(found)

    def set_calibration(self, calibration: Calibration | None) -> None:
        """Set the two cameras, or with ``None`` remove them.

        The pair keeps a copy, so changing a camera afterwards has no effect
        until the calibration is set again.

        :raises AnalyzerError: If it is no calibration.
        """
        if calibration is not None:
            if not isinstance(calibration, Calibration):
                raise AnalyzerError(
                    f"a calibration is a Calibration, not {type(calibration).__name__}"
                )
            calibration = _copied_calibration(calibration)
        with self._changing():
            if calibration is None and self._calibration is None:
                return
            self._calibration = calibration
            self._touched.add("calibration")
            self._drop_lines3d()

    @property
    def lines3d(self) -> Lines3D | None:
        """The 3D lines of :meth:`reconstruct`, ``None`` once they are stale."""
        with self._lock:
            return None if self._lines3d is None else _copied3d(self._lines3d)

    def reconstruct(self, *, min_angle: float = _MIN_ANGLE) -> Lines3D:
        """Compute a 3D line for each match, where it can be.

        Each line is where the two planes through a camera and its image line
        cut. Its ends are the outermost points the rays of the four ends of the
        two image lines reach, so it covers what either picture shows.

        :param min_angle: The least angle between a line and the epipolar line
            through its middle, in degrees from 0.01 to 45. Along the epipolar
            line, a row of a rectified pair, the depth of a line is open.
        :return: The 3D lines, which the pair keeps.
        :raises AnalyzerError: If there are no matches or no calibration, the
            cameras do not fit the pictures or a value is out of range.
        """
        limit = _finite("min_angle", min_angle)
        if not 0.01 <= limit <= 45.0:
            raise AnalyzerError(f"min_angle is from 0.01 to 45, not {min_angle!r}")
        with self._changing():
            matches, calibration = self._matches, self._calibration
            if matches is None:
                raise AnalyzerError("there are no matches: match() first")
            if calibration is None:
                raise AnalyzerError("there is no calibration: set_calibration() first")
            cameras = (calibration.left, calibration.right)
            rows = []
            for column, (name, camera) in enumerate(zip(_SIDES, cameras)):
                session = self._left if name == "left" else self._right
                lines = self._lines_of(name)[matches.pairs[:, column]]
                rows.append(_in_camera_pixels(lines, session, calibration, name))
            result = _triangulate(rows[0], rows[1], cameras, limit)
            self._lines3d = result
            self._touched.add("lines3d")
            return _copied3d(result)

    # ---------------------------------------------------------------- export

    def matches_csv(self) -> str:
        """Write the matches as CSV, one row per match with both lines.

        :raises AnalyzerError: If there are no matches.
        """
        with self._lock:
            found = self._matches
            if found is None:
                raise AnalyzerError("there are no matches: match() first")
            sides = [
                self._lines_of(name)[found.pairs[:, column], :4]
                for column, name in enumerate(_SIDES)
            ]
        header = "left,right,distance," + ",".join(
            f"{name}_{field}" for name in _SIDES for field in ("x1", "y1", "x2", "y2")
        )
        rows = [header]
        for index, (left, right) in enumerate(found.pairs.tolist()):
            numbers = [
                float(found.distances[index]),
                *sides[0][index].tolist(),
                *sides[1][index].tolist(),
            ]
            rows.append(",".join([str(left), str(right), *map(number_text, numbers)]))
        return "\n".join(rows) + "\n"

    def lines3d_csv(self) -> str:
        """Write the 3D lines as CSV, with the lines each was made of.

        :raises AnalyzerError: If there are no 3D lines.
        """
        pairs, result = self._reconstructed()
        rows = ["left,right,x1,y1,z1,x2,y2,z2"]
        for segment, match in zip(result.segments.tolist(), result.matches.tolist()):
            left, right = pairs[match].tolist()
            rows.append(",".join([str(left), str(right), *map(number_text, segment)]))
        return "\n".join(rows) + "\n"

    def lines3d_obj(self) -> str:
        """Write the 3D lines as a Wavefront OBJ file of line elements.

        The axes are the cameras': x to the right, y down, z forward.

        :raises AnalyzerError: If there are no 3D lines.
        """
        _, result = self._reconstructed()
        rows = []
        for index, segment in enumerate(result.segments.tolist()):
            rows.append("v " + " ".join(map(number_text, segment[:3])))
            rows.append("v " + " ".join(map(number_text, segment[3:])))
            rows.append(f"l {2 * index + 1} {2 * index + 2}")
        return "\n".join(rows) + "\n"

    def _reconstructed(self) -> tuple[NDArray[np.int32], Lines3D]:
        with self._lock:
            if self._lines3d is None or self._matches is None:
                raise AnalyzerError("there are no 3D lines: reconstruct() first")
            return self._matches.pairs, self._lines3d


def _copied_calibration(calibration: Calibration) -> Calibration:
    """Copy a calibration with its cameras, which their holder can move."""
    left, right = (
        _copied_camera(camera) for camera in (calibration.left, calibration.right)
    )
    return Calibration(left, right, calibration.width, calibration.height)


def _copied_camera(camera: le_geometry.Camera_f64) -> le_geometry.Camera_f64:
    (fx, fy), (cx, cy) = camera.focal, camera.offset
    (x, y, z), (rx, ry, rz) = camera.origin, camera.orientation
    return le_geometry.Camera_f64(
        fx, fy, cx, cy, camera.width, camera.height, x, y, z, rx, ry, rz
    )


def _copied(matches: LineMatches) -> LineMatches:
    return replace(
        matches, pairs=matches.pairs.copy(), distances=matches.distances.copy()
    )


def _copied3d(lines: Lines3D) -> Lines3D:
    return Lines3D(lines.segments.copy(), lines.matches.copy(), dict(lines.skipped))


@dataclass(frozen=True, eq=False)
class _Side:
    """What a matcher reads of one picture."""

    lines: NDArray[np.float64]
    gx: NDArray[np.float32]
    gy: NDArray[np.float32]


def _library_lines(rows: NDArray[np.float64]) -> list[le_geometry.LineSegment]:
    """Turn rows of lines into the library's single precision segments.

    The segments keep the rows' normals, so a descriptor sees the sides of a
    line as the detector did.
    """
    return [segment_of(row, le_geometry.LineSegment)[0] for row in rows]


def _match(
    matcher: str, values: Mapping[str, Any], left: _Side, right: _Side
) -> tuple[NDArray[np.int32], NDArray[np.float64]]:
    """Run one matcher and give each line at most one partner.

    :return: The pairs and their descriptor distances, the closest first.
    :raises AnalyzerError: If the sets are too large or the library fails.
    """
    kept = []
    for side in (left, right):
        lengths = np.hypot(*(side.lines[:, 2:4] - side.lines[:, :2]).T)
        kept.append(np.flatnonzero(lengths >= values["min_length"]))
    if len(kept[0]) * len(kept[1]) > _MAX_LINE_PAIRS:
        raise AnalyzerError(
            f"{len(kept[0])} and {len(kept[1])} lines are too many to match: "
            "raise min_length or detect fewer lines"
        )
    if not len(kept[0]) or not len(kept[1]):
        return np.empty((0, 2), np.int32), np.empty(0)
    segments = [
        _library_lines(side.lines[rows]) for side, rows in zip((left, right), kept)
    ]
    try:
        found = _FINDERS[matcher](values, left, right, segments[0], segments[1])
    except AnalyzerError:
        raise
    except Exception as error:  # OpenCV's errors arrive as several types
        raise AnalyzerError(f"the {matcher} matcher failed: {error}") from error
    pairs: list[tuple[int, int]] = []
    distances: list[float] = []
    used: list[set[int]] = [set(), set()]
    for distance, first, second in sorted(found):
        if first not in used[0] and second not in used[1]:
            used[0].add(first)
            used[1].add(second)
            pairs.append((int(kept[0][first]), int(kept[1][second])))
            distances.append(distance)
    return (
        np.array(pairs, np.int32).reshape(-1, 2),
        np.array(distances, np.float64),
    )


#: A distance, a left and a right line.
_Found = list[tuple[float, int, int]]


def _descriptors(side: _Side, segments: list[Any]) -> list[Any]:
    creator = le_lfd.FdcLBD(side.gx, side.gy)
    return list(creator.create_list(segments))


def _rotation_filter(first: list[Any], second: list[Any]) -> Any:
    chosen = le_lfd.GlobalRotationFilter()
    chosen.train(first, second)
    return chosen


def _neighbors(
    first: list[Any], second: list[Any], filtered: Any | None, count: int
) -> dict[int, list[Any]]:
    """Give the closest partners of each line of the first list, the best first."""
    matcher = le_lfd.BruteForceLBD()
    if filtered is None:
        matcher.train(first, second)
    else:
        matcher.train_filtered(first, second, filtered)
    found: dict[int, list[Any]] = {}
    for match in matcher.knn(count):
        if match.filter_state == le_lfd.FS_NONE and np.isfinite(match.distance):
            found.setdefault(match.query_idx, []).append(match)
    for matches in found.values():
        matches.sort(key=lambda match: match.distance)
    return found


def _match_lbd(
    values: Mapping[str, Any],
    left: _Side,
    right: _Side,
    first: list[Any],
    second: list[Any],
) -> _Found:
    dsc_first, dsc_second = _descriptors(left, first), _descriptors(right, second)
    forward = backward = None
    if values["rotation"]:
        forward = _rotation_filter(first, second)
        backward = _rotation_filter(second, first)
    best = _neighbors(dsc_first, dsc_second, forward, 2)
    back = _neighbors(dsc_second, dsc_first, backward, 1)
    found: _Found = []
    for query, matches in best.items():
        match = matches[0]
        partner = back.get(match.match_idx)
        if not partner or partner[0].match_idx != query:
            continue
        if match.distance > values["max_distance"]:
            continue
        if len(matches) > 1 and match.distance > values["ratio"] * matches[1].distance:
            continue
        found.append((float(match.distance), query, match.match_idx))
    return found


def _match_pairwise(
    values: Mapping[str, Any],
    left: _Side,
    right: _Side,
    first: list[Any],
    second: list[Any],
) -> _Found:
    dsc_first, dsc_second = _descriptors(left, first), _descriptors(right, second)
    chosen = _rotation_filter(first, second) if values["rotation"] else None
    candidates = [
        match
        for matches in _neighbors(
            dsc_first, dsc_second, chosen, values["neighbors"]
        ).values()
        for match in matches
    ]
    if len(candidates) > _MAX_CANDIDATES:
        raise AnalyzerError(
            f"{len(candidates)} candidates are more than {_MAX_CANDIDATES}: lower "
            "neighbors, raise min_length or detect fewer lines"
        )
    matcher = le_lfd.PairwiseLineMatcher()
    return [
        (float(match.distance), match.query_idx, match.match_idx)
        for match in matcher.match(first, second, dsc_first, dsc_second, candidates)
    ]


def _match_graph(
    values: Mapping[str, Any],
    left: _Side,
    right: _Side,
    first: list[Any],
    second: list[Any],
) -> _Found:
    views = []
    matcher_options = le_lfd.LineGraphMatcherOptions()
    matcher_options.min_length = values["min_length"]
    matcher = le_lfd.LineGraphMatcher(matcher_options)
    for side, segments in ((left, first), (right, second)):
        graph = le_lsd.LineGraphBuilder().build(segments, side.gx, side.gy)
        creator = le_lfd.FdcLBD(side.gx, side.gy)
        rows = creator.create_mat(le_lfd.directed_segments(segments, graph))
        views.append(matcher.prepare(segments, graph, rows))
    found = matcher.match_views(views[0], views[1])
    return [
        (float(distance), int(one), int(other))
        for (one, other), distance in zip(found.lines, found.line_distances)
    ]


def _match_stereo(
    values: Mapping[str, Any],
    left: _Side,
    right: _Side,
    first: list[Any],
    second: list[Any],
) -> _Found:
    dsc_first, dsc_second = _descriptors(left, first), _descriptors(right, second)
    rows = int(max(left.gx.shape[0], right.gx.shape[0]))
    disparity = values["max_disparity"] or float(left.gx.shape[1] + right.gx.shape[1])
    chosen = le_lfd.StereoLineFilter(
        rows, disparity, values["angle"], values["overlap"]
    )
    chosen.train(first, second)
    matcher = le_lfd.BruteForceLBD()
    matcher.train_filtered_stereo(dsc_first, dsc_second, chosen)
    # every pair the filter leaves, so that both directions can be compared
    candidates = [
        (float(match.distance), match.query_idx, match.match_idx)
        for match in matcher.knn(len(second))
        if match.filter_state == le_lfd.FS_NONE and np.isfinite(match.distance)
    ]
    best_first: dict[int, tuple[float, int]] = {}
    best_second: dict[int, tuple[float, int]] = {}
    for distance, one, other in candidates:
        if one not in best_first or distance < best_first[one][0]:
            best_first[one] = (distance, other)
        if other not in best_second or distance < best_second[other][0]:
            best_second[other] = (distance, one)
    return [
        (distance, one, other)
        for one, (distance, other) in best_first.items()
        if best_second[other][1] == one and distance <= values["max_distance"]
    ]


_FINDERS: dict[str, Callable[..., _Found]] = {
    "lbd": _match_lbd,
    "pairwise": _match_pairwise,
    "graph": _match_graph,
    "stereo": _match_stereo,
}


def _in_camera_pixels(
    lines: NDArray[np.float64],
    session: Session,
    calibration: Calibration,
    name: str,
) -> NDArray[np.float64]:
    """Bring lines of the prepared image to the pixels the camera describes.

    :return: (n, 4): x1, y1, x2, y2 in pixels of the loaded image.
    """
    height, width = session.image.shape
    size = (calibration.width, calibration.height)
    if any(want and abs(want - got) > 0.5 for want, got in zip(size, (width, height))):
        raise AnalyzerError(
            f"the calibration is for pictures of {size[0]:g} x {size[1]:g}, "
            f"the {name} picture is {width} x {height}"
        )
    prepared = session.prepared_image.shape
    scale = np.array([prepared[1] / width, prepared[0] / height])
    ends = lines[:, :4].reshape(-1, 2, 2)
    # pixel centers: the first pixel of either image is at 0
    return np.asarray((ends + 0.5) / scale - 0.5, np.float64).reshape(-1, 4)


def _rays(
    rows: NDArray[np.float64], camera: le_geometry.Camera_f64
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Give the rays of the two ends of each line in world coordinates."""
    points = le_geometry.points_from_pixels_f64(camera, rows.reshape(-1, 2))
    rays = (points - np.array(camera.origin)).reshape(-1, 2, 3)
    return rays[:, 0], rays[:, 1]


def _triangulate(
    left: NDArray[np.float64],
    right: NDArray[np.float64],
    cameras: tuple[le_geometry.Camera_f64, le_geometry.Camera_f64],
    min_angle: float,
) -> Lines3D:
    """Cut the viewing planes of each match with ``le_geometry.StereoPlane``.

    A line along the epipolar line through its middle lies in one plane with
    the other camera, and its depth is then open. The angle to it is taken in
    each picture between the line's viewing plane and the plane through both
    cameras and the line's middle.
    """
    baseline = np.subtract(cameras[1].origin, cameras[0].origin)
    sine = np.ones(len(left))
    for rows, camera in zip((left, right), cameras):
        first, second = _rays(rows, camera)
        line_plane = np.cross(first, second)
        epipolar_plane = np.cross(
            baseline,
            first / np.linalg.norm(first, axis=1, keepdims=True)
            + second / np.linalg.norm(second, axis=1, keepdims=True),
        )
        length = np.linalg.norm(line_plane, axis=1) * np.linalg.norm(
            epipolar_plane, axis=1
        )
        side = np.linalg.norm(np.cross(line_plane, epipolar_plane), axis=1)
        sine = np.minimum(
            sine, np.where(length > 0, side / np.where(length > 0, length, 1), 0.0)
        )
    skipped = {
        int(row): "epipolar"
        for row in np.flatnonzero(sine < np.sin(np.radians(min_angle)))
    }
    usable = [row for row in range(len(left)) if row not in skipped]
    triangulator = le_geometry.StereoPlane_f64(*cameras)
    found = triangulator.triangulate_segments(
        [le_geometry.LineSegment_f64.from_endpoints(*left[row]) for row in usable],
        [le_geometry.LineSegment_f64.from_endpoints(*right[row]) for row in usable],
    )
    segments, matches = [], []
    for row, segment in zip(usable, found):
        if segment.empty():
            skipped[row] = "epipolar"  # the two planes do not cut
            continue
        ends = np.array([segment.start_point(), segment.end_point()])
        if not np.isfinite(ends).all() or any(
            (
                (ends - np.array(camera.origin)) @ np.array(camera.rot_matrix())[:, 2]
                <= 0
            ).any()
            for camera in cameras
        ):
            skipped[row] = "behind"
            continue
        segments.append(ends.reshape(6))
        matches.append(row)
    return Lines3D(
        np.array(segments, np.float64).reshape(-1, 6),
        np.array(matches, np.int32),
        dict(sorted(skipped.items())),
    )
