"""The state of one open analyzer: its image and what is made of it."""

from __future__ import annotations

import copy
import functools
import io
import logging
import math
import os
import re
import threading
from collections import deque
from collections.abc import Callable, Mapping, Sequence
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Any, Concatenate

import numpy as np
from numpy.typing import NDArray
from PIL import Image, ImageOps

import le_algorithm
import le_geometry
import le_imgproc
import le_lsd

from lsfm_analyzer import examples
from lsfm_analyzer.export import comparison_latex, lines_csv
from lsfm_analyzer.results import ToolResult
from lsfm_analyzer.tools import (
    FilterBySignificance,
    FlipDirection,
    FlipNormals,
    JoinBrokenLines,
    OptimizePosition,
    Tool,
    ToolInfo,
    ToolView,
    _INTERPOLATIONS,
    declared,
    describe,
    segment_of,
    split,
)

_LOG = logging.getLogger(__name__)

_FACTORIES: dict[str, Callable[[], le_lsd.LsdBase_f64]] = {
    "LsdBurns": le_lsd.LsdBurns_f64,
    "LsdCC": le_lsd.LsdCC_f64,
    "LsdCP": le_lsd.LsdCP_f64,
    "LsdEL": le_lsd.LsdEL_f64,
    "LsdEP": le_lsd.LsdEP_f64,
    "LsdFBW": le_lsd.LsdFBW_f64,
    "LsdHoughP": le_lsd.LsdHoughP_f64,
    "LsdED": le_lsd.LsdED_f64,
    "LsdES": le_lsd.LsdES_f64,
    "LsdHough": le_lsd.LsdHough_f64,
    # LsdEL with other edge sources, spelled as the preset file spells them
    "LsdEL QFSt Odd": le_lsd.LsdELQfstOdd_f64,
    "LsdEL SQ Odd": le_lsd.LsdELSqOdd_f64,
    "LsdEL SQF Odd": le_lsd.LsdELSqfOdd_f64,
    "LsdEL SQLGF Odd": le_lsd.LsdELSqlgfOdd_f64,
    "LsdEL QFSt Even": le_lsd.LsdELQfstEven_f64,
    "LsdEL SQ Even": le_lsd.LsdELSqEven_f64,
    "LsdEL SQF Even": le_lsd.LsdELSqfEven_f64,
    "LsdEL SQLGF Even": le_lsd.LsdELSqlgfEven_f64,
    "LsdEL PCLG": le_lsd.LsdELPclg_f64,
    "LsdEL PCSQ": le_lsd.LsdELPcsq_f64,
    "LsdEL PCLSq": le_lsd.LsdELPclsq_f64,
    "LsdEL PCLSqf": le_lsd.LsdELPclsqf_f64,
    "LsdEL RMG": le_lsd.LsdELRmg_f64,
    "LsdEL RCMG": le_lsd.LsdELRcmg_f64,
}

#: The names of the built-in detectors, all in double precision. A session can
#: be given further ones with :meth:`Session.add_detector`.
DETECTORS = tuple(_FACTORIES)

#: The detectors that read the colors of the image, not its gray values.
_COLOR_DETECTORS = frozenset({"LsdEL RCMG"})

#: The detectors whose layer "dir" is atan2 of their layers "gy" and "gx" of
#: int16, which a display needs no float64 direction for. Subclasses and
#: detectors of the caller's own are not among them.
_GRADIENT_DIRECTION = frozenset(
    {
        le_lsd.LsdEL_f64,
        le_lsd.LsdEP_f64,
        le_lsd.LsdHoughP_f64,
        le_lsd.LsdED_f64,
        le_lsd.LsdES_f64,
        le_lsd.LsdHough_f64,
        le_lsd.LsdELRmg_f64,
        le_lsd.LsdELRcmg_f64,
    }
)

#: The names of the parameter presets a session applies.
PRESETS = ("fast", "balanced", "accurate")

# an installed wheel holds a copy of the preset file inside the package; a
# checkout and Bazel runfiles have the repository's, at the same place beside it
_PRESET_FILE = Path(__file__).with_name("presets") / "lsd_presets.json"
if not _PRESET_FILE.is_file():
    _PRESET_FILE = Path(__file__).parents[2] / "resources/presets/lsd_presets.json"

# the ranges of the Line Analyzer application's controls: of preprocessing, each
# with "off", and of a detector's profile
_RANGES = {
    "scale": (0.01, 10.0),
    "noise": (0.0, 200.0),
    "blur": (0.0, 10.0),
    "detail": (0.0, 100.0),
    "gap_tolerance": (0.0, 100.0),
    "min_length": (0.0, 100.0),
    "precision": (0.0, 100.0),
    "contrast_factor": (0.1, 2.0),
    "noise_factor": (0.5, 2.0),
}

#: The raster formats an image file may have. Pillow knows more, and some of
#: them start external programs, which uploaded bytes must not reach.
_FILE_FORMATS = ("BMP", "GIF", "JPEG", "PNG", "PPM", "TIFF", "WEBP")

#: Pillow's modes with more than 8 bits, which converting to 8 bit would clip.
_WIDE_MODES = ("I", "F")

#: Pillow's modes whose images have no colors.
_GRAY_MODES = ("1", "L", "LA", "La")

#: How many of the last steps a session can undo.
_UNDO_STEPS = 50

#: The widest shift in pixels and rotation in degrees of a quality surface.
_SURFACE_RANGES = {"shift": 20.0, "rotation": 45.0}

#: The most samples a quality surface has along each of its ranges.
_SURFACE_SAMPLES = 101

#: The most pixels a quality surface reads, over all its positions of a line.
_MAX_SURFACE_READS = 1_000_000_000

#: The most samples along a line a quality surface takes by their number.
_MAX_SURFACE_POINTS = 10_000

#: The widest and highest block of gradient arrows, in pixels.
_MAX_CELL = 100

#: The most blocks, and so arrows, one image is cut into.
_MAX_ARROWS = 10_000_000

#: The most values the points of a line have.
_MAX_POINTS = 10_000_000

#: The most samples along one line a profile takes, and over all its offsets.
_MAX_LINE_SAMPLES = 10_000_000
_MAX_PROFILE_SAMPLES = 100_000_000

#: The parameters that are switches although a detector takes a whole number.
_INT_SWITCHES = frozenset({"validate"})

#: The most pairs of a truth line and a line one evaluation or matching reads.
_MAX_PAIRS = 20_000_000

#: The most matches with ground truth one request collects.
_MAX_MATCHES = 1_000_000

#: The most each check of a match with ground truth takes: pixels, degrees and
#: pixels. Each starts at 0.
_CHECK_RANGES = {"distance": 500_000.0, "angle": 180.0, "error": 500_000.0}

#: The range of the threshold of an evaluation, in pixels.
_THRESHOLDS = (0.5, 50.0)

#: The values of the normalized coordinates of a ground truth file.
_NORMALIZED_KEYS = ("image_width", "image_height", "reduced_scale", "offset")

#: A line of at most this many pixels has no length.
_MIN_LENGTH = 1e-9

#: The values of a move, in the order they apply.
_MOVE_KEYS = ("shift", "rotate", "start", "end")

#: The layer of the edge segments, which a detector that links edge pixels
#: offers besides its image layers.
_EDGE_SEGMENTS = "edge_segments"

#: How many levels of the display range tell neighboring edge segments apart.
_SEGMENT_LEVELS = 6

#: The tools every session offers, which no added one replaces.
_BUILT_IN: tuple[type[Tool], ...] = (
    FlipNormals,
    FlipDirection,
    OptimizePosition,
    JoinBrokenLines,
    FilterBySignificance,
)


#: How OpenCV writes an error: its version and source file, the line, the error
#: class, the text and the C++ function. The text alone is meant for a person.
_OPENCV_ERROR = re.compile(
    r"OpenCV\([^)]*\) .*?: error: \(-?\d+:[^)]*\) (.*?) in function '[^']*'\s*",
    re.DOTALL,
)


def _reason(error: Exception) -> str:
    """Get what an error of a detector says, without OpenCV's wrapping.

    :param error: The error.
    :return: The text alone, or the whole message of an error that OpenCV did
        not write.
    """
    message = str(error)
    wrapped = _OPENCV_ERROR.fullmatch(message)
    return message if wrapped is None else wrapped[1]


class AnalyzerError(Exception):
    """A request the session cannot fulfil.

    The session stays as it was, except that a detection which fails inside the
    detector leaves no lines.
    """


@dataclass(frozen=True)
class Change:
    """What a call has changed in a session, as :meth:`Session.subscribe` tells.

    :param revision: The session's :attr:`~Session.revision` after the call.
    :param parts: What changed, of ``"image"``, ``"settings"`` (preprocessing,
        detector and parameters), ``"detection"`` (a detection's lines),
        ``"lines"`` (a step, an undo or a repetition), ``"truth"``,
        ``"tools"`` and ``"results"`` (what the tools show).
    :param keeps_selection: Whether a view may keep a selected line: the lines
        are the same, or were changed in place with their number kept.
    :param from_listener: Whether a listener made the change while it was being
        told of another one.
    """

    revision: int
    parts: frozenset[str]
    keeps_selection: bool
    from_listener: bool = False


def _locked[**P, R](
    method: Callable[Concatenate[Session, P], R],
) -> Callable[Concatenate[Session, P], R]:
    """Run a method of a session alone, whatever thread calls it."""

    @functools.wraps(method)
    def run(self: Session, /, *args: P.args, **kwargs: P.kwargs) -> R:
        with self._lock:
            return method(self, *args, **kwargs)

    return run


def _changing[**P, R](
    method: Callable[Concatenate[Session, P], R],
) -> Callable[Concatenate[Session, P], R]:
    """As :func:`_locked`, and report what the outermost such call has changed.

    The method names the parts it changes in ``self._touched``, as it changes
    them, so that a call that fails on the way reports what it did change.
    """

    @functools.wraps(method)
    def run(self: Session, /, *args: P.args, **kwargs: P.kwargs) -> R:
        with self._lock:
            if self._depth == 0:
                self._touched = set()
                self._before = self._lines
            self._depth += 1
            try:
                return method(self, *args, **kwargs)
            finally:
                self._depth -= 1
                if self._depth == 0 and self._touched:
                    self._report()

    return run


def _same_lines(
    first: NDArray[np.float64] | None, second: NDArray[np.float64] | None
) -> bool:
    """Tell whether two sets of lines, or their absence, are the same."""
    if first is None or second is None:
        return first is second
    return np.array_equal(first, second, equal_nan=True)


#: The ways a scaled image is resampled, in the order of OpenCV's numbers.
SCALINGS = ("nearest", "linear", "cubic", "area", "lanczos")


@dataclass(frozen=True)
class Preprocessing:
    """What is applied to the loaded image, in the order of the fields.

    :param scale: Factor on width and height, 0.01 to 10, 1 for none.
    :param noise: Sigma of added Gaussian noise in gray values, 0 to 200.
    :param blur: Sigma of a Gaussian blur in pixels, 0 to 10.
    :param interpolation: How a scaled image is resampled, one of
        :data:`SCALINGS`.
    """

    scale: float = 1.0
    noise: float = 0.0
    blur: float = 0.0
    interpolation: str = "linear"


@dataclass(frozen=True)
class ProfileSuggestion:
    """What an image is like, and the profile values it suggests.

    The first four describe the image, each from 0 to 1. The others are the
    values :meth:`Session.apply_profile` takes.

    :param contrast: Spread of the gray values.
    :param noise_level: Estimate of the noise.
    :param edge_density: Share of pixels with a strong gradient.
    :param dynamic_range: Spread from the 5th to the 95th percentile.
    :param detail: 0 to 100.
    :param gap_tolerance: 0 to 100.
    :param min_length: 0 to 100.
    :param precision: 0 to 100.
    :param contrast_factor: 0.1 to 2, below 1 for a faint image.
    :param noise_factor: 0.5 to 2, above 1 for a noisy image.
    """

    contrast: float
    noise_level: float
    edge_density: float
    dynamic_range: float
    detail: float
    gap_tolerance: float
    min_length: float
    precision: float
    contrast_factor: float
    noise_factor: float


@dataclass(frozen=True)
class Parameter:
    """One parameter of a detector.

    :param name: The name to set it by.
    :param type: ``"float"``, ``"int"``, ``"bool"`` or ``"str"``.
    :param value: The value the next detection uses.
    :param description: What it does.
    """

    name: str
    type: str
    value: float | int | bool | str
    description: str


@dataclass(frozen=True)
class Layer:
    """One image layer a detector computes besides its lines.

    :param name: The name to ask for it by.
    :param description: What it holds.
    """

    name: str
    description: str


@dataclass(frozen=True, eq=False)
class LayerImage:
    """A layer mapped to 8 bit for display.

    :param pixels: 8-bit values of the prepared image's size.
    :param lowest: The layer's value that 0 stands for.
    :param highest: The layer's value that 255 stands for, equal to ``lowest``
        for a constant layer, which is all 0.
    """

    pixels: NDArray[np.uint8]
    lowest: float
    highest: float


@dataclass(frozen=True, eq=False)
class QualitySurface:
    """The quality of a line over shifts and rotations of it.

    The quality is the mean linear Sobel magnitude of the prepared image along
    the line.

    :param values: Float64, one row per rotation and one column per shift, both
        from minus to plus their range.
    :param value: The quality of the line as it is.
    :param best_shift: The shift in pixels the precision optimizer finds from
        the line within the ranges.
    :param best_rotation: Its rotation in degrees.
    :param best_value: The quality there, which a value of the grid can exceed.
    """

    values: NDArray[np.float64]
    value: float
    best_shift: float
    best_rotation: float
    best_value: float


@dataclass(frozen=True, eq=False)
class Evaluation:
    """The scores of the lines against the ground truth of the chosen image.

    They are those of ``le_algorithm.AccuracyMeasure``, which pairs one line
    with one truth line, by the mean distance of their end points.

    :param precision: Share of the lines that have a partner.
    :param recall: Share of the truth lines that have a partner.
    :param f1: Harmonic mean of both.
    :param sap: Mean F1 at the thresholds 5, 10 and 15 pixels.
    :param true_positives: Number of pairs.
    :param false_positives: Lines without a partner.
    :param false_negatives: Truth lines without a partner.
    :param truth_count: Number of truth lines.
    :param line_truth: Int32, for each line its truth line or -1.
    :param truth_line: Int32, for each truth line its line or -1.
    """

    precision: float
    recall: float
    f1: float
    sap: float
    true_positives: int
    false_positives: int
    false_negatives: int
    truth_count: int
    line_truth: NDArray[np.int32]
    truth_line: NDArray[np.int32]


@dataclass(frozen=True, eq=False)
class Matches:
    """Every line that passes the checks of a truth line, one match each.

    :param pairs: Int32 (k, 2): the truth line and the line of each match, in
        the order of the truth lines and for each in the order of the lines.
    :param values: Float64 (k, 5): the error value, the angle difference in
        degrees, the truth line's length minus the line's, and the distances of
        the line's first and second end point to the infinite truth line.
    :param lines: Float64 (k, 6): the line of each match as it was matched.
    """

    pairs: NDArray[np.int32]
    values: NDArray[np.float64]
    lines: NDArray[np.float64]


@dataclass(frozen=True)
class _Step:
    """One change of the lines.

    :param name: The text that names it.
    :param code: The statement of a script that repeats it, ``None`` where a
        script cannot.
    :param again: The tool and its values that :meth:`Session.repeat_steps`
        runs for it, ``None`` for a change it does not repeat.
    :param repeated: Whether :meth:`Session.repeat_steps` made it.
    """

    name: str
    code: str | None
    again: tuple[str, dict[str, object]] | None = None
    repeated: bool = False


def _converted(name: str, kind: str, value: object) -> float | int | bool | str:
    """Turn a value into the plain Python type a parameter takes.

    The type is checked, not the range.

    :param name: The parameter's name.
    :param kind: The parameter's type, see :class:`Parameter`.
    :param value: The value to set.
    :return: The value as that type.
    :raises AnalyzerError: If the value is of another type, a float that is not
        finite or an int beyond 32 bit.
    """
    if isinstance(value, (bool, np.bool_)):
        # a bool is a number to Python, not to a parameter
        if kind == "bool":
            return bool(value)
    elif kind == "int" and isinstance(value, (int, np.integer)):
        if -(2**31) <= value < 2**31:
            return int(value)
    elif kind == "float" and isinstance(value, (int, float, np.integer, np.floating)):
        # an int is taken too: JSON writers drop the point of a whole number
        try:
            number = float(value)
        except OverflowError:
            number = math.inf
        if math.isfinite(number):
            return number
    elif kind == "str" and isinstance(value, str):
        return str(value)
    raise AnalyzerError(f"parameter {name} takes a value of type {kind}, not {value!r}")


def _set(
    detector: le_lsd.LsdBase_f64, name: str, value: float | int | bool | str
) -> None:
    """Set a parameter through the setter of the value's type.

    :param detector: The detector to set.
    :param name: The parameter's name.
    :param value: A value of the parameter's type.
    """
    if isinstance(value, bool):
        detector.set_bool(name, value)
    elif isinstance(value, int):
        detector.set_int(name, value)
    elif isinstance(value, float):
        detector.set_float(name, value)
    else:
        detector.set_string(name, value)


def _decode(data: bytes) -> tuple[NDArray[np.uint8], NDArray[np.uint8] | None]:
    """Decode the bytes of an image file into gray values and colors.

    Pillow's limit against decompression bombs applies. The image is turned and
    mirrored as its EXIF orientation says.

    :param data: The content of an image file.
    :return: The gray values, and the RGB values of a color image, else
        ``None``.
    :raises AnalyzerError: If the bytes are no image of 8 bit per channel.
    """
    try:
        with Image.open(io.BytesIO(data), formats=_FILE_FORMATS) as image:
            if image.mode.split(";")[0] in _WIDE_MODES:
                raise AnalyzerError(f"the image has more than 8 bit ({image.mode})")
            upright = _upright(image)
            gray = np.array(upright.convert("L"), dtype=np.uint8)
            if upright.mode in _GRAY_MODES:
                return gray, None
            return gray, np.array(upright.convert("RGB"), dtype=np.uint8)
    except AnalyzerError:
        raise
    except Exception as error:  # Pillow's decoders raise many unrelated types
        raise AnalyzerError(f"the image cannot be decoded: {error}") from error


def _upright(image: Image.Image) -> Image.Image:
    """Turn an image the way its EXIF orientation says it is seen.

    A phone stores a photo as its sensor lies and says in the file how to turn it.

    :param image: An open image.
    :return: The turned image, or the image as stored where it says nothing or
        what it says cannot be read.
    """
    # the pixels first: a TIFF is turned by Pillow as it loads, which the
    # orientation then no longer asks for
    image.load()
    try:
        return ImageOps.exif_transpose(image)
    except Exception:  # a broken EXIF block fails in many ways
        return image


def _checked(name: str, value: object) -> float:
    """Check one preprocessing setting or value of a profile.

    :param name: The setting's name.
    :param value: Its value.
    :return: The value as a float.
    :raises AnalyzerError: If it is no number within the setting's range.
    """
    low, high = _RANGES[name]
    # a bool is a number to Python, not to a setting
    number = (int, float, np.integer, np.floating)
    if not isinstance(value, bool) and isinstance(value, number):
        if low <= value <= high:
            return float(value)
    raise AnalyzerError(f"{name} is a number from {low:g} to {high:g}, not {value!r}")


def _scaled_noisy(
    image: NDArray[np.uint8], settings: Preprocessing
) -> NDArray[np.uint8]:
    """Resize an image and add noise to it.

    Pillow's pixel limit holds for the resized image too.

    :param image: Gray values or RGB.
    :param settings: The scale and the noise to apply.
    :return: The result, the input itself if there is nothing to do.
    :raises AnalyzerError: If the scale leaves no pixel or too many.
    """
    if settings.scale != 1.0:
        height = round(image.shape[0] * settings.scale)
        width = round(image.shape[1] * settings.scale)
        limit = Image.MAX_IMAGE_PIXELS
        if min(width, height) < 1 or (limit is not None and width * height > limit):
            raise AnalyzerError(
                f"scale {settings.scale:g} gives an image of {width} x {height} pixels"
            )
        resize = le_imgproc.ResizeOperator(
            width, height, SCALINGS.index(settings.interpolation)
        )
        image = np.asarray(resize.apply_copy(image), dtype=np.uint8)
    if settings.noise > 0:
        noise = le_imgproc.GaussianNoiseOperator(settings.noise)
        image = np.asarray(noise.apply_copy(image), dtype=np.uint8)
    return image


def _blurred(image: NDArray[np.uint8], sigma: float) -> NDArray[np.uint8]:
    """Blur an image with a Gaussian.

    :param image: Gray values or RGB.
    :param sigma: The Gaussian's sigma, a float: an int would be read as the
        kernel size.
    :return: The result, the input itself for a sigma of 0.
    """
    if sigma == 0:
        return image
    blur = le_imgproc.GaussianBlurOperator(sigma)
    return np.asarray(blur.apply_copy(image), dtype=np.uint8)


def _gray(array: NDArray[np.generic]) -> NDArray[np.uint8]:
    """Turn an 8-bit array into gray values of its own.

    :param array: Gray values of shape (h, w), or RGB of shape (h, w, 3).
    :return: A new C-contiguous array of shape (h, w).
    :raises AnalyzerError: If the array has another shape or type, or no pixel.
    """
    color = array.ndim == 3 and array.shape[2] == 3
    if array.dtype != np.uint8 or not (array.ndim == 2 or color) or array.size == 0:
        raise AnalyzerError(
            "an image array is 8 bit, of shape (h, w) or (h, w, 3), not "
            f"{array.dtype} of shape {array.shape}"
        )
    if color:
        rgb = Image.fromarray(np.ascontiguousarray(array, dtype=np.uint8))
        return np.array(rgb.convert("L"), dtype=np.uint8)
    return np.array(array, dtype=np.uint8, order="C")


def _inside(value: object, size: int) -> bool:
    """Tell whether a value is a position among ``size`` ones.

    :param value: The position, from 0.
    :param size: How many positions there are.
    :return: True for an int from 0 to ``size - 1``; a bool is none.
    """
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)):
        return False
    return bool(0 <= value < size)


def _is_none_selected(value: object) -> bool:
    """Tell whether a value of a selected line stands for none.

    :param value: The value.
    :return: True for ``None`` and for the int -1.
    """
    return value is None or (isinstance(value, (int, np.integer)) and value == -1)


def _numbers(name: str, values: object) -> NDArray[np.float64]:
    """Check a list of offsets or positions.

    :param name: What the numbers are.
    :param values: A list or one-dimensional array of numbers.
    :return: The numbers in double precision.
    :raises AnalyzerError: If the values are no such list, or one is not finite.
    """
    try:
        array = np.asarray(values)
    except (TypeError, ValueError) as error:  # a ragged list
        raise AnalyzerError(f"{name} are a list of numbers: {error}") from error
    if array.ndim == 1 and array.dtype.kind in "iuf":
        numbers = array.astype(np.float64)
        if np.isfinite(numbers).all():
            return numbers
    raise AnalyzerError(f"{name} are a list of finite numbers, not {values!r}")


def _finite(name: str, value: object) -> float:
    """Check one number of a change.

    :param name: The number's name.
    :param value: Its value.
    :return: The value as a float.
    :raises AnalyzerError: If it is no finite number.
    """
    # a bool is a number to Python, not to a change
    number = (int, float, np.integer, np.floating)
    if not isinstance(value, bool) and isinstance(value, number):
        try:
            result = float(value)
        except OverflowError:
            result = math.inf
        if math.isfinite(result):
            return result
    raise AnalyzerError(f"{name} is a finite number, not {value!r}")


def _sampling(step: object, points: object, fast: object) -> dict[str, Any]:
    """Check how a quality is sampled along a line.

    :param step: Pixels between two samples.
    :param points: The number of samples, 0 to take one every ``step`` pixels.
    :param fast: Whether to sample at whole pixels.
    :return: The values of ``le_algorithm.PrecisionOptimize``.
    :raises AnalyzerError: If a value is none of these.
    """
    distance = _finite("step", step)
    if not 0.1 <= distance <= 1000:
        raise AnalyzerError(f"step is a number from 0.1 to 1000, not {step!r}")
    if not (
        isinstance(points, (int, np.integer))
        and not isinstance(points, bool)
        and 0 <= points <= _MAX_SURFACE_POINTS
    ):
        raise AnalyzerError(
            f"points is a whole number from 0 to {_MAX_SURFACE_POINTS}, not {points!r}"
        )
    if not isinstance(fast, (bool, np.bool_)):
        raise AnalyzerError(f"fast is true or false, not {fast!r}")
    count = int(points)
    return {
        "mean_param": float(count) if count else distance,
        "use_sampled": count > 0,
        "use_fast": bool(fast),
    }


def _float32(layer: NDArray[np.generic], name: str) -> NDArray[np.generic]:
    """Give a layer in a form the precision optimizer reads.

    :param layer: The layer's values.
    :param name: The layer's name.
    :return: The values as int32 or float32.
    :raises AnalyzerError: If the layer holds no magnitudes of these.
    """
    if layer.dtype == np.int32:
        return layer
    if layer.dtype in (np.float32, np.float64):
        return layer.astype(np.float32)
    raise AnalyzerError(f"layer {name} holds no gradient magnitude")


def _range(name: str, value: object) -> float:
    """Check one of the ranges of a quality surface.

    :param name: ``"shift"`` or ``"rotation"``.
    :param value: Its value.
    :return: The value as a float.
    :raises AnalyzerError: If it is no number above 0 within the limit.
    """
    number = _finite(name, value)
    most = _SURFACE_RANGES[name]
    if not 0 < number <= most:
        raise AnalyzerError(f"{name} is above 0 and at most {most:g}, not {value!r}")
    return number


def _samples(value: object) -> int:
    """Check the number of samples of a quality surface.

    :param value: The number.
    :return: The number as an int.
    :raises AnalyzerError: If it is no odd whole number from 3 to the limit.
    """
    if _inside(value, _SURFACE_SAMPLES + 1):
        number: int = int(value)  # type: ignore[call-overload]
        if number >= 3 and number % 2:
            return number
    raise AnalyzerError(
        f"samples is an odd number from 3 to {_SURFACE_SAMPLES}, not {value!r}"
    )


def _interpolation(value: object) -> str:
    """Check the name of an interpolation.

    :param value: The name.
    :return: The name.
    :raises AnalyzerError: If it is none.
    """
    if isinstance(value, str) and value in _INTERPOLATIONS:
        return str(value)
    offered = ", ".join(_INTERPOLATIONS)
    raise AnalyzerError(f"interpolation is one of {offered}, not {value!r}")


def _checked_move(move: object) -> dict[str, float]:
    """Check the values of a move.

    :param move: A mapping with any of the keys ``shift``, ``rotate``,
        ``start`` and ``end``.
    :return: All four values, 0 where none was given.
    :raises AnalyzerError: If it is no such mapping, or a value is no finite
        number.
    """
    if not isinstance(move, Mapping):
        raise AnalyzerError(f"a move is a mapping, not {type(move).__name__}")
    unknown = [key for key in move if key not in _MOVE_KEYS]
    if unknown:
        offered = ", ".join(_MOVE_KEYS)
        raise AnalyzerError(f"a move has no value {unknown[0]!r}, one of {offered}")
    return {key: _finite(key, move.get(key, 0.0)) for key in _MOVE_KEYS}


def _moved(row: NDArray[np.float64], move: Mapping[str, float]) -> NDArray[np.float64]:
    """Move one row of lines as the Line Analyzer application does.

    The line is shifted along its normal, rotated about its center, and then
    each end is moved along the line, positive from its first point towards its
    second.

    :param row: x1, y1, x2, y2, normal_x and normal_y.
    :param move: ``shift``, ``rotate`` in degrees, ``start`` and ``end``.
    :return: The moved row, a new array; a move by nothing gives the row as it
        is.
    :raises AnalyzerError: If nothing is left of the line, or the result is not
        finite.
    """
    if not any(move.values()):
        return row.copy()
    segment, backwards = segment_of(row)
    shifted = segment.translated_ortho(move["shift"])
    segment = le_geometry.LineSegment_f64(
        shifted.normal_x,
        shifted.normal_y,
        shifted.origin_dist,
        segment.start,
        segment.end,
    )
    segment = segment.rotated(math.radians(move["rotate"]), segment.center_dist)
    # the distances of the row's first and second point along the line
    beg, end = segment.start, segment.end
    if backwards:
        beg, end = end, beg
    towards_second = -1.0 if backwards else 1.0
    beg += towards_second * move["start"]
    end += towards_second * move["end"]
    length = beg - end if backwards else end - beg
    if not _MIN_LENGTH < length < math.inf:
        raise AnalyzerError("the move leaves no line of a finite length above 0")
    points = le_geometry.LineSegment_f64(
        segment.normal_x,
        segment.normal_y,
        segment.origin_dist,
        min(beg, end),
        max(beg, end),
    ).end_points()
    if backwards:
        points = (*points[2:], *points[:2])
    moved = np.array([*points, segment.normal_x, segment.normal_y], dtype=np.float64)
    if not np.isfinite(moved).all():
        raise AnalyzerError("the move gives a line that is not finite")
    return moved


def _normalization(values: object) -> le_algorithm.NormalizedGroundTruth:
    """Check how normalized ground truth coordinates map onto an image.

    :param values: A ``le_algorithm.NormalizedGroundTruth``, or a mapping with
        any of the keys ``image_width``, ``image_height``, ``reduced_scale``
        and ``offset``.
    :return: The mapping, with the library's values where none was given.
    :raises AnalyzerError: If it is neither, or a value is no finite number.
    """
    if isinstance(values, le_algorithm.NormalizedGroundTruth):
        return values
    if not isinstance(values, Mapping):
        raise AnalyzerError(f"normalized is a mapping, not {type(values).__name__}")
    unknown = [key for key in values if key not in _NORMALIZED_KEYS]
    if unknown:
        offered = ", ".join(_NORMALIZED_KEYS)
        raise AnalyzerError(f"normalized has no value {unknown[0]!r}, one of {offered}")
    given = {key: _finite(key, value) for key, value in values.items()}
    return le_algorithm.NormalizedGroundTruth(**given)


def _literal(value: float | int | bool | str) -> str:
    """Write a parameter's value as Python code.

    :param value: The value.
    :return: An expression that gives it.
    """
    if isinstance(value, float) and not math.isfinite(value):
        return f'float("{value}")'
    return repr(value)


@dataclass(frozen=True, eq=False)
class LineGraph:
    """Which lines are connected, as :meth:`Session.line_graph` gives it.

    :param positions: (n, 2) float64, the image position of each node.
    :param types: The type of each node, a name of ``le_lsd.LineNodeType``:
        ``"Endpoint"`` where one line ends and meets no other, ``"Bend"`` and
        ``"Corner"`` where two pieces of one edge meet, and ``"L"``, ``"T"``,
        ``"Y"``, ``"X"`` or ``"Multi"`` where different edges do.
    :param links: (k, 4) float64, one row per line at a node: the node's
        position, then the point of the line that belongs to it.
    """

    positions: NDArray[np.float64]
    types: tuple[str, ...]
    links: NDArray[np.float64]


class Session:
    """One open analyzer.

    Every array a session hands out is a copy of its own, and every array it
    takes is copied. Each public call runs alone, whatever thread makes it, and
    :attr:`lock` holds the session over several. Each call that changes the
    session raises :attr:`revision` and tells the subscribers.

    The lines of a detection can be changed. Each change is a step that
    :meth:`undo` takes back, and that :meth:`script` repeats. Whatever drops
    the lines drops the steps. A :class:`~lsfm_analyzer.Tool` changes all of
    them at once.
    """

    def __init__(
        self,
        detector: str = "LsdCC",
        *,
        preset_file: str | os.PathLike[str] | None = None,
    ) -> None:
        """Open a session without an image.

        :param detector: One of :data:`DETECTORS`.
        :param preset_file: The file :meth:`apply_preset` reads, ``None`` for
            the copy of ``lsd_presets.json`` an installed package holds, else the
            repository's ``resources/presets/lsd_presets.json``.
        :raises AnalyzerError: If the detector is not offered.
        """
        self._lock = threading.RLock()
        self._revision = 0
        self._listeners: list[Callable[[Change], None]] = []
        # how deep in changing calls, what they have changed so far, and the
        # lines there were before the outermost one
        self._depth = 0
        # the changes whose listeners are running
        self._telling = 0
        self._touched: set[str] = set()
        self._before: NDArray[np.float64] | None = None
        self._preset_file = _PRESET_FILE if preset_file is None else Path(preset_file)
        # the loaded image, that image scaled with noise, and the latter
        # blurred; an array is replaced, never written into
        self._image: NDArray[np.uint8] | None = None
        self._noisy: NDArray[np.uint8] | None = None
        self._prepared: NDArray[np.uint8] | None = None
        self._preprocessing = Preprocessing()
        # the same three for a color image's colors, the latter two made once a
        # color detector needs them
        self._color: NDArray[np.uint8] | None = None
        self._noisy_color: NDArray[np.uint8] | None = None
        self._prepared_color: NDArray[np.uint8] | None = None
        # the Sobel gradient of the prepared image, once something asked for it
        self._gradient: le_imgproc.SobelGradient | None = None
        # by name, the built-in detectors first, then as they were added
        self._factories = dict(_FACTORIES)
        # one instance per detector that was chosen or added
        self._instances: dict[str, le_lsd.LsdBase_f64] = {}
        self._lines: NDArray[np.float64] | None = None
        # the steps since the detection, and the lines the last of them replaced
        self._steps: list[_Step] = []
        self._replaced: deque[NDArray[np.float64]] = deque(maxlen=_UNDO_STEPS)
        # the tool steps to repeat, and whether they have been repeated on the
        # lines of this detection
        self._repeatable: list[tuple[str, dict[str, object]]] = []
        self._repeated = False
        # what the tools show of these lines, by tool name
        self._results: dict[str, tuple[ToolResult, ...]] = {}
        # by name, the built-in ones first; a run works on a copy of a tool
        self._tools: dict[str, Tool] = {kind.name: kind() for kind in _BUILT_IN}
        # the ground truth lines by image name, and the chosen name
        self._truth: dict[str, NDArray[np.float64]] = {}
        self._truth_image: str | None = None
        self._detector = ""
        self.set_detector(detector)

    @property
    def lock(self) -> threading.RLock:
        """Holds the session over several calls: ``with session.lock:``.

        A front end that serves the session waits meanwhile, so do not wait for
        one while you hold it.
        """
        return self._lock

    @property
    def revision(self) -> int:
        """Rises with every call that changes the session."""
        return self._revision

    def subscribe(self, listener: Callable[[Change], None]) -> Callable[[], None]:
        """Be told of every change.

        The listener runs in the thread that made the change, before the call
        returns and while it holds :attr:`lock`, so it has to be quick. What it
        raises is logged, and the call succeeds.

        :param listener: Called with a :class:`Change` after each call that has
            changed the session.
        :return: What ends the subscription, however often it is called.
        """
        with self._lock:
            self._listeners.append(listener)
        subscribed = True

        def unsubscribe() -> None:
            nonlocal subscribed
            with self._lock:
                if subscribed:  # the same listener may have subscribed again
                    subscribed = False
                    self._listeners.remove(listener)

        return unsubscribe

    def _report(self) -> None:
        """Count a change and tell the listeners of it."""
        self._revision += 1
        before, after = self._before, self._lines
        in_place = (
            "detection" not in self._touched
            and before is not None
            and after is not None
            and len(before) == len(after)
        )
        change = Change(
            revision=self._revision,
            parts=frozenset(self._touched),
            keeps_selection="image" not in self._touched
            and (in_place or _same_lines(before, after)),
            from_listener=self._telling > 0,
        )
        self._telling += 1
        try:
            for listener in list(self._listeners):
                try:
                    listener(change)
                except Exception:  # a view's own fault, which the call outlives
                    _LOG.exception("a listener of the session failed")
        finally:
            self._telling -= 1

    @_changing
    def load_example(self, name: str) -> None:
        """Load an example image, and with one that has it, its ground truth.

        Without ground truth of its own, the ground truth there is stays, as it
        does for another image.

        :param name: One of the names of
            ``lsfm_analyzer.examples.available()``; never a path.
        :raises AnalyzerError: If there is no such example, or it cannot be
            loaded.
        """
        if name not in [example.name for example in examples.available()]:
            raise AnalyzerError(f"there is no example {name!r}")
        image, truth = examples.read(name)
        self.load_image(image)
        if truth is not None:
            self.load_ground_truth(truth)

    @_changing
    def load_image(
        self, image: NDArray[np.generic] | bytes | bytearray | memoryview
    ) -> None:
        """Load an image, turn it into gray values and prepare it.

        The colors of a color image are kept for the detectors that read color.
        A file is turned as its EXIF orientation says, so a phone photo stands
        upright; an array is taken as it is.

        :param image: Gray values of shape (h, w) or RGB of shape (h, w, 3), 8
            bit, or the content of an image file.
        :raises AnalyzerError: If the input is no such image, or the scale
            does not fit it; the session then keeps the image it had.
        """
        if isinstance(image, (bytes, bytearray, memoryview)):
            gray, color = _decode(bytes(image))
        elif isinstance(image, np.ndarray):
            gray = _gray(image)
            color = np.array(image, np.uint8, order="C") if image.ndim == 3 else None
        else:
            raise AnalyzerError(
                f"an image is an array or bytes, not {type(image).__name__}"
            )
        noisy = _scaled_noisy(gray, self._preprocessing)
        prepared = _blurred(noisy, self._preprocessing.blur)
        self._image, self._noisy, self._prepared = gray, noisy, prepared
        self._color, self._noisy_color, self._prepared_color = color, None, None
        self._gradient = None
        self._drop_lines()
        self._repeatable = []
        self._touched.add("image")

    @property
    @_locked
    def image(self) -> NDArray[np.uint8]:
        """The loaded image in gray values.

        :raises AnalyzerError: If no image is loaded.
        """
        if self._image is None:
            raise AnalyzerError("no image is loaded")
        return self._image.copy()

    @property
    @_locked
    def prepared_image(self) -> NDArray[np.uint8]:
        """The gray image scaled, with noise and blurred, which detection reads.

        A detector that :attr:`reads_color` reads the colors instead, with the
        same settings applied.

        :raises AnalyzerError: If no image is loaded.
        """
        return self._loaded().copy()

    @_locked
    def _image_key(self) -> object:
        """Give what stands for the prepared image, ``None`` without one.

        It is another object once the image or its preprocessing has changed, so
        a job can tell whether its results are still of the image shown.
        """
        return self._prepared

    @property
    @_locked
    def has_colors(self) -> bool:
        """Whether the loaded image has colors."""
        return self._color is not None

    @property
    @_locked
    def prepared_colors(self) -> NDArray[np.uint8]:
        """The colors with the preprocessing applied, RGB of shape (h, w, 3).

        :raises AnalyzerError: If no image is loaded or it has no colors.
        """
        self._loaded()
        if self._color is None:
            raise AnalyzerError("the image has no colors")
        return self._colored().copy()

    @property
    @_locked
    def preprocessing(self) -> Preprocessing:
        """The settings applied to the loaded image and to every next one."""
        return self._preprocessing

    @_changing
    def set_preprocessing(
        self,
        *,
        scale: float | None = None,
        noise: float | None = None,
        blur: float | None = None,
        interpolation: str | None = None,
    ) -> None:
        """Change preprocessing settings; a change drops the lines.

        The image is prepared from the loaded one anew. The noise is drawn anew
        for a change of scale or noise, of the interpolation of a scaled image,
        and for another image, and cannot be seeded. It stays while only the blur changes. A color image's colors
        get their own noise.

        :param scale: See :class:`Preprocessing`; ``None`` keeps the value.
        :param noise: As above.
        :param blur: As above.
        :param interpolation: As above.
        :raises AnalyzerError: If a value is no number in its range or no
            interpolation, or the scale does not fit the image; all settings
            then stay.
        """
        old = self._preprocessing
        new = replace(
            old,
            scale=old.scale if scale is None else _checked("scale", scale),
            noise=old.noise if noise is None else _checked("noise", noise),
            blur=old.blur if blur is None else _checked("blur", blur),
        )
        if interpolation is not None:
            if interpolation not in SCALINGS:
                raise AnalyzerError(
                    f"interpolation is one of {', '.join(SCALINGS)}, "
                    f"not {interpolation!r}"
                )
            new = replace(new, interpolation=interpolation)
        if new == old:
            return
        # an image that is not scaled is the same with every interpolation
        resampled = new.scale != 1.0 and new.interpolation != old.interpolation
        same = replace(new, interpolation=old.interpolation) == old
        if same and not resampled:
            self._preprocessing = new
            self._touched.add("settings")
            return
        if self._image is not None:
            noisy = self._noisy
            redrawn = (new.scale, new.noise) != (old.scale, old.noise) or resampled
            if noisy is None or redrawn:
                noisy = _scaled_noisy(self._image, new)
            self._prepared = _blurred(noisy, new.blur)
            self._noisy = noisy
            if redrawn:
                self._noisy_color = None
            self._prepared_color = None
            self._gradient = None
            self._drop_lines()
        self._preprocessing = new
        self._touched.add("settings")

    def _loaded(self) -> NDArray[np.uint8]:
        if self._prepared is None:
            raise AnalyzerError("no image is loaded")
        return self._prepared

    def _colored(self) -> NDArray[np.uint8]:
        """Give the colors of the image with the preprocessing applied.

        :return: RGB values, computed once for an image and its settings.
        :raises AnalyzerError: If the loaded image has no colors.
        """
        if self._color is None:
            raise AnalyzerError(f"{self._detector} needs a color image")
        if self._prepared_color is None:
            if self._noisy_color is None:
                self._noisy_color = _scaled_noisy(self._color, self._preprocessing)
            self._prepared_color = _blurred(self._noisy_color, self._preprocessing.blur)
        return self._prepared_color

    def _sobel(self) -> le_imgproc.SobelGradient:
        """Give the Sobel gradient of the prepared image.

        :return: The gradient, computed once for every prepared image.
        :raises AnalyzerError: If no image is loaded.
        """
        image = self._loaded()
        if self._gradient is None:
            gradient = le_imgproc.SobelGradient()
            gradient.process(image)
            self._gradient = gradient
        return self._gradient

    @property
    @_locked
    def detector(self) -> str:
        """The name of the chosen detector."""
        return self._detector

    @property
    @_locked
    def reads_color(self) -> bool:
        """Whether the chosen detector reads the colors of the image."""
        return self._detector in _COLOR_DETECTORS

    @property
    @_locked
    def detectors(self) -> list[str]:
        """The names of the detectors to choose from, the built-in ones first."""
        return list(self._factories)

    @property
    @_locked
    def presets(self) -> list[str]:
        """The presets of the chosen detector, among :data:`PRESETS`.

        Empty where the preset file has none for it or cannot be read.
        """
        try:
            store = le_algorithm.PresetStore(str(self._preset_file))
        except Exception:  # the store raises several types
            return []
        return [name for name in PRESETS if store.has_by_name(self._detector, name)]

    @property
    @_locked
    def has_profile(self) -> bool:
        """Whether the chosen detector has a profile.

        It has one where the part of its name before a space is a detector the
        profiles of ``le_algorithm`` know.
        """
        known = le_algorithm.DetectorProfile.supported_detectors()
        return self._detector.split(" ")[0] in known

    @_changing
    def add_detector(
        self, name: str, factory: Callable[[], le_lsd.LsdBase_f64]
    ) -> None:
        """Offer a further detector; it replaces an added one of the same name.

        Where the preset file and the profiles know the name, the detector has
        their presets and profile. Replacing the chosen one drops the lines.

        :param name: The name to choose it by.
        :param factory: Gives a new detector, a ``le_lsd.LsdBase_f64``, on
            every call, as the detector's class does.
        :raises AnalyzerError: If the name is no text or a built-in detector's,
            or the factory fails or gives something else; the detectors then
            stay.
        """
        text: object = name  # a caller without type checks may give anything
        if not isinstance(text, str) or not text.strip():
            raise AnalyzerError(f"a detector's name is a text, not {name!r}")
        if name in _FACTORIES:
            raise AnalyzerError(f"the detector {name!r} is built in and stays")
        detector = self._made(name, factory)
        self._factories[name] = factory
        self._instances[name] = detector
        if name == self._detector:
            self._drop_lines()
        self._touched.add("settings")

    def _made(
        self, name: str, factory: Callable[[], le_lsd.LsdBase_f64]
    ) -> le_lsd.LsdBase_f64:
        """Make a detector.

        :param name: The detector's name.
        :param factory: What makes it.
        :return: The detector.
        :raises AnalyzerError: If the factory fails or gives something else.
        """
        try:
            detector = factory()
        except Exception as error:  # a package's own code, whatever it raises
            raise AnalyzerError(
                f"the detector {name} cannot be made: {error}"
            ) from error
        if not isinstance(detector, le_lsd.LsdBase_f64):
            raise AnalyzerError(
                f"the detector {name} is a le_lsd.LsdBase_f64, not a "
                f"{type(detector).__name__}"
            )
        return detector

    @_changing
    def set_detector(self, name: str) -> None:
        """Choose the detector; another one drops the lines.

        :param name: One of :attr:`detectors`.
        :raises AnalyzerError: If the detector is not offered.
        """
        # the list compares, so a name that cannot be hashed is refused too
        if name not in self.detectors:
            offered = ", ".join(self.detectors)
            raise AnalyzerError(f"unknown detector {name!r}, one of {offered}")
        if name == self._detector:
            return
        if name not in self._instances:
            self._instances[name] = self._made(name, self._factories[name])
        self._detector = name
        self._drop_lines()
        self._touched.add("settings")

    @_locked
    def fork(self, detector: str | None = None) -> Session:
        """Open a further session on the image of this one.

        The new session reads the same prepared image, the same noise included,
        and has the preprocessing, the detectors, the ground truth and the
        preset file of this one. Its detector has the values the detector has
        here. It has no lines, steps or added tools. Nothing it does changes
        this session, so a detector can be tried while the lines stay.

        :param detector: One of :attr:`detectors`, ``None`` for the chosen one.
        :return: The new session.
        :raises AnalyzerError: If the detector is not offered or cannot be made.
        """
        name = self._detector if detector is None else detector
        if name not in self.detectors:
            offered = ", ".join(self.detectors)
            raise AnalyzerError(f"unknown detector {name!r}, one of {offered}")
        other = Session(preset_file=self._preset_file)
        other._factories = dict(self._factories)
        other.set_detector(name)
        if name in self._instances:
            values = self._instances[name].values()
            made = other._instances[name]
            for key, value in made.values().items():
                if values[key].value != value.value:
                    _set(made, key, values[key].value)
        # the colors get their noise here, so every fork reads the same
        if name in _COLOR_DETECTORS and self._color is not None:
            self._colored()
        # an image's array is replaced, never written into, so it can be shared
        other._image, other._noisy = self._image, self._noisy
        other._prepared = self._prepared
        other._color, other._noisy_color = self._color, self._noisy_color
        other._prepared_color = self._prepared_color
        other._preprocessing = self._preprocessing
        other._truth = dict(self._truth)
        other._truth_image = self._truth_image
        return other

    @_locked
    def parameters(self) -> list[Parameter]:
        """List the parameters of the chosen detector, sorted by name.

        Every detector keeps its own values while another one is chosen.
        """
        detector = self._instances[self._detector]
        texts = detector.descriptions()
        return [
            Parameter(name, value.type_name, value.value, texts[name])
            for name, value in sorted(detector.values().items())
        ]

    @_changing
    def set_parameters(self, values: Mapping[str, object]) -> None:
        """Set parameters of the chosen detector; a change drops the lines.

        All names and types are checked before the first value is set, and the
        detector checks the values.
        A detector may round or clamp a value, which :meth:`parameters` then
        shows.

        :param values: The new values by parameter name. A float parameter
            takes an int too.
        :raises AnalyzerError: If a name is unknown, a value is of another
            type or the detector refuses it; all parameters then stay.
        """
        if not isinstance(values, Mapping):
            raise AnalyzerError(
                f"parameter values are a mapping, not {type(values).__name__}"
            )
        detector = self._instances[self._detector]
        current = detector.values()
        changed: dict[str, float | int | bool | str] = {}
        for name, value in values.items():
            if name not in current:
                raise AnalyzerError(f"{self._detector} has no parameter {name!r}")
            new = _converted(name, current[name].type_name, value)
            if new != current[name].value:
                changed[name] = new
        if not changed:
            return
        # a detector of its own takes the values first, so that a refused one
        # leaves none of the others set
        trial = self._made(self._detector, self._factories[self._detector])
        for name, new in changed.items():
            try:
                _set(trial, name, new)
            except Exception as error:  # OpenCV's errors arrive as several types
                reason = _reason(error)
                # the detectors' own range checks name the parameter and value
                if reason.startswith(f"{name} must "):
                    message = f"{self._detector}: {reason}"
                else:
                    message = f"{self._detector} refuses {name} {new!r}: {reason}"
                raise AnalyzerError(message) from error
        if self.reads_color:
            self._try_together(trial, current, changed)
        for name, new in changed.items():
            _set(detector, name, new)
        self._drop_lines()
        self._touched.add("settings")

    @_changing
    def reset_parameters(self) -> None:
        """Set every parameter of the chosen detector to what a new one has.

        A change drops the lines.
        """
        fresh = self._made(self._detector, self._factories[self._detector])
        current = self._instances[self._detector].values()
        # by their code, as a NaN does not equal itself
        if all(
            _literal(value.value) == _literal(current[name].value)
            for name, value in fresh.values().items()
        ):
            return
        self._instances[self._detector] = fresh
        self._drop_lines()
        self._touched.add("settings")

    def _try_together(
        self,
        trial: le_lsd.LsdBase_f64,
        current: Mapping[str, Parameter],
        changed: Mapping[str, float | int | bool | str],
    ) -> None:
        """Refuse values that a color detector rejects only when it detects.

        How long ``LsdEL RCMG`` takes depends on its mask and its rejection
        together, so it checks them when it detects.

        :param trial: A detector that already holds the changed values.
        :param current: The parameters of the chosen detector.
        :param changed: The new values.
        :raises AnalyzerError: If the detector refuses the values together.
        """
        try:
            for name, parameter in current.items():
                if name not in changed:
                    _set(trial, name, parameter.value)
            trial.detect(np.zeros((16, 16, 3), dtype=np.uint8))
        except Exception as error:  # OpenCV's errors arrive as several types
            raise AnalyzerError(
                f"{self._detector} refuses these values together: {_reason(error)}"
            ) from error

    @_changing
    def apply_preset(self, preset: str) -> None:
        """Set the parameters a preset of the chosen detector names.

        The other parameters keep their values. A change drops the lines.

        :param preset: One of :data:`PRESETS`.
        :raises AnalyzerError: If the preset is not offered, the preset file
            cannot be read or has no such preset for the detector, or a value
            in it does not fit; all parameters then stay.
        """
        if preset not in PRESETS:
            offered = ", ".join(PRESETS)
            raise AnalyzerError(f"unknown preset {preset!r}, one of {offered}")
        try:
            store = le_algorithm.PresetStore(str(self._preset_file))
            entries = store.get_by_name(self._detector, preset)
        except Exception as error:  # the store raises several types
            raise AnalyzerError(
                f"no preset {preset} of {self._detector} from "
                f"{self._preset_file}: {error}"
            ) from error
        self._set_entries(entries)

    def _set_entries(self, entries: Sequence[Mapping[str, object]]) -> None:
        """Set the values of a preset or a profile, as :meth:`set_parameters` does.

        Both name a switch ``True`` or ``False``, also where the detector takes
        it as a whole number, as ``LsdEDLZ`` does with ``validate``.

        :param entries: A ``name`` and a ``value`` each.
        :raises AnalyzerError: If :meth:`set_parameters` does.
        """
        current = self._instances[self._detector].values()
        values: dict[str, object] = {}
        for entry in entries:
            name, value = str(entry["name"]), entry["value"]
            if isinstance(value, bool) and name in _INT_SWITCHES and name in current:
                if current[name].type_name == "int":
                    value = int(value)
            values[name] = value
        self.set_parameters(values)

    @_locked
    def suggest_profile(self) -> ProfileSuggestion:
        """Look at the prepared gray image and suggest a profile for it.

        :return: The image's properties and the values ``le_algorithm``'s
            analyzer suggests for them.
        :raises AnalyzerError: If no image is loaded or it cannot be analyzed.
        """
        image = self._loaded()
        try:
            found = le_algorithm.ImageAnalyzer.analyze(image)
            hints = found.suggest_profile()
        except Exception as error:  # OpenCV's errors arrive as several types
            raise AnalyzerError(f"the image cannot be analyzed: {error}") from error
        return ProfileSuggestion(
            contrast=found.contrast,
            noise_level=found.noise_level,
            edge_density=found.edge_density,
            dynamic_range=found.dynamic_range,
            detail=hints.detail,
            gap_tolerance=hints.gap_tolerance,
            min_length=hints.min_length,
            precision=hints.precision,
            contrast_factor=hints.contrast_factor,
            noise_factor=hints.noise_factor,
        )

    @_changing
    def apply_profile(
        self,
        *,
        detail: float = 50.0,
        gap_tolerance: float = 50.0,
        min_length: float = 50.0,
        precision: float = 50.0,
        contrast_factor: float = 1.0,
        noise_factor: float = 1.0,
    ) -> None:
        """Set the parameters a profile of the chosen detector gives.

        The profile is that of ``le_algorithm.DetectorProfile``. All values in
        the middle and factors of 1 give the detector's ``balanced`` preset.
        The other parameters keep their values. A change drops the lines.

        For an ``LsdEL`` variant the values are carried over to its own
        ``balanced`` preset, and ``grad_kernel_size`` stays.

        :param detail: 0 to 100; more gives lower thresholds and more lines.
        :param gap_tolerance: 0 to 100; more bridges larger gaps.
        :param min_length: 0 to 100; more drops short edges.
        :param precision: 0 to 100; more follows the edges more closely.
        :param contrast_factor: 0.1 to 2, a factor on the thresholds.
        :param noise_factor: 0.5 to 2, a factor on the thresholds.
        :raises AnalyzerError: If a value is no number in its range, the
            detector has no profile, the preset file a variant needs cannot be
            read, or the detector refuses a value; all parameters then stay.
        """
        given = {
            "detail": detail,
            "gap_tolerance": gap_tolerance,
            "min_length": min_length,
            "precision": precision,
            "contrast_factor": contrast_factor,
            "noise_factor": noise_factor,
        }
        values = {name: _checked(name, value) for name, value in given.items()}
        if not self.has_profile:
            raise AnalyzerError(f"{self._detector} has no profile")
        base = self._detector.split(" ")[0]
        profile = le_algorithm.DetectorProfile(
            values["detail"],
            values["gap_tolerance"],
            values["min_length"],
            values["precision"],
        )
        profile.contrast_factor = values["contrast_factor"]
        profile.noise_factor = values["noise_factor"]
        entries = profile.to_params_by_name(base)
        if base == "LsdEL" and self._detector != base:
            try:
                store = le_algorithm.PresetStore(str(self._preset_file))
                entries = store.carry_over(entries, base, self._detector)
            except Exception as error:  # the store raises several types
                raise AnalyzerError(
                    f"no profile of {self._detector} with {self._preset_file}: {error}"
                ) from error
            # the profile means the Sobel kernel, not a variant's filter
            entries = [e for e in entries if e["name"] != "grad_kernel_size"]
        known = self._instances[self._detector].values()
        self._set_entries([e for e in entries if e["name"] in known])

    @_changing
    def detect(self) -> NDArray[np.float64]:
        """Detect the line segments of the prepared image.

        A detector that :attr:`reads_color` gets the colors of the image, with
        the preprocessing applied.

        :return: A new array of shape (n, 6): x1, y1, x2, y2, normal_x and
            normal_y per line.
        :raises AnalyzerError: If no image is loaded, the detector reads color
            and the image has none, or the detector fails.
        """
        image = self._loaded()
        if self.reads_color:
            image = self._colored()
        detector = self._instances[self._detector]
        old, stepped, offered = self._lines, bool(self._steps), self.repeatable
        self._drop_lines()
        try:
            detector.detect(image)
            self._lines = np.array(detector.line_segments_array(), dtype=np.float64)
        except Exception as error:  # OpenCV's errors arrive as several types
            raise AnalyzerError(f"{self._detector} failed: {_reason(error)}") from error
        finally:
            # the same lines, with no step to drop and the same steps to repeat,
            # are no change
            if (
                stepped
                or offered != self.repeatable
                or not _same_lines(old, self._lines)
            ):
                self._touched.add("detection")
        return self._lines.copy()

    @property
    @_locked
    def lines(self) -> NDArray[np.float64] | None:
        """The lines of the last detection as its steps left them, or ``None``.

        A new image, other preprocessing, another detector or a changed
        parameter drops them.
        """
        return None if self._lines is None else self._lines.copy()

    def _drop_lines(self) -> None:
        """Forget the lines and the steps that changed them.

        The tool steps among them stay to be repeated. A history without one of
        the person's own, only with repeated ones or none, leaves those of the
        earlier history, so that a repetition cut short loses nothing.
        """
        if any(step.again is not None and not step.repeated for step in self._steps):
            self._repeatable = [s.again for s in self._steps if s.again is not None]
        self._repeated = False
        self._lines = None
        self._drop_results()
        self._steps.clear()
        self._replaced.clear()

    def _drop_results(self) -> None:
        """Forget what the tools show, as it was of other lines."""
        if self._results:
            self._touched.add("results")
            self._results.clear()

    def _row(self, line: object) -> tuple[NDArray[np.float64], int]:
        """Find a line by its index.

        :param line: The line's row in the lines.
        :return: All lines, not to be written into, and the index.
        :raises AnalyzerError: If there are no lines, or not this one.
        """
        if self._lines is None:
            raise AnalyzerError("there are no lines before a detect()")
        if not _inside(line, len(self._lines)):
            raise AnalyzerError(
                f"no line {line!r} among the {len(self._lines)} detected ones"
            )
        return self._lines, int(line)  # type: ignore[call-overload]

    @_locked
    def moved_line(
        self,
        line: int | np.integer[Any],
        *,
        shift: float = 0.0,
        rotate: float = 0.0,
        start: float = 0.0,
        end: float = 0.0,
    ) -> NDArray[np.float64]:
        """Tell where a move would put a line, and change nothing.

        The values apply in the order of the parameters.

        :param line: The line's row in :attr:`lines`.
        :param shift: Pixels along the line's normal, against it if negative.
        :param rotate: Degrees about the line's center, clockwise on screen.
        :param start: Pixels the first end point moves along the line, positive
            towards the second point.
        :param end: As ``start``, for the second end point.
        :return: The moved line, a new array of shape (6,).
        :raises AnalyzerError: If there are no lines, the line is none, a value
            is no finite number, or nothing would be left of the line.
        """
        lines, index = self._row(line)
        move = {"shift": shift, "rotate": rotate, "start": start, "end": end}
        return _moved(lines[index], _checked_move(move))

    def _placed(
        self, line: object, move: Mapping[str, float] | None
    ) -> NDArray[np.float64]:
        """Give the row of a line, or where a move would put it.

        :param line: The line's row in the lines.
        :param move: The values of a move, ``None`` for none.
        :return: The row, not to be written into.
        :raises AnalyzerError: As :meth:`moved_line`.
        """
        lines, index = self._row(line)
        row: NDArray[np.float64] = lines[index]
        if move is not None:
            row = _moved(row, _checked_move(move))
        return row

    @_changing
    def move_line(
        self,
        line: int | np.integer[Any],
        *,
        shift: float = 0.0,
        rotate: float = 0.0,
        start: float = 0.0,
        end: float = 0.0,
    ) -> None:
        """Move a line, as a step; a move by nothing is none.

        The values are those of :meth:`moved_line`.

        :raises AnalyzerError: As :meth:`moved_line`; the lines then stay.
        """
        lines, index = self._row(line)
        move = _checked_move(
            {"shift": shift, "rotate": rotate, "start": start, "end": end}
        )
        changed = lines.copy()
        changed[index] = _moved(lines[index], move)
        given = "".join(f", {name}={value!r}" for name, value in move.items() if value)
        self._commit(
            changed, f"Move line {index}", f"session.move_line({index}{given})"
        )

    @_changing
    def set_line(
        self,
        line: int | np.integer[Any],
        x1: float,
        y1: float,
        x2: float,
        y2: float,
    ) -> None:
        """Set the end points of a line, as a step.

        The line runs from the first point to the second. Its normal is
        perpendicular to it, on the side the normal was. The end points the line
        has already are no step.

        :param line: The line's row in :attr:`lines`.
        :param x1: The first point's column.
        :param y1: The first point's row.
        :param x2: The second point's column.
        :param y2: The second point's row.
        :raises AnalyzerError: If there are no lines, the line is none, a value
            is no finite number, or the points coincide or are too far apart;
            the lines then stay.
        """
        lines, index = self._row(line)
        given = {"x1": x1, "y1": y1, "x2": x2, "y2": y2}
        points = [_finite(name, value) for name, value in given.items()]
        if points == lines[index, :4].tolist():
            return
        length = math.hypot(points[2] - points[0], points[3] - points[1])
        if not _MIN_LENGTH < length < math.inf:
            raise AnalyzerError("a line has a finite length above 0 between its ends")
        segment = le_geometry.LineSegment_f64.from_endpoints(*points)
        nx, ny = segment.normal_x, segment.normal_y
        if nx * lines[index, 4] + ny * lines[index, 5] < 0:
            nx, ny = -nx, -ny
        changed = lines.copy()
        changed[index] = [*points, nx, ny]
        values = ", ".join(repr(value) for value in points)
        self._commit(
            changed, f"Set line {index}", f"session.set_line({index}, {values})"
        )

    @_locked
    def quality_surface(
        self,
        line: int | np.integer[Any],
        *,
        shift: float = 1.0,
        rotation: float = 1.0,
        samples: int | np.integer[Any] = 41,
        interpolation: str = "bilinear",
        move: Mapping[str, float] | None = None,
        layer: str | None = None,
        step: float = 1.0,
        points: int | np.integer[Any] = 0,
        fast: bool = False,
    ) -> QualitySurface:
        """Sample the quality of a line around it, and change nothing.

        The quality is what the tool ``Optimize position`` maximizes. A shift
        and a rotation mean what they do for :meth:`moved_line`.

        :param line: The line's row in :attr:`lines`.
        :param shift: The shifts run from minus to plus this, in pixels, above 0
            and at most 20.
        :param rotation: As ``shift``, in degrees and at most 45.
        :param samples: How many shifts and how many rotations, odd, from 3 to
            101.
        :param interpolation: ``"nearest"``, ``"nearest_round"``,
            ``"bilinear"`` or ``"bicubic"``.
        :param move: Sample around where this move would put the line, as for
            :meth:`profile`.
        :param layer: The name of one of :meth:`layers` whose values are the
            quality, such as ``"mag"``, ``None`` for the linear Sobel magnitude
            of the prepared image. A detector may hold its magnitude squared.
        :param step: Pixels between two samples along the line, from 0.1 to
            1000.
        :param points: If above 0, take that many samples along each line, from
            its first end to its second, instead of one every ``step`` pixels;
            at most 10000.
        :param fast: Sample at whole pixels along the line's longer axis, which
            is faster and slightly different.
        :return: The surface, in arrays of its own.
        :raises AnalyzerError: If there are no lines, the line is none, a value
            is out of its range, as :meth:`moved_line` for the move, or as
            :meth:`layer_image` for the layer.
        """
        row = self._placed(line, move)
        optimizer = le_algorithm.PrecisionOptimize(
            {
                "search_range_d": _range("shift", shift),
                "search_range_r": _range("rotation", rotation),
                "interpolation": _INTERPOLATIONS.index(_interpolation(interpolation)),
                **_sampling(step, points, fast),
            }
        )
        count = _samples(samples)
        segment, _ = segment_of(row)
        magnitude = (
            np.asarray(self._sobel().magnitude())
            if layer is None
            else _float32(self._layer(layer), layer)
        )
        # only the part of a line inside the image is read
        reach = min(segment.end - segment.start, math.hypot(*magnitude.shape))
        per_line = points if points else reach / step + 1
        if count * count * per_line > _MAX_SURFACE_READS:
            raise AnalyzerError(
                f"{count} samples read too much of a line this long: take fewer"
            )
        values, *found = optimizer.surface(magnitude, segment, count, count)
        return QualitySurface(np.array(values, dtype=np.float64), *found)

    @_locked
    def gradient_arrows(
        self,
        *,
        cell: int | np.integer[Any] = 1,
        threshold: float = 10.0,
        scaled: bool = True,
    ) -> NDArray[np.float32]:
        """Compute arrows of the Sobel gradient of the prepared image.

        One arrow per square block of pixels, along the block's mean gradient and
        centered on it, as ``le_imgproc.gradient_arrows`` makes them. No
        detection is needed.

        :param cell: Width and height of a block in pixels, from 1 to 100.
        :param threshold: A block has an arrow if its mean magnitude is above
            this, at least 0; a step of one gray value has the magnitude 4.
        :param scaled: Length by the gradient's length, the longest as long as a
            block is wide; without it every arrow is that long.
        :return: A new float32 array (n, 4): x1, y1, x2, y2 in pixels, from the
            darker to the brighter side.
        :raises AnalyzerError: If no image is loaded, a value is none of these,
            or the cell cuts the image into more than ten million blocks.
        """
        size, least = self._arrow_blocks(cell, threshold, scaled)
        gradient = self._sobel()
        arrows = le_imgproc.gradient_arrows(
            gradient.gx(),
            gradient.gy(),
            gradient.magnitude(),
            size,
            least,
            bool(scaled),
        )
        return np.array(arrows, dtype=np.float32).reshape(-1, 4)

    @_locked
    def phase_arrows(
        self,
        *,
        cell: int | np.integer[Any] = 1,
        threshold: float = 10.0,
        scaled: bool = True,
        direction: bool = False,
    ) -> NDArray[np.float32]:
        """Compute arrows of the phase of a quadrature detector's responses.

        One arrow per square block of pixels, at the mean of the phase of the
        block's pixels, each weighted by its energy, as
        ``le_imgproc.angle_arrows`` makes them. An arrow of phase 0, a step
        edge, points right, one of a line, a phase of pi / 2 or -pi / 2, down or
        up. It reads the layers ``phase`` and ``energy`` of the last detection,
        and with ``direction`` the layer ``dir``.

        :param cell: Width and height of a block in pixels, from 1 to 100.
        :param threshold: A block has an arrow if its mean energy is above this,
            at least 0.
        :param scaled: Length by the block's mean energy, the longest as long as
            a block is wide; without it every arrow is that long.
        :param direction: Turn each arrow by the gradient direction of its
            pixels, the sum of direction and phase.
        :return: A new float32 array (n, 4): x1, y1, x2, y2 in pixels.
        :raises AnalyzerError: As :meth:`layer_image`, such as for a detector
            without these layers or without a detection, or if a value is none
            of these, or the cell cuts the image into more than ten million
            blocks.
        """
        size, least = self._arrow_blocks(cell, threshold, scaled)
        if not isinstance(direction, (bool, np.bool_)):
            raise AnalyzerError(f"direction is true or false, not {direction!r}")
        angle = np.asarray(self._layer("phase"), dtype=np.float64)
        if direction:
            angle = angle + np.asarray(self._layer("dir"), dtype=np.float64)
        arrows = le_imgproc.angle_arrows(
            angle, self._layer("energy"), size, least, bool(scaled)
        )
        return np.array(arrows, dtype=np.float32).reshape(-1, 4)

    def _arrow_blocks(
        self, cell: int | np.integer[Any], threshold: float, scaled: bool
    ) -> tuple[int, float]:
        """Check the values of arrows and give the cell and the threshold."""
        if not (_inside(cell, _MAX_CELL + 1) and cell >= 1):
            raise AnalyzerError(
                f"cell is a whole number from 1 to {_MAX_CELL}, not {cell!r}"
            )
        size: int = int(cell)
        least = _finite("threshold", threshold)
        if least < 0:
            raise AnalyzerError(f"threshold is at least 0, not {threshold!r}")
        if not isinstance(scaled, (bool, np.bool_)):
            raise AnalyzerError(f"scaled is true or false, not {scaled!r}")
        height, width = self._loaded().shape
        blocks = math.ceil(height / size) * math.ceil(width / size)
        if blocks > _MAX_ARROWS:
            raise AnalyzerError(
                f"cell {size} cuts the image into {blocks} blocks, more than "
                f"{_MAX_ARROWS}: take a larger cell"
            )
        return size, least

    @_changing
    def load_ground_truth(
        self,
        data: bytes | bytearray | memoryview | str,
        normalized: le_algorithm.NormalizedGroundTruth
        | Mapping[str, float]
        | None = None,
    ) -> None:
        """Load a ground truth file; it replaces the one there was.

        ``le_algorithm.parse_ground_truth`` reads it, strictly and within
        bounds. A file of one image is chosen at once, one of several waits for
        :meth:`select_ground_truth`. Ground truth stays when the image changes.

        :param data: The content of the file, never its path.
        :param normalized: For normalized coordinates, how they map onto an
            image: a ``le_algorithm.NormalizedGroundTruth`` or a mapping of its
            values, empty for the defaults. The rows of the prepared image, as
            it is now, flip them.
        :raises AnalyzerError: If the content is refused or holds no line, or a
            normalized one is loaded without an image; the ground truth there
            was then stays.
        """
        if isinstance(data, (bytearray, memoryview)):
            data = bytes(data)
        if not isinstance(data, (bytes, str)):
            raise AnalyzerError(
                f"ground truth is bytes or str, not {type(data).__name__}"
            )
        options = None if normalized is None else _normalization(normalized)
        rows = 0 if options is None else self._loaded().shape[0]
        try:
            truth = le_algorithm.parse_ground_truth(data, options, rows)
        except UnicodeError as error:  # a str with a lone surrogate
            raise AnalyzerError("the ground truth is no UTF-8 text") from error
        except ValueError as error:
            raise AnalyzerError(str(error)) from error
        if not truth:
            raise AnalyzerError("the file holds no ground truth line")
        self._truth = truth
        self._truth_image = next(iter(truth)) if len(truth) == 1 else None
        self._touched.add("truth")

    @property
    @_locked
    def ground_truth_images(self) -> list[str]:
        """The image names of the ground truth, in the order of the file.

        A file without names has the one name ``""``. Empty without ground
        truth.
        """
        return list(self._truth)

    @property
    @_locked
    def ground_truth_image(self) -> str | None:
        """The chosen image name of the ground truth, ``None`` if none is."""
        return self._truth_image

    @_changing
    def select_ground_truth(self, name: str) -> None:
        """Choose the image of the ground truth.

        :param name: One of :attr:`ground_truth_images`.
        :raises AnalyzerError: If there is no ground truth or no such image; the
            choice then stays.
        """
        if not self._truth:
            raise AnalyzerError("no ground truth is loaded")
        # the list compares, so a name that cannot be hashed is refused too
        if name not in list(self._truth):
            raise AnalyzerError(f"the ground truth has no image {name!r}")
        if name != self._truth_image:
            self._truth_image = name
            self._touched.add("truth")

    @property
    @_locked
    def ground_truth(self) -> NDArray[np.float64] | None:
        """The ground truth lines of the chosen image, a new array (n, 4).

        Each row is x1, y1, x2 and y2; ``None`` while no image is chosen.
        """
        if self._truth_image is None:
            return None
        return self._truth[self._truth_image].copy()

    @_changing
    def clear_ground_truth(self) -> None:
        """Forget the ground truth."""
        if self._truth:
            self._touched.add("truth")
        self._truth = {}
        self._truth_image = None

    def _chosen_truth(self) -> NDArray[np.float64]:
        """Give the ground truth lines of the chosen image.

        :return: The lines, not to be written into.
        :raises AnalyzerError: If none is loaded, or no image of it is chosen.
        """
        if not self._truth:
            raise AnalyzerError("no ground truth is loaded")
        if self._truth_image is None:
            raise AnalyzerError(
                f"choose one of the {len(self._truth)} images of the ground truth"
            )
        return self._truth[self._truth_image]

    def _measured(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Give what a measurement compares: the truth lines and all lines.

        :return: Both, not to be written into.
        :raises AnalyzerError: If one of them is missing, or they make more
            pairs than a measurement reads.
        """
        truth = self._chosen_truth()
        if self._lines is None:
            raise AnalyzerError("there are no lines before a detect()")
        if len(truth) * len(self._lines) > _MAX_PAIRS:
            raise AnalyzerError(
                f"{len(truth)} truth lines and {len(self._lines)} lines are more "
                f"than {_MAX_PAIRS} pairs"
            )
        return truth, self._lines

    @_locked
    def evaluate(self, threshold: float = 5.0) -> Evaluation:
        """Score the lines against the ground truth of the chosen image.

        :param threshold: The largest mean distance of the end points of a pair
            in pixels, 0.5 to 50.
        :return: The scores and each one's partner.
        :raises AnalyzerError: If there is no ground truth, no chosen image or
            no detection, the threshold is out of range, there are more than
            20,000,000 pairs of a truth line and a line, or a line cannot be
            measured.
        """
        low, high = _THRESHOLDS
        number = _finite("threshold", threshold)
        if not low <= number <= high:
            raise AnalyzerError(
                f"threshold is from {low:g} to {high:g}, not {threshold!r}"
            )
        truth, lines = self._measured()
        try:
            measure = le_algorithm.AccuracyMeasure_f64(number)
            pairs = measure.match_rows(lines, truth)
            scores = measure.evaluate_rows(lines, truth)
            sap = measure.structural_ap_rows(lines, truth)
        except ValueError as error:  # a line that is not finite
            raise AnalyzerError(str(error)) from error
        line_truth = np.full(len(lines), -1, dtype=np.int32)
        truth_line = np.full(len(truth), -1, dtype=np.int32)
        line_truth[pairs[:, 0]] = pairs[:, 1]
        truth_line[pairs[:, 1]] = pairs[:, 0]
        return Evaluation(
            precision=scores.precision,
            recall=scores.recall,
            f1=scores.f1,
            sap=sap,
            true_positives=scores.true_positives,
            false_positives=scores.false_positives,
            false_negatives=scores.false_negatives,
            truth_count=len(truth),
            line_truth=line_truth,
            truth_line=truth_line,
        )

    @_locked
    def match_ground_truth(
        self,
        distance: float | None = 1.5,
        angle: float | None = 4.0,
        error: float | None = 1.0,
    ) -> Matches:
        """Find for every truth line all lines that pass the checks.

        ``le_algorithm.match_ground_truth`` does, as the application's Ground
        Truth Inspector matches: a line can match several truth lines, and a
        truth line several lines. ``None`` leaves a check out; one has to stay.

        :param distance: The largest distance of both end points of a line to
            the infinite truth line in pixels, 0 to 500,000.
        :param angle: The largest angle between the orientations in degrees,
            0 to 180.
        :param error: The largest error value in pixels, 0 to 500,000.
        :return: The matches.
        :raises AnalyzerError: If there is no ground truth, no chosen image or
            no detection, a check is out of range or none is set, there are
            more than 20,000,000 pairs of a truth line and a line or more than
            1,000,000 matches, or a line cannot be measured.
        """
        given = {"distance": distance, "angle": angle, "error": error}
        checks: dict[str, float | None] = dict.fromkeys(given)
        for name, value in given.items():
            if value is None:
                continue
            number = _finite(name, value)
            most = _CHECK_RANGES[name]
            if not 0 <= number <= most:
                raise AnalyzerError(f"{name} is from 0 to {most:g}, not {value!r}")
            checks[name] = number
        if all(value is None for value in checks.values()):
            raise AnalyzerError("at least one of distance, angle and error is needed")
        truth, lines = self._measured()
        try:
            pairs, values = le_algorithm.match_ground_truth(
                truth,
                lines,
                max_distance=checks["distance"],
                max_angle=checks["angle"],
                max_error=checks["error"],
                max_matches=_MAX_MATCHES,
            )
        except ValueError as fault:
            # the library's two faults: the bound, and a line that is not finite
            if "too many matches" in str(fault):
                raise AnalyzerError(
                    f"more than {_MAX_MATCHES} matches: tighten a check"
                ) from fault
            raise AnalyzerError(str(fault)) from fault
        return Matches(pairs, values, lines[pairs[:, 1]])

    @_locked
    def compare_to_truth(
        self, truth: int | np.integer[Any], line: int | np.integer[Any]
    ) -> NDArray[np.float64]:
        """Compare any truth line with any line, whether they match or not.

        :param truth: The truth line's row in :attr:`ground_truth`.
        :param line: The line's row in :attr:`lines`.
        :return: A new float64 array (5,): the values of :class:`Matches`, but
            the two distances are signed, positive on the side of the truth
            line's normal. The error value is NaN for a line that crosses the
            truth line so that both ends project onto the crossing point.
        :raises AnalyzerError: If there is no ground truth, no chosen image or
            no detection, one of the two is none, or cannot be measured.
        """
        rows = self._chosen_truth()
        if not _inside(truth, len(rows)):
            raise AnalyzerError(f"no truth line {truth!r} among the {len(rows)}")
        lines, index = self._row(line)
        try:
            return le_algorithm.compare_to_truth(rows[int(truth)], lines[index])
        except ValueError as fault:
            raise AnalyzerError(str(fault)) from fault

    @_changing
    def add_tool(self, tool: Tool | type[Tool]) -> None:
        """Offer a tool; it replaces an added one of the same name.

        :param tool: A :class:`~lsfm_analyzer.Tool`, or a subclass of it that
            takes no argument.
        :raises AnalyzerError: If it is no tool, cannot be made, has no name,
            tab or description text, or has the name of a built-in one; the
            tools then stay.
        """
        if isinstance(tool, type) and issubclass(tool, Tool):
            kind = tool
            try:
                tool = kind()
            except Exception as error:  # a tool's own code
                raise AnalyzerError(
                    f"the tool {kind.__name__} cannot be made: {error}"
                ) from error
        if not isinstance(tool, Tool):
            raise AnalyzerError(f"a tool is a Tool or a subclass of it, not {tool!r}")
        for attribute in ("name", "tab", "description"):
            text = getattr(tool, attribute)
            needed = attribute != "description"
            if not isinstance(text, str) or (needed and not text.strip()):
                raise AnalyzerError(
                    f"the tool {type(tool).__name__} needs a text as {attribute}, "
                    f"not {text!r}"
                )
        if any(tool.name == kind.name for kind in _BUILT_IN):
            raise AnalyzerError(f"the tool {tool.name!r} is built in and stays")
        self._tools[tool.name] = tool
        if self._results.pop(tool.name, None):
            self._touched.add("results")
        self._touched.add("tools")

    @_locked
    def tools(self) -> list[ToolInfo]:
        """List the tools, the built-in ones first, then as they were added."""
        return [describe(tool) for tool in self._tools.values()]

    @_changing
    def run_tool(
        self,
        name: str,
        values: Mapping[str, object] | None = None,
        *,
        selected: int | np.integer[Any] | None = None,
    ) -> tuple[ToolResult, ...]:
        """Run a tool: new lines become one step named after it.

        A tool that returns no lines, or the lines as they are, makes no step.
        What it shows besides lines is returned and, unless the tool follows the
        selection, kept in :attr:`tool_results`.

        :param name: The name of one of :meth:`tools`.
        :param values: Its values by name; the others keep their defaults.
        :param selected: The row of the selected line, ``None`` or -1 for none.
        :return: The results of the run besides lines, in the tool's order.
        :raises AnalyzerError: If there is no such tool or no lines, a value or
            the selected line is none, the tool fails, returns something else or
            too much, or returns lines although it follows the selection; the
            lines and results then stay.
        """
        return self._run(name, values, selected)

    @property
    @_locked
    def tool_results(self) -> dict[str, tuple[ToolResult, ...]]:
        """What the tools show of the lines, by tool name.

        A tool's latest run sets its results, one without results removes them.
        Whatever changes or drops the lines removes those of the other tools. A
        tool that follows the selection has none here: what it shows belongs to
        the line that whoever ran it had selected.
        """
        return dict(self._results)

    def _run(
        self,
        name: str,
        values: Mapping[str, object] | None,
        selected: int | np.integer[Any] | None,
        *,
        repeated: bool = False,
    ) -> tuple[ToolResult, ...]:
        """Run a tool as :meth:`run_tool` does.

        :param repeated: Whether :meth:`repeat_steps` runs it, which makes a
            step even of a run that changes nothing.
        :return: The results of the run besides lines.
        """
        # compared one by one, so a name that cannot be hashed is refused too
        tool = next((one for key, one in self._tools.items() if key == name), None)
        if tool is None:
            offered = ", ".join(self._tools)
            raise AnalyzerError(f"unknown tool {name!r}, one of {offered}")
        lines = self._lines
        if lines is None:
            raise AnalyzerError(f"{name}: there are no lines before a detect()")
        chosen = None
        if _inside(selected, len(lines)):
            chosen = int(selected)  # type: ignore[arg-type]
        elif not _is_none_selected(selected):
            raise AnalyzerError(
                f"{name}: no line {selected!r} among the {len(lines)} there are"
            )
        if values is None:
            values = {}
        if not isinstance(values, Mapping):
            raise AnalyzerError(
                f"{name}: values are a mapping, not {type(values).__name__}"
            )
        known = declared(type(tool))
        given = {}
        for key, value in values.items():
            if key not in known:
                raise AnalyzerError(f"{name} has no value {key!r}")
            try:
                given[key] = known[key].checked(value)
            except ValueError as error:
                raise AnalyzerError(f"{name}: {key} {error}") from error
        try:
            run = copy.copy(tool)
            vars(run).update(
                {key: given.get(key, value.default) for key, value in known.items()}
            )
            names = [layer.name for layer in self.layers()]
            parameters = {p.name: p.value for p in self.parameters()}
            view = ToolView(
                lines, self._loaded(), chosen, self._layer, names, parameters
            )
            follows = type(tool).follows
            result, results = split(run.run(view))
            if result is not None and follows:
                raise TypeError("a tool that follows the selection returns no Lines")
        except Exception as error:  # a tool's own code
            raise AnalyzerError(
                f"{name} failed: {type(error).__name__}: {error}"
            ) from error
        if result is None and not repeated:
            if not follows:
                self._keep(name, results)
            return results
        arguments = [repr(name)]
        if given:
            pairs = ", ".join(f"{k!r}: {_literal(v)}" for k, v in given.items())
            arguments.append(f"{{{pairs}}}")
        if chosen is not None:
            arguments.append(f"selected={chosen}")
        code = f"session.run_tool({', '.join(arguments)})"
        if type(tool) not in _BUILT_IN:
            code = (
                f"# The script does not add the tool {name!r}: add it with "
                f"session.add_tool() before this line.\n{code}"
            )
        # a selected line's number means another line after a new detection
        named = chosen is not None and view.selected_read
        again = None if named else (name, given)
        changed = lines if result is None else result.lines
        self._commit(changed, name, code, again, repeated=repeated)
        if not follows:
            self._keep(name, results)
        return results

    def _keep(self, name: str, results: tuple[ToolResult, ...]) -> None:
        """Set what a tool shows of the lines, its latest run last."""
        if self._results.pop(name, None) or results:
            self._touched.add("results")
        if results:
            self._results[name] = results

    def _commit(
        self,
        lines: NDArray[np.float64],
        name: str,
        code: str | None,
        again: tuple[str, dict[str, object]] | None = None,
        *,
        repeated: bool = False,
    ) -> None:
        """Replace the lines, as a step; the same lines are none unless repeated.

        :param lines: The new lines, of shape (n, 6); they are copied.
        :param name: The text that names the step.
        :param code: The statement of :meth:`script` that repeats it, ``None``
            where a script cannot.
        :param again: The tool run :meth:`repeat_steps` repeats it with.
        :param repeated: Whether :meth:`repeat_steps` makes the step.
        :raises AnalyzerError: If there are no lines to replace.
        """
        if self._lines is None:
            raise AnalyzerError("there are no lines before a detect()")
        changed = np.array(lines, dtype=np.float64)
        same = _same_lines(changed, self._lines)
        if same and not repeated:
            return
        if not same:
            self._drop_results()
        self._replaced.append(self._lines)
        self._steps.append(_Step(name, code, again, repeated))
        self._lines = changed
        self._touched.add("lines")

    @_changing
    def undo(self) -> None:
        """Take back the last step; at least the last 50 can be.

        :raises AnalyzerError: If there is no step, or its lines are no longer
            kept.
        """
        if not self._replaced:
            if self._steps:
                raise AnalyzerError(f"only the last {_UNDO_STEPS} steps can be undone")
            raise AnalyzerError("there is no step to undo")
        previous = self._replaced.pop()
        if not _same_lines(previous, self._lines):
            self._drop_results()
        self._lines = previous
        self._touched.add("lines")
        # with the last repeated step gone, they may be repeated again
        if self._steps.pop().repeated and not any(s.repeated for s in self._steps):
            self._repeated = False

    @property
    @_locked
    def steps(self) -> list[str]:
        """The names of the steps since the detection, the oldest first."""
        return [step.name for step in self._steps]

    @property
    @_locked
    def previous_lines(self) -> NDArray[np.float64] | None:
        """The lines before the last step, a new array.

        ``None`` where there is no step, or its lines are no longer kept, as for
        :meth:`undo`.
        """
        return self._replaced[-1].copy() if self._replaced else None

    @property
    @_locked
    def repeatable(self) -> list[str]:
        """The names of the tool steps :meth:`repeat_steps` runs, in order.

        They are those of the last dropped history with tool steps of its own: a
        detection drops the history, and so does a changed setting before it.
        Moves, set lines and tool runs that read a selected line are not among
        them, as a line's number means another line afterwards. A new image
        drops them. After :meth:`repeat_steps` there is none until the next
        detection, or until every step it made is undone.
        """
        return [] if self._repeated else [name for name, _ in self._repeatable]

    @_changing
    def repeat_steps(self) -> None:
        """Run the :attr:`repeatable` tool steps again, as steps.

        Each makes a step, one that changes nothing too, so that the next
        detection offers all of them again.

        :raises AnalyzerError: If there is none, or as :meth:`run_tool` for the
            first one that fails; the steps made before it stay.
        """
        if not self.repeatable:
            raise AnalyzerError("there is no tool step to repeat")
        # without lines the first run is refused and nothing is used up
        self._repeated = self._lines is not None
        if self._repeated:  # repeatable is empty from here on
            self._touched.add("lines")
        for name, values in self._repeatable:
            self._run(name, values, None, repeated=True)

    @_locked
    def script(self) -> str:
        """Write a script that repeats the lines of this session.

        It chooses the detector, loads the image from a path the reader fills
        in, sets the preprocessing and the parameters that differ from a new
        detector's, detects and repeats the steps. A comment says where it cannot
        repeat them exactly: for added noise, and for an added detector or tool,
        which the reader has to add.

        :return: The Python source.
        """
        source = [
            "# Repeats the lines of a Line Analyzer session.",
            "from pathlib import Path",
            "",
            "from lsfm_analyzer import Session",
            "",
            'IMAGE = "path/to/image"  # fill in the image file of the session',
            "",
        ]
        if self._detector in _FACTORIES:
            source.append(f"session = Session({self._detector!r})")
        else:
            source += [
                "session = Session()",
                f"# The script does not add the detector {self._detector!r}: add it "
                "with session.add_detector() before the next line.",
                f"session.set_detector({self._detector!r})",
            ]
        source.append("session.load_image(Path(IMAGE).read_bytes())")
        unset = asdict(Preprocessing())
        settings = ", ".join(
            f"{name}={value!r}"
            for name, value in asdict(self._preprocessing).items()
            if value != unset[name]
        )
        if settings:
            source.append(f"session.set_preprocessing({settings})")
        if self._preprocessing.noise:
            source.append(
                "# The added noise is random: the lines differ from the session's, "
                "and a step may change another line."
            )
        factory = self._factories[self._detector]
        defaults = self._made(self._detector, factory).values()
        current = self._instances[self._detector].values()
        values = [
            f"        {name!r}: {_literal(value.value)},"
            for name, value in sorted(current.items())
            # by their code, as a NaN does not equal itself
            if _literal(value.value) != _literal(defaults[name].value)
        ]
        if values:
            source += ["session.set_parameters(", "    {", *values, "    }", ")"]
        source.append("session.detect()")
        for step in self._steps:
            if step.code is None:
                source.append(
                    f"# The step {step.name!r} cannot be repeated by this script: "
                    "the lines differ from here on."
                )
            else:
                source.append(step.code)
        return "\n".join(source) + "\n"

    @_locked
    def csv(self) -> str:
        """Write the lines as CSV.

        :return: A header and one row of x1, y1, x2, y2, normal_x and normal_y
            per line, every number with all of its digits.
        :raises AnalyzerError: If there are no lines.
        """
        if self._lines is None:
            raise AnalyzerError("there are no lines before a detect()")
        return lines_csv(self._lines)

    @_locked
    def latex(self, before: Matches, after: Matches) -> str:
        """Write two sets of matches as LaTeX tables.

        The tables are those of the application's Ground Truth Inspector: the
        lines of the earlier matches, those of the later ones and, where both
        sets have as many, the changes of the errors. The captions name the
        chosen image of the ground truth.

        :param before: What :meth:`match_ground_truth` gave earlier.
        :param after: What it gives now.
        :return: The LaTeX source.
        """
        image = self._truth_image or ""
        return comparison_latex(
            before.values, before.lines, after.values, after.lines, image
        )

    @_locked
    def layers(self) -> list[Layer]:
        """List the layers of the chosen detector; needs no image."""
        return self._listed_layers()

    def _listed_layers(self) -> list[Layer]:
        detector = self._instances[self._detector]
        layers = [
            Layer(entry.name, entry.description)
            for entry in detector.image_data_descriptor()
        ]
        own = any(layer.name == _EDGE_SEGMENTS for layer in layers)
        if hasattr(detector, "segment_map") and not own:
            layers.append(
                Layer(
                    _EDGE_SEGMENTS,
                    "The edge segments the lines were fitted to: at each pixel "
                    "the segment's index, -1 outside every segment.",
                )
            )
        return layers

    @_locked
    def line_graph(self) -> LineGraph:
        """Find which of the lines are connected.

        ``le_lsd.LineGraphBuilder`` builds the graph with its default settings:
        from the detector's last detection, or, once steps have changed the
        lines, from the lines themselves and the gradient of the prepared image.

        :return: The graph of :attr:`lines`.
        :raises AnalyzerError: If there are no lines, or the builder fails.
        """
        if self._lines is None:
            raise AnalyzerError("there is no line graph before a detect()")
        builder = le_lsd.LineGraphBuilder_f64()
        try:
            if self._steps:
                gradient = self._sobel()
                graph = builder.build(
                    [segment_of(row)[0] for row in self._lines],
                    gradient.gx(),
                    gradient.gy(),
                )
            else:
                graph = builder.build(self._instances[self._detector])
        except Exception as error:  # OpenCV's errors arrive as several types
            raise AnalyzerError(f"the line graph failed: {_reason(error)}") from error
        kinds = {int(v): k for k, v in le_lsd.LineNodeType.__members__.items()}
        positions = np.array(graph.node_positions, dtype=np.float64).reshape(-1, 2)
        types = tuple(kinds[int(value)] for value in graph.node_types)
        # edge i of the graph is line i, which it may run the other way round
        offsets = np.asarray(graph.node_offsets, dtype=np.int64)
        nodes = np.repeat(np.arange(len(types)), np.diff(offsets))
        line = np.asarray(graph.incidence_lines, dtype=np.int64)
        along = np.asarray(graph.incidence_positions, dtype=np.float64)
        reversed_ = np.asarray(graph.edge_reversed, dtype=bool)[line]
        ends = self._lines[line, :4]
        start = np.where(reversed_[:, None], ends[:, 2:], ends[:, :2])
        way = np.where(reversed_[:, None], ends[:, :2], ends[:, 2:]) - start
        length = np.hypot(way[:, 0], way[:, 1])
        share = np.divide(along, length, out=np.zeros_like(along), where=length > 0)
        points = start + np.clip(share, 0.0, 1.0)[:, None] * way
        return LineGraph(
            positions=positions,
            types=types,
            links=np.hstack([positions[nodes], points]),
        )

    @_locked
    def layer_image(self, name: str) -> LayerImage:
        """Compute a layer of the last detection, mapped to 8 bit.

        NaN and infinity do not count for the range: NaN and -inf become 0,
        +inf becomes 255.

        :param name: The name of one of :meth:`layers`.
        :return: The layer in new pixels, with the range they stand for.
        :raises AnalyzerError: If the detector has no such layer, there are no
            lines, or the detector does not give the layer as an image.
        """
        if name == _EDGE_SEGMENTS:
            layer = self._layer(name)
            # a few levels in turn, so that neighbors in the list differ
            index = layer.astype(np.int64)
            levels = 64 + 32 * (index % _SEGMENT_LEVELS)
            pixels = np.where(index < 0, 0, levels).astype(np.uint8)
            return LayerImage(pixels, -1.0, float(index.max()))
        if (
            name == "dir"
            and type(self._instances[self._detector]) in _GRADIENT_DIRECTION
        ):
            # the same pixels as below, without the float64 direction in between
            pixels, lowest, highest = le_imgproc.direction_to_display(
                self._layer("gx"), self._layer("gy")
            )
        else:
            pixels, lowest, highest = le_imgproc.to_display(self._layer(name))
        return LayerImage(pixels, lowest, highest)

    @_locked
    def layer_value(
        self, name: str, x: int | np.integer[Any], y: int | np.integer[Any]
    ) -> float:
        """Read the value of a layer of the last detection at a pixel.

        :param name: The name of one of :meth:`layers`.
        :param x: The pixel's column, from 0.
        :param y: The pixel's row, from 0.
        :return: The value, an int for a layer of integers.
        :raises AnalyzerError: As :meth:`layer_image`, or if the pixel is
            outside the image.
        """
        layer = self._layer(name)
        height, width = layer.shape
        if not (_inside(x, width) and _inside(y, height)):
            raise AnalyzerError(
                f"no pixel ({x!r}, {y!r}) in an image of {width} x {height} pixels"
            )
        value: float = layer[y, x].item()
        return value

    @_locked
    def profile(
        self,
        line: int | np.integer[Any],
        offsets: Sequence[float] | NDArray[np.floating | np.integer],
        *,
        layer: str | None = None,
        move: Mapping[str, float] | None = None,
        step: float = 1.0,
        interpolation: str = "bilinear",
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Sample mean and deviation along a line shifted sideways.

        For each offset the line is moved by that many pixels along its normal,
        a negative offset against it, and sampled every ``step`` pixels, as
        ``le_geometry.line_profile`` does.

        :param line: The line's row in :attr:`lines`.
        :param offsets: The sideways offsets in pixels.
        :param layer: The name of one of :meth:`layers` to sample, ``None`` for
            the prepared image.
        :param move: Sample where this move would put the line, any of the
            values of :meth:`moved_line` by name; ``None`` for the line as it is.
        :param step: Pixels between two samples along the line, above 0.
        :param interpolation: ``"nearest"``, ``"nearest_round"``,
            ``"bilinear"`` or ``"bicubic"``.
        :return: Mean and standard deviation, two new arrays with one entry per
            offset. Both entries are NaN where no sample lies in the image, and
            for a line without a direction.
        :raises AnalyzerError: If there are no lines, the line or an offset is
            none, as :meth:`moved_line` for the move, as :meth:`layer_image`
            for the layer, or if the step is not above 0 or so small that it
            takes more than ten million samples along the line or a hundred
            million over all offsets.
        """
        row = self._placed(line, move)
        shifts = _numbers("offsets", offsets)
        distance = _finite("step", step)
        if distance <= 0:
            raise AnalyzerError(f"step is above 0, not {step!r}")
        chosen = _interpolation(interpolation)
        image = self._loaded() if layer is None else self._layer(layer)
        segment, _ = segment_of(row)
        # only the part of a line inside the image has samples
        reach = min(segment.end - segment.start, math.hypot(*image.shape))
        samples = reach / distance + 1
        if samples > _MAX_LINE_SAMPLES or samples * len(shifts) > _MAX_PROFILE_SAMPLES:
            raise AnalyzerError(
                f"step {distance:g} and {len(shifts)} offsets take too many "
                "samples: a larger step or fewer offsets"
            )
        mean, deviation = le_geometry.line_profile_f64(
            image, segment, shifts, distance, chosen
        )
        return mean, deviation

    @_locked
    def line_samples(
        self,
        line: int | np.integer[Any],
        positions: Sequence[float] | NDArray[np.floating | np.integer],
        offsets: Sequence[float] | NDArray[np.floating | np.integer],
        *,
        layer: str | None = None,
        interpolation: str = "bilinear",
        move: Mapping[str, float] | None = None,
    ) -> NDArray[np.float64]:
        """Sample the values at points along and across a line.

        :param line: The line's row in :attr:`lines`.
        :param positions: Distances in pixels from the line's first end point
            towards its second; they may lie beyond either.
        :param offsets: Distances in pixels along the line's normal, against it
            if negative.
        :param layer: As for :meth:`profile`.
        :param interpolation: As for :meth:`profile`.
        :param move: As for :meth:`profile`.
        :return: A new float64 array (len(offsets), len(positions)), NaN where
            the interpolation cannot read the image.
        :raises AnalyzerError: If there are no lines, the line, a position or an
            offset is none, as :meth:`moved_line` for the move, as
            :meth:`layer_image` for the layer, or for more than ten million
            values.
        """
        row = self._placed(line, move)
        along = _numbers("positions", positions)
        across = _numbers("offsets", offsets)
        if len(along) * len(across) > _MAX_POINTS:
            raise AnalyzerError(
                f"{len(along)} positions and {len(across)} offsets are more than "
                "ten million values"
            )
        chosen = _interpolation(interpolation)
        image = self._loaded() if layer is None else self._layer(layer)
        segment, backwards = segment_of(row)
        if backwards:  # the library counts from the row's second end point
            along = segment.end - segment.start - along
        return le_geometry.line_samples_f64(image, segment, along, across, chosen)

    def _layer(self, name: str) -> NDArray[np.generic]:
        """Get a layer of the last detection, computing only that one.

        :param name: The layer's name.
        :return: The layer in the detector's memory, which the next detection
            overwrites: nothing of it may be handed out.
        :raises AnalyzerError: As :meth:`layer_image`.
        """
        names = [layer.name for layer in self._listed_layers()]
        if name not in names:
            offered = ", ".join(names)
            raise AnalyzerError(
                f"{self._detector} has no layer {name!r}, one of {offered}"
            )
        # what the detector holds without lines belongs to another image,
        # preprocessing, detector or set of parameters
        if self._lines is None:
            raise AnalyzerError(f"there is no layer {name} before a detect()")
        detector = self._instances[self._detector]
        try:
            if name == _EDGE_SEGMENTS and hasattr(detector, "segment_map"):
                data = detector.segment_map()
            else:
                data = detector.image_data_by_name(name)
        except Exception as error:  # OpenCV's errors arrive as several types
            raise AnalyzerError(f"layer {name} failed: {_reason(error)}") from error
        if data.shape != self._loaded().shape:
            raise AnalyzerError(
                f"{self._detector} gives layer {name} with shape {data.shape}, "
                "not as an image"
            )
        return np.ascontiguousarray(data)
