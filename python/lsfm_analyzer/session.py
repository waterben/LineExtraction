"""The state of one open analyzer: its image and what is made of it."""

from __future__ import annotations

import io
import math
import os
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from PIL import Image

import le_algorithm
import le_geometry
import le_imgproc
import le_lsd

_FACTORIES: dict[str, Callable[[], le_lsd.LsdBase_f64]] = {
    "LsdBurns": le_lsd.LsdBurns_f64,
    "LsdCC": le_lsd.LsdCC_f64,
    "LsdCP": le_lsd.LsdCP_f64,
    "LsdEL": le_lsd.LsdEL_f64,
    "LsdEP": le_lsd.LsdEP_f64,
    "LsdFBW": le_lsd.LsdFBW_f64,
    "LsdHoughP": le_lsd.LsdHoughP_f64,
}

#: The names of the detectors a session offers, all in double precision.
DETECTORS = tuple(_FACTORIES)

#: The names of the parameter presets a session applies.
PRESETS = ("fast", "balanced", "accurate")

# an installed wheel holds a copy of the preset file inside the package; a
# checkout and Bazel runfiles have the repository's, at the same place beside it
_PRESET_FILE = Path(__file__).with_name("presets") / "lsd_presets.json"
if not _PRESET_FILE.is_file():
    _PRESET_FILE = Path(__file__).parents[2] / "resources/presets/lsd_presets.json"

#: The shortest side a detection accepts. Below it some detectors crash the
#: process or never return, which no exception handling can catch.
_MIN_SIDE = 3

#: The widest image a detection accepts. Several detectors keep row offsets in
#: 16 bit, so a wider image makes them access memory out of bounds.
_MAX_WIDTH = 32766

# the ranges of the Line Analyzer application's controls, each with "off"
_RANGES = {"scale": (0.01, 10.0), "noise": (0.0, 200.0), "blur": (0.0, 10.0)}

#: The raster formats an image file may have. Pillow knows more, and some of
#: them start external programs, which uploaded bytes must not reach.
_FILE_FORMATS = ("BMP", "GIF", "JPEG", "PNG", "PPM", "TIFF", "WEBP")

#: Pillow's modes with more than 8 bits, which converting to 8 bit would clip.
_WIDE_MODES = ("I", "F")


#: The values a parameter may take where the detector does not check them
#: itself: outside of them a detection crashes the process or does not return.
_BOUNDS = {
    "edge_max_gap": (0.0, math.inf),
    # 46340 is the largest number whose square fits the int the detectors use
    "edge_min_pixels": (1.0, 46340.0),
    "edge_partitions": (1.0, 254.0),
    # a coarser step leaves OpenCV's accumulator of a small image empty, a
    # finer one takes gigabytes
    "hough_rho": (0.1, 20.0),
    "hough_theta": (0.01, math.pi),
    "split_error_distance": (0.0, math.inf),
}

#: Lowest values that differ for one detector: LsdCC crashes on segments of one
#: pixel, and 0 lets LsdFBW derive the size from the image.
_LOWEST = {
    ("LsdCC", "edge_min_pixels"): 2.0,
    ("LsdFBW", "edge_min_pixels"): 0.0,
}


class AnalyzerError(Exception):
    """A request the session cannot fulfil.

    The session stays as it was, except that a detection which fails inside the
    detector leaves no lines.
    """


@dataclass(frozen=True)
class Preprocessing:
    """What is applied to the loaded image, in the order of the fields.

    :param scale: Factor on width and height, 0.01 to 10, 1 for none.
    :param noise: Sigma of added Gaussian noise in gray values, 0 to 200.
    :param blur: Sigma of a Gaussian blur in pixels, 0 to 10.
    """

    scale: float = 1.0
    noise: float = 0.0
    blur: float = 0.0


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


def _decode(data: bytes) -> NDArray[np.uint8]:
    """Decode the bytes of an image file into gray values.

    Pillow's limit against decompression bombs applies.

    :param data: The content of an image file.
    :return: The gray values.
    :raises AnalyzerError: If the bytes are no image of 8 bit per channel.
    """
    try:
        with Image.open(io.BytesIO(data), formats=_FILE_FORMATS) as image:
            if image.mode.split(";")[0] in _WIDE_MODES:
                raise AnalyzerError(f"the image has more than 8 bit ({image.mode})")
            return np.array(image.convert("L"), dtype=np.uint8)
    except AnalyzerError:
        raise
    except Exception as error:  # Pillow's decoders raise many unrelated types
        raise AnalyzerError(f"the image cannot be decoded: {error}") from error


def _checked(name: str, value: object) -> float:
    """Check one preprocessing setting.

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

    :param image: Gray values.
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
        resize = le_imgproc.ResizeOperator(width, height)
        image = np.asarray(resize.apply_copy(image), dtype=np.uint8)
    if settings.noise > 0:
        noise = le_imgproc.GaussianNoiseOperator(settings.noise)
        image = np.asarray(noise.apply_copy(image), dtype=np.uint8)
    return image


def _blurred(image: NDArray[np.uint8], sigma: float) -> NDArray[np.uint8]:
    """Blur an image with a Gaussian.

    :param image: Gray values.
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


def _offsets(values: object) -> NDArray[np.float64]:
    """Check the sideways offsets of a profile.

    :param values: A list or one-dimensional array of numbers.
    :return: The offsets in double precision.
    :raises AnalyzerError: If the values are no such list, or one is not finite.
    """
    try:
        array = np.asarray(values)
    except (TypeError, ValueError) as error:  # a ragged list
        raise AnalyzerError(f"offsets are a list of numbers: {error}") from error
    if array.ndim == 1 and array.dtype.kind in "iuf":
        offsets = array.astype(np.float64)
        if np.isfinite(offsets).all():
            return offsets
    raise AnalyzerError(f"offsets are a list of finite numbers, not {values!r}")


def _check_bounds(detector: str, name: str, value: float | int | bool | str) -> None:
    """Refuse a value on which a detection would crash or not return.

    :param detector: The detector's name.
    :param name: The parameter's name.
    :param value: The value, already of the parameter's type.
    :raises AnalyzerError: If the value is outside :data:`_BOUNDS`.
    """
    if name not in _BOUNDS:
        return
    low, high = _BOUNDS[name]
    low = _LOWEST.get((detector, name), low)
    if not low <= float(value) <= high:
        raise AnalyzerError(f"{name} is from {low:g} to {high:g}, not {value!r}")


class Session:
    """One open analyzer.

    Every array a session hands out is a copy of its own, and every array it
    takes is copied. A session does no locking.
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
        self._preset_file = _PRESET_FILE if preset_file is None else Path(preset_file)
        # the loaded image, that image scaled with noise, and the latter
        # blurred; an array is replaced, never written into
        self._image: NDArray[np.uint8] | None = None
        self._noisy: NDArray[np.uint8] | None = None
        self._prepared: NDArray[np.uint8] | None = None
        self._preprocessing = Preprocessing()
        # one instance per detector that was chosen, made on first use
        self._instances: dict[str, le_lsd.LsdBase_f64] = {}
        self._lines: NDArray[np.float64] | None = None
        self._detector = ""
        self.set_detector(detector)

    def load_image(
        self, image: NDArray[np.generic] | bytes | bytearray | memoryview
    ) -> None:
        """Load an image, turn it into gray values and prepare it.

        A file's EXIF orientation is not applied, so a phone photo may appear
        rotated.

        :param image: Gray values of shape (h, w) or RGB of shape (h, w, 3), 8
            bit, or the content of an image file.
        :raises AnalyzerError: If the input is no such image, or the scale
            does not fit it; the session then keeps the image it had.
        """
        if isinstance(image, (bytes, bytearray, memoryview)):
            gray = _decode(bytes(image))
        elif isinstance(image, np.ndarray):
            gray = _gray(image)
        else:
            raise AnalyzerError(
                f"an image is an array or bytes, not {type(image).__name__}"
            )
        noisy = _scaled_noisy(gray, self._preprocessing)
        prepared = _blurred(noisy, self._preprocessing.blur)
        self._image, self._noisy, self._prepared = gray, noisy, prepared
        self._lines = None

    @property
    def image(self) -> NDArray[np.uint8]:
        """The loaded image in gray values.

        :raises AnalyzerError: If no image is loaded.
        """
        if self._image is None:
            raise AnalyzerError("no image is loaded")
        return self._image.copy()

    @property
    def prepared_image(self) -> NDArray[np.uint8]:
        """The image a detection reads: scaled, with noise and blurred.

        :raises AnalyzerError: If no image is loaded.
        """
        return self._loaded().copy()

    @property
    def preprocessing(self) -> Preprocessing:
        """The settings applied to the loaded image and to every next one."""
        return self._preprocessing

    def set_preprocessing(
        self,
        *,
        scale: float | None = None,
        noise: float | None = None,
        blur: float | None = None,
    ) -> None:
        """Change preprocessing settings; a change drops the lines.

        The image is prepared from the loaded one anew. The noise is drawn anew
        for a change of scale or noise and for another image, and cannot be
        seeded. It stays while only the blur changes.

        :param scale: See :class:`Preprocessing`; ``None`` keeps the value.
        :param noise: As above.
        :param blur: As above.
        :raises AnalyzerError: If a value is no number in its range, or the
            scale does not fit the image; all settings then stay.
        """
        old = self._preprocessing
        given = {"scale": scale, "noise": noise, "blur": blur}
        new = replace(
            old,
            **{
                name: _checked(name, value)
                for name, value in given.items()
                if value is not None
            },
        )
        if new == old:
            return
        if self._image is not None:
            noisy = self._noisy
            if noisy is None or (new.scale, new.noise) != (old.scale, old.noise):
                noisy = _scaled_noisy(self._image, new)
            self._prepared = _blurred(noisy, new.blur)
            self._noisy = noisy
            self._lines = None
        self._preprocessing = new

    def _loaded(self) -> NDArray[np.uint8]:
        if self._prepared is None:
            raise AnalyzerError("no image is loaded")
        return self._prepared

    @property
    def detector(self) -> str:
        """The name of the chosen detector."""
        return self._detector

    def set_detector(self, name: str) -> None:
        """Choose the detector; another one drops the lines.

        :param name: One of :data:`DETECTORS`.
        :raises AnalyzerError: If the detector is not offered.
        """
        # the tuple compares, so a name that cannot be hashed is refused too
        if name not in DETECTORS:
            offered = ", ".join(DETECTORS)
            raise AnalyzerError(f"unknown detector {name!r}, one of {offered}")
        if name == self._detector:
            return
        if name not in self._instances:
            self._instances[name] = _FACTORIES[name]()
        self._detector = name
        self._lines = None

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

    def set_parameters(self, values: Mapping[str, object]) -> None:
        """Set parameters of the chosen detector; a change drops the lines.

        All names, types and bounds are checked before the first value is set.
        A detector may round or clamp a value, which :meth:`parameters` then
        shows.

        :param values: The new values by parameter name. A float parameter
            takes an int too.
        :raises AnalyzerError: If a name is unknown, a value is of another
            type or would crash the detector; all parameters then stay.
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
            _check_bounds(self._detector, name, new)
            if new != current[name].value:
                changed[name] = new
        for name, new in changed.items():
            _set(detector, name, new)
        if changed:
            self._lines = None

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
        self.set_parameters({entry["name"]: entry["value"] for entry in entries})

    def detect(self) -> NDArray[np.float64]:
        """Detect the line segments of the prepared image.

        :return: A new array of shape (n, 6): x1, y1, x2, y2, normal_x and
            normal_y per line.
        :raises AnalyzerError: If no image is loaded, a side of it is shorter
            than 3 pixels, it is wider than 32766, or the detector fails.
        """
        image = self._loaded()
        if min(image.shape) < _MIN_SIDE:
            raise AnalyzerError(
                f"a detection needs {_MIN_SIDE} pixels a side, the image has "
                f"{image.shape[1]} x {image.shape[0]}"
            )
        if image.shape[1] > _MAX_WIDTH:
            raise AnalyzerError(
                f"a detection takes an image up to {_MAX_WIDTH} pixels wide, this "
                f"one has {image.shape[1]}"
            )
        detector = self._instances[self._detector]
        self._lines = None
        # LsdFBW writes the size it derives from the first image back into its
        # parameter, which would hold for every later image
        derive_size = (
            self._detector == "LsdFBW"
            and detector.get_value("edge_min_pixels").get_int() == 0
        )
        try:
            detector.detect(image)
        except Exception as error:  # OpenCV's errors arrive as several types
            raise AnalyzerError(f"{self._detector} failed: {error}") from error
        finally:
            if derive_size:
                detector.set_int("edge_min_pixels", 0)
        self._lines = np.array(detector.line_segments_array(), dtype=np.float64)
        return self._lines.copy()

    @property
    def lines(self) -> NDArray[np.float64] | None:
        """The lines of the last detection, ``None`` if there is none.

        A new image, other preprocessing, another detector or a changed
        parameter drops them.
        """
        return None if self._lines is None else self._lines.copy()

    def layers(self) -> list[Layer]:
        """List the layers of the chosen detector; needs no image."""
        detector = self._instances[self._detector]
        return [
            Layer(entry.name, entry.description)
            for entry in detector.image_data_descriptor()
        ]

    def layer_image(self, name: str) -> LayerImage:
        """Compute a layer of the last detection, mapped to 8 bit.

        NaN and infinity do not count for the range: NaN and -inf become 0,
        +inf becomes 255.

        :param name: The name of one of :meth:`layers`.
        :return: The layer in new pixels, with the range they stand for.
        :raises AnalyzerError: If the detector has no such layer, there are no
            lines, or the detector does not give the layer as an image.
        """
        pixels, lowest, highest = le_imgproc.to_display(self._layer(name))
        return LayerImage(pixels, lowest, highest)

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

    def profile(
        self,
        line: int | np.integer[Any],
        offsets: Sequence[float] | NDArray[np.floating | np.integer],
        *,
        layer: str | None = None,
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Sample mean and deviation along a detected line shifted sideways.

        For each offset the line is moved by that many pixels along its normal,
        a negative offset against it, and sampled every pixel with linear
        interpolation, as ``le_geometry.line_profile`` does.

        :param line: The line's row in the result of :meth:`detect`.
        :param offsets: The sideways offsets in pixels.
        :param layer: The name of one of :meth:`layers` to sample, ``None`` for
            the prepared image.
        :return: Mean and standard deviation, two new arrays with one entry per
            offset. Both entries are NaN where no sample lies in the image, and
            for a line without a direction.
        :raises AnalyzerError: If there are no lines, the line or an offset is
            none, or as :meth:`layer_image` for the layer.
        """
        if self._lines is None:
            raise AnalyzerError("there are no lines before a detect()")
        if not _inside(line, len(self._lines)):
            raise AnalyzerError(
                f"no line {line!r} among the {len(self._lines)} detected ones"
            )
        shifts = _offsets(offsets)
        image = self._loaded() if layer is None else self._layer(layer)
        segment = le_geometry.LineSegment_f64.from_endpoints(
            *self._lines[line, :4].tolist()
        )
        mean, deviation = le_geometry.line_profile_f64(image, segment, shifts)
        return mean, deviation

    def _layer(self, name: str) -> NDArray[np.generic]:
        """Get a layer of the last detection, computing only that one.

        :param name: The layer's name.
        :return: The layer in the detector's memory, which the next detection
            overwrites: nothing of it may be handed out.
        :raises AnalyzerError: As :meth:`layer_image`.
        """
        names = [layer.name for layer in self.layers()]
        if name not in names:
            offered = ", ".join(names)
            raise AnalyzerError(
                f"{self._detector} has no layer {name!r}, one of {offered}"
            )
        # what the detector holds without lines belongs to another image,
        # preprocessing, detector or set of parameters
        if self._lines is None:
            raise AnalyzerError(f"there is no layer {name} before a detect()")
        try:
            data = self._instances[self._detector].image_data_by_name(name)
        except Exception as error:  # OpenCV's errors arrive as several types
            raise AnalyzerError(f"layer {name} failed: {error}") from error
        if data.shape != self._loaded().shape:
            raise AnalyzerError(
                f"{self._detector} gives layer {name} with shape {data.shape}, "
                "not as an image"
            )
        return np.ascontiguousarray(data)
