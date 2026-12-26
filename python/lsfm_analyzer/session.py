"""The state of one open analyzer: its image and what is made of it."""

from __future__ import annotations

import io
from collections.abc import Callable
from dataclasses import dataclass, replace

import numpy as np
from numpy.typing import NDArray
from PIL import Image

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


class AnalyzerError(Exception):
    """A request the session cannot fulfil; the session stays as it was."""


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


class Session:
    """One open analyzer.

    Every array a session hands out is a copy of its own, and every array it
    takes is copied. A session does no locking.
    """

    def __init__(self, detector: str = "LsdCC") -> None:
        """Open a session without an image.

        :param detector: One of :data:`DETECTORS`.
        :raises AnalyzerError: If the detector is not offered.
        """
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

        A new image, other preprocessing or another detector drops them.
        """
        return None if self._lines is None else self._lines.copy()
