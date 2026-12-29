"""Tests of one analyzer session."""

from __future__ import annotations

import io
import itertools
import json
import os
import subprocess
import sys
import threading
from collections.abc import Callable
from pathlib import Path
from types import SimpleNamespace
from typing import Any, ClassVar

import numpy as np
import pytest
from numpy.typing import NDArray
from PIL import Image

import le_algorithm
import le_geometry
import le_imgproc
import le_lsd
from lsfm_analyzer import (
    DETECTORS,
    PRESETS,
    AnalyzerError,
    Change,
    Layer,
    Lines,
    Preprocessing,
    ProfileSuggestion,
    Session,
    Tool,
    ToolView,
)
from lsfm_analyzer import examples


def color_image() -> np.ndarray:
    """Draw a red and a blue block on black.

    :return: An RGB image of 40 rows and 60 columns.
    """
    image = np.zeros((40, 60, 3), dtype=np.uint8)
    image[5:20, 10:30] = (255, 0, 0)
    image[20:35, 30:50] = (0, 0, 255)
    return image


def gray_of(image: np.ndarray) -> np.ndarray:
    """Turn an RGB image into gray values with Pillow.

    :param image: The RGB image.
    :return: Its gray values.
    """
    return np.array(Image.fromarray(image).convert("L"))


def encoded(image: np.ndarray, file_format: str) -> bytes:
    """Write an image into the bytes of an image file.

    :param image: The pixels.
    :param file_format: Pillow's name of the file format.
    :return: The content of the file.
    """
    buffer = io.BytesIO()
    Image.fromarray(image).save(buffer, format=file_format)
    return buffer.getvalue()


#: The names of the parameter presets the preset file has no entry for.
NO_PRESETS = ("LsdED", "LsdES", "LsdHough")

#: The detectors with presets.
TUNED = tuple(name for name in DETECTORS if name not in NO_PRESETS)

#: The detectors whose filters ring: beside a square's sides they find further
#: lines.
RINGING = tuple(f"LsdEL {name}" for name in ("SQF Odd", "SQLGF Odd", "PCSQ", "PCLSqf"))


def read_by(name: str, image: np.ndarray) -> np.ndarray:
    """Give a gray image the form a detector reads.

    :param name: The detector's name.
    :param image: Gray values.
    :return: The image, as three equal channels for the color detector.
    """
    return np.dstack([image] * 3) if name == "LsdEL RCMG" else image


def bare(name: str) -> le_lsd.LsdBase_f64:
    """Make the detector of the bindings that has a built-in detector's name.

    :param name: One of the built-in names, such as ``"LsdEL SQ Odd"``.
    :return: A new detector.
    """
    first, *words = name.split()
    spelled = first + "".join(word.capitalize() for word in words)
    detector: le_lsd.LsdBase_f64 = getattr(le_lsd, f"{spelled}_f64")()
    return detector


#: Image shapes as height and width, down to a single pixel.
SMALL_SHAPES = [(1, 1), (1, 64), (64, 1), (2, 2), (2, 64), (64, 2), (3, 3), (3, 64)]


def noise_image(shape: tuple[int, int]) -> NDArray[np.uint8]:
    return np.random.default_rng(1).integers(0, 256, shape).astype(np.uint8)


class TestImage:
    """An image is loaded and turned into gray values."""

    def test_color_file_becomes_gray(self) -> None:
        session = Session()
        session.load_image(encoded(color_image(), "PNG"))
        assert session.image.dtype == np.uint8
        np.testing.assert_array_equal(session.image, gray_of(color_image()))

    @pytest.mark.parametrize("file_format", ["JPEG", "PNG", "TIFF", "WEBP"])
    def test_a_photo_stands_as_its_orientation_says(self, file_format: str) -> None:
        # stored lying on its side, to be turned a quarter clockwise
        stored = np.zeros((40, 64), dtype=np.uint8)
        stored[:20] = 255
        exif = Image.Exif()
        exif[0x0112] = 6
        buffer = io.BytesIO()
        Image.fromarray(stored).save(buffer, format=file_format, exif=exif)
        session = Session()

        session.load_image(buffer.getvalue())

        assert session.image.shape == (64, 40)
        assert session.image[:, 30].mean() > 200  # the top has gone to the right
        assert session.image[:, 10].mean() < 50

    def test_a_broken_orientation_block_keeps_the_stored_pixels(self) -> None:
        buffer = io.BytesIO()
        Image.fromarray(np.zeros((40, 64), dtype=np.uint8)).save(
            buffer, format="JPEG", exif=b"Exif\x00\x00no TIFF header"
        )
        session = Session()

        session.load_image(buffer.getvalue())

        assert session.image.shape == (40, 64)

    @pytest.mark.parametrize("kind", [bytearray, memoryview])
    def test_any_byte_buffer_is_decoded(self, kind: type) -> None:
        session = Session()
        session.load_image(kind(encoded(color_image(), "PNG")))
        np.testing.assert_array_equal(session.image, gray_of(color_image()))

    def test_color_array_becomes_gray(self) -> None:
        session = Session()
        session.load_image(color_image())
        np.testing.assert_array_equal(session.image, gray_of(color_image()))

    def test_gray_array_is_copied_in_and_out(self) -> None:
        source = gray_of(color_image())
        kept = source.copy()
        session = Session()
        session.load_image(source)
        source[:] = 7
        np.testing.assert_array_equal(session.image, kept)
        session.image[:] = 9
        np.testing.assert_array_equal(session.image, kept)

    def test_view_that_is_not_contiguous_is_loaded(self) -> None:
        source = gray_of(color_image())
        session = Session()
        session.load_image(source[::2, ::2])
        np.testing.assert_array_equal(session.image, source[::2, ::2])

    def test_no_image_is_an_error(self) -> None:
        with pytest.raises(AnalyzerError, match="no image"):
            _ = Session().image

    @pytest.mark.parametrize(
        "faulty",
        [
            b"",
            b"no image at all",
            encoded(color_image(), "PNG")[:40],
            encoded(np.zeros((4, 4), dtype=np.uint16), "PNG"),
            np.zeros((4, 4), dtype=np.float64),
            np.zeros((4, 4, 2), dtype=np.uint8),
            np.zeros(16, dtype=np.uint8),
            np.zeros((0, 4), dtype=np.uint8),
            "windmill.jpg",
        ],
        ids=[
            "empty",
            "text",
            "truncated",
            "16-bit-file",
            "float-array",
            "two-channels",
            "one-dimension",
            "no-rows",
            "path",
        ],
    )
    def test_faulty_input_keeps_the_image(self, faulty: object) -> None:
        session = Session()
        session.load_image(color_image())
        with pytest.raises(AnalyzerError):
            session.load_image(faulty)  # type: ignore[arg-type]
        np.testing.assert_array_equal(session.image, gray_of(color_image()))

    def test_decompression_bomb_is_refused(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        # Pillow refuses a file of more than twice its limit
        monkeypatch.setattr(Image, "MAX_IMAGE_PIXELS", 1000)
        with pytest.raises(AnalyzerError):
            Session().load_image(encoded(color_image(), "PNG"))


def square_image() -> np.ndarray:
    """Draw a bright square on black.

    Its sides are long enough for the default vote threshold of LsdHoughP.

    :return: A gray image of 240 rows and 240 columns.
    """
    image = np.zeros((240, 240), dtype=np.uint8)
    image[30:210, 30:210] = 200
    return image


def step_image() -> np.ndarray:
    """Draw two gray halves that meet in a vertical edge.

    :return: A gray image of 180 rows and 240 columns.
    """
    image = np.full((180, 240), 40, dtype=np.uint8)
    image[:, 120:] = 210
    return image


class TestDetect:
    """A detection returns every line in one array."""

    def test_offered_detectors(self) -> None:
        variants = ("QFSt", "SQ", "SQF", "SQLGF")
        assert DETECTORS == (
            "LsdBurns",
            "LsdCC",
            "LsdCP",
            "LsdEL",
            "LsdEP",
            "LsdFBW",
            "LsdHoughP",
            "LsdED",
            "LsdES",
            "LsdHough",
            *(f"LsdEL {name} Odd" for name in variants),
            *(f"LsdEL {name} Even" for name in variants),
            *(f"LsdEL {name}" for name in ("PCLG", "PCSQ", "PCLSq", "PCLSqf")),
            "LsdEL RMG",
            "LsdEL RCMG",
        )
        assert Session().detectors == list(DETECTORS)

    @pytest.mark.parametrize("name", DETECTORS)
    def test_every_detector_returns_its_lines(self, name: str) -> None:
        session = Session()
        session.set_detector(name)
        assert session.detector == name
        session.load_image(np.dstack([square_image()] * 3))
        lines = session.detect()
        assert lines.ndim == 2
        assert lines.shape[1] == 6
        assert lines.shape[0] >= 4
        assert lines.dtype == np.float64
        # every side of the square has a line, and the normal unit length
        middles = (lines[:, :2] + lines[:, 2:4]) / 2
        for side in ([30, 120], [210, 120], [120, 30], [120, 210]):
            assert (np.abs(middles - side).max(axis=1) < 5).any()
        if name not in RINGING:
            assert (lines[:, :4] >= 25).all()
            assert (lines[:, :4] <= 215).all()
        np.testing.assert_allclose(np.hypot(lines[:, 4], lines[:, 5]), 1.0)

    @pytest.mark.parametrize("name", DETECTORS)
    def test_a_kept_array_is_not_changed(self, name: str) -> None:
        session = Session(name)
        session.load_image(read_by(name, square_image()))
        lines = session.detect()
        kept = lines.copy()
        session.load_image(read_by(name, step_image()))
        other = session.detect()
        assert other.shape != kept.shape or not np.array_equal(other, kept)
        np.testing.assert_array_equal(lines, kept)

    def test_lines_are_copies_of_the_last_detection(self) -> None:
        session = Session()
        assert Session().lines is None
        session.load_image(square_image())
        lines = session.detect()
        kept = lines.copy()
        lines[:] = 0
        remembered = session.lines
        assert remembered is not None
        np.testing.assert_array_equal(remembered, kept)
        remembered[:] = 0
        again = session.lines
        assert again is not None
        np.testing.assert_array_equal(again, kept)

    def test_another_image_or_detector_drops_the_lines(self) -> None:
        session = Session()
        session.load_image(square_image())
        session.detect()
        session.load_image(step_image())
        assert session.lines is None
        session.detect()
        session.set_detector("LsdBurns")
        assert session.lines is None

    def test_unknown_detector_is_an_error(self) -> None:
        session = Session("LsdEL")
        with pytest.raises(AnalyzerError, match="LsdFGioi"):
            session.set_detector("LsdFGioi")
        assert session.detector == "LsdEL"
        with pytest.raises(AnalyzerError, match="LsdEDLZ"):
            Session("LsdEDLZ")
        with pytest.raises(AnalyzerError, match="unknown detector"):
            session.set_detector(["LsdCC"])  # type: ignore[arg-type]

    def test_detection_without_image_is_an_error(self) -> None:
        with pytest.raises(AnalyzerError, match="no image"):
            Session().detect()

    @pytest.mark.parametrize("shape", SMALL_SHAPES)
    @pytest.mark.parametrize("name", DETECTORS)
    def test_the_smallest_image_is_answered(
        self, name: str, shape: tuple[int, int]
    ) -> None:
        session = Session(name)
        session.load_image(read_by(name, np.full(shape, 90, dtype=np.uint8)))
        assert session.detect().shape == (0, 6)

    @pytest.mark.parametrize("shape", SMALL_SHAPES)
    @pytest.mark.parametrize("name", DETECTORS)
    def test_the_smallest_textured_image_is_answered(
        self, name: str, shape: tuple[int, int]
    ) -> None:
        session = Session(name)
        session.load_image(read_by(name, noise_image(shape)))
        assert session.detect().shape[1] == 6

    @pytest.mark.parametrize("name", DETECTORS)
    def test_a_very_wide_image_gives_its_lines(self, name: str) -> None:
        # a row offset of this width does not fit 16 bit
        image = np.zeros((24, 40000), dtype=np.uint8)
        image[10:, 200:-200] = 200
        session = Session(name)
        session.load_image(read_by(name, image))
        assert len(session.detect()) > 0

    def test_a_small_first_image_does_not_change_later_results(self) -> None:
        large = noise_image((240, 240))
        fresh = Session("LsdFBW")
        fresh.load_image(large)
        session = Session("LsdFBW")
        session.load_image(noise_image((3, 3)))
        session.detect()
        session.load_image(large)
        np.testing.assert_array_equal(session.detect(), fresh.detect())

    def test_a_script_needs_no_web_framework(self) -> None:
        # a new interpreter, so that nothing the tests imported counts; it
        # refuses every other third-party module, a web framework included
        script = """
import sys


class Refuse:
    def find_spec(self, name, path=None, target=None):
        top = name.split(".")[0]
        if top in sys.stdlib_module_names or top in {"numpy", "PIL", "lsfm_analyzer"}:
            return None
        if "contrib" not in top and top.startswith(("_", "le_")):
            return None
        raise ModuleNotFoundError(f"refused: {name}", name=name)


sys.meta_path.insert(0, Refuse())

import numpy as np
from lsfm_analyzer import Session

session = Session()
image = np.zeros((64, 64), dtype=np.uint8)
image[16:48, 16:48] = 255
session.load_image(image)
session.set_preprocessing(scale=2.0, noise=1.0, blur=1.0)
assert len(session.detect())
assert not [name for name in sys.modules if "contrib" in name]
"""
        environment = dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path))
        subprocess.run([sys.executable, "-c", script], env=environment, check=True)


def loaded(image: np.ndarray | bytes, detector: str = "LsdCC") -> Session:
    """Open a session on an image.

    :param image: The image to load.
    :param detector: The detector to choose.
    :return: The session.
    """
    session = Session(detector)
    session.load_image(image)
    return session


class TestPreprocessing:
    """Scale, noise and blur are applied to the loaded image."""

    def test_nothing_is_applied_at_first(self) -> None:
        session = loaded(step_image())
        assert session.preprocessing == Preprocessing(scale=1.0, noise=0.0, blur=0.0)
        np.testing.assert_array_equal(session.prepared_image, step_image())

    def test_blur_set_back_to_zero_gives_the_loaded_image(self) -> None:
        session = loaded(step_image())
        session.set_preprocessing(blur=1.5)
        assert not np.array_equal(session.prepared_image, step_image())
        np.testing.assert_array_equal(session.image, step_image())
        session.set_preprocessing(blur=0.0)
        np.testing.assert_array_equal(session.prepared_image, step_image())

    @pytest.mark.parametrize("sigma", [2, 2.0])
    def test_blur_is_the_sigma_of_the_library_operator(self, sigma: float) -> None:
        session = loaded(step_image())
        session.set_preprocessing(blur=sigma)
        operator = le_imgproc.GaussianBlurOperator(2.0)
        np.testing.assert_array_equal(
            session.prepared_image, operator.apply_copy(step_image())
        )

    def test_scale_resizes_the_loaded_image(self) -> None:
        session = loaded(step_image())
        session.set_preprocessing(scale=0.5)
        operator = le_imgproc.ResizeOperator(120, 90)
        np.testing.assert_array_equal(
            session.prepared_image, operator.apply_copy(step_image())
        )
        session.set_preprocessing(scale=2)
        assert session.prepared_image.shape == (360, 480)
        session.set_preprocessing(scale=1.0)
        np.testing.assert_array_equal(session.prepared_image, step_image())

    def test_noise_has_the_given_sigma(self) -> None:
        flat = np.full((200, 200), 128, dtype=np.uint8)
        session = loaded(flat)
        session.set_preprocessing(noise=10.0)
        difference = session.prepared_image.astype(float) - flat
        assert abs(difference.mean()) < 0.5
        assert 9.0 < difference.std() < 11.0

    def test_noise_stays_while_blur_changes(self) -> None:
        session = loaded(step_image())
        session.set_preprocessing(noise=10.0)
        noisy = session.prepared_image
        session.set_preprocessing(blur=1.0)
        operator = le_imgproc.GaussianBlurOperator(1.0)
        np.testing.assert_array_equal(
            session.prepared_image, operator.apply_copy(noisy)
        )
        session.set_preprocessing(blur=0.0)
        np.testing.assert_array_equal(session.prepared_image, noisy)

    def test_settings_apply_to_the_next_image(self) -> None:
        session = Session()
        session.set_preprocessing(scale=0.5)
        session.load_image(step_image())
        assert session.prepared_image.shape == (90, 120)
        session.load_image(square_image())
        assert session.prepared_image.shape == (120, 120)
        assert session.preprocessing == Preprocessing(scale=0.5)

    def test_detection_reads_the_prepared_image(self) -> None:
        session = loaded(step_image())
        full = session.detect()
        session.set_preprocessing(scale=0.5)
        assert session.lines is None
        half = session.detect()
        assert np.ptp(full[:, [1, 3]]) > 150
        assert np.ptp(half[:, [1, 3]]) < 95

    def test_unchanged_settings_keep_the_lines(self) -> None:
        session = loaded(step_image())
        session.set_preprocessing(blur=1.0)
        lines = session.detect()
        session.set_preprocessing(blur=1.0)
        session.set_preprocessing()
        kept = session.lines
        assert kept is not None
        np.testing.assert_array_equal(kept, lines)

    def test_prepared_image_is_a_copy(self) -> None:
        session = loaded(step_image())
        session.prepared_image[:] = 0
        np.testing.assert_array_equal(session.prepared_image, step_image())

    def test_no_image_has_no_prepared_image(self) -> None:
        with pytest.raises(AnalyzerError, match="no image"):
            _ = Session().prepared_image

    @pytest.mark.parametrize(
        "name, value",
        [
            ("scale", 0.0),
            ("scale", -1.0),
            ("scale", 11.0),
            ("noise", -1.0),
            ("noise", 201.0),
            ("blur", -0.5),
            ("blur", 11.0),
            ("blur", float("nan")),
            ("scale", float("inf")),
            ("blur", "2"),
            ("noise", True),
            ("blur", 10**400),
        ],
    )
    def test_faulty_setting_changes_nothing(self, name: str, value: object) -> None:
        session = loaded(step_image())
        session.set_preprocessing(scale=0.5)
        kept = session.prepared_image
        settings: dict[str, object] = {"blur": 1.0, name: value}
        with pytest.raises(AnalyzerError, match=name):
            session.set_preprocessing(**settings)  # type: ignore[arg-type]
        assert session.preprocessing == Preprocessing(scale=0.5)
        np.testing.assert_array_equal(session.prepared_image, kept)

    def test_scale_that_leaves_no_pixel_changes_nothing(self) -> None:
        session = loaded(np.zeros((20, 200), dtype=np.uint8))
        with pytest.raises(AnalyzerError, match="scale"):
            session.set_preprocessing(scale=0.01)
        assert session.preprocessing == Preprocessing()

    def test_scale_beyond_the_pixel_limit_changes_nothing(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        monkeypatch.setattr(Image, "MAX_IMAGE_PIXELS", 100_000)
        session = loaded(step_image())
        with pytest.raises(AnalyzerError, match="scale"):
            session.set_preprocessing(scale=2.0)
        assert session.preprocessing == Preprocessing()
        np.testing.assert_array_equal(session.prepared_image, step_image())

    def test_image_the_settings_refuse_keeps_the_previous_one(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        monkeypatch.setattr(Image, "MAX_IMAGE_PIXELS", 100_000)
        session = Session()
        session.set_preprocessing(scale=2.0)
        session.load_image(np.full((50, 50), 3, dtype=np.uint8))
        with pytest.raises(AnalyzerError, match="scale"):
            session.load_image(step_image())
        assert session.image.shape == (50, 50)
        assert session.prepared_image.shape == (100, 100)


def values_of(session: Session) -> dict[str, object]:
    """Read the values of all parameters of the chosen detector.

    :param session: The session.
    :return: The value of every listed parameter.
    """
    return {parameter.name: parameter.value for parameter in session.parameters()}


#: A parameter and a value that leave no line of the square image.
NO_LINES: dict[str, tuple[str, float | int]] = {
    name: ("edge_min_pixels", 1000) for name in DETECTORS
} | {"LsdHoughP": ("edge_min_len", 1000.0), "LsdHough": ("hough_vote_th", 100000)}


class TestScaling:
    """A scaled image is resampled as chosen."""

    def test_each_way_gives_its_own_image(self) -> None:
        session = loaded(noise_image((30, 40)))
        session.set_preprocessing(scale=1.5)
        images = []
        for name in ("nearest", "linear", "cubic", "area", "lanczos"):
            session.set_preprocessing(interpolation=name)
            assert session.preprocessing.interpolation == name
            images.append(session.prepared_image)
        assert images[0].shape == (45, 60)
        for one in range(len(images)):
            for other in range(one):
                if {one, other} != {1, 3}:  # area enlarges as linear does
                    assert not np.array_equal(images[one], images[other])

    def test_it_changes_nothing_of_an_image_that_is_not_scaled(self) -> None:
        session = loaded(square_image())
        lines = session.detect()
        session.set_preprocessing(interpolation="cubic")
        np.testing.assert_array_equal(session.lines, lines)
        assert session.preprocessing.interpolation == "cubic"

    def test_the_script_names_it(self, tmp_path: Path) -> None:
        path = tmp_path / "image.png"
        path.write_bytes(encoded(square_image(), "PNG"))
        session = loaded(path.read_bytes())
        session.set_preprocessing(scale=2.0, interpolation="nearest")
        lines = session.detect()
        np.testing.assert_array_equal(run_script(session.script(), path).lines, lines)

    def test_another_name_is_refused(self) -> None:
        session = loaded(square_image())
        with pytest.raises(AnalyzerError, match="interpolation is one of"):
            session.set_preprocessing(interpolation="quadratic")
        assert session.preprocessing == Preprocessing()


class TestExamples:
    """The example images load by name, two of them with ground truth."""

    def test_every_one_loads(self) -> None:
        names = [example.name for example in examples.available()]
        assert names == ["easy", "hard", "windmill", "office", "circle", "step line"]
        for name in names:
            session = Session()
            session.load_example(name)
            assert session.image.size > 0

    def test_the_easy_one_is_found_whole(self) -> None:
        session = Session("LsdEL")
        session.load_example("easy")
        session.detect()
        score = session.evaluate(threshold=3.0)
        assert (score.precision, score.recall) == (1.0, 1.0)

    def test_the_truth_stays_for_an_example_without_one(self) -> None:
        session = Session()
        session.load_example("hard")
        session.load_example("windmill")
        assert session.ground_truth_image == "synthetic_challenge.png"

    def test_no_other_name_is_read(self) -> None:
        with pytest.raises(AnalyzerError, match="no example"):
            Session().load_example("resources/windmill.jpg")


class TestParameterReset:
    """The parameters go back to those of a new detector."""

    def test_the_values_of_a_new_detector_return(self) -> None:
        session = loaded(square_image())
        fresh = session.parameters()
        session.set_parameters({"edge_min_pixels": 30})
        session.detect()
        session.reset_parameters()
        assert session.parameters() == fresh
        assert session.lines is None

    def test_nothing_changes_where_they_are_as_new(self) -> None:
        session = loaded(square_image())
        lines = session.detect()
        session.reset_parameters()
        np.testing.assert_array_equal(session.lines, lines)


class TestParameters:
    """The parameters of the detector are listed and set."""

    @pytest.mark.parametrize("name", DETECTORS)
    def test_every_parameter_is_listed(self, name: str) -> None:
        detector = bare(name)
        values, texts = detector.values(), detector.descriptions()
        listed = Session(name).parameters()
        assert [parameter.name for parameter in listed] == sorted(values)
        for parameter in listed:
            assert parameter.type == values[parameter.name].type_name
            assert parameter.value == values[parameter.name].value
            assert type(parameter.value).__name__ == parameter.type
            assert parameter.description == texts[parameter.name]
            assert parameter.description

    @pytest.mark.parametrize("name", DETECTORS)
    def test_a_set_value_is_listed_and_used(self, name: str) -> None:
        session = loaded(read_by(name, square_image()), name)
        assert len(session.detect())
        parameter, value = NO_LINES[name]
        session.set_parameters({parameter: value})
        assert values_of(session)[parameter] == value
        assert session.lines is None
        assert session.detect().shape == (0, 6)

    def test_parameters_are_set_without_an_image(self) -> None:
        session = Session()
        session.set_parameters({"edge_min_pixels": 20, "nms_th_low": 0.01})
        assert values_of(session)["edge_min_pixels"] == 20
        assert values_of(session)["nms_th_low"] == 0.01

    @pytest.mark.parametrize("value", [3, 3.0, np.int64(3), np.float32(3)])
    def test_a_float_parameter_takes_any_real_number(self, value: object) -> None:
        # JSON from a browser writes 3.0 as 3
        session = Session()
        session.set_parameters({"split_error_distance": value})
        kept = values_of(session)["split_error_distance"]
        assert type(kept) is float
        assert kept == 3.0

    def test_an_int_parameter_takes_a_numpy_integer(self) -> None:
        session = Session()
        session.set_parameters({"edge_min_pixels": np.int32(21)})
        assert values_of(session)["edge_min_pixels"] == 21

    @pytest.mark.parametrize(
        "name, value",
        [
            ("no_such_parameter", 1),
            ("edge_min_pixels", "5"),
            ("edge_min_pixels", 5.0),
            ("edge_min_pixels", True),
            ("edge_min_pixels", None),
            ("edge_min_pixels", 2**31),
            ("edge_min_pixels", -(2**31) - 1),
            ("nms_th_low", "0.1"),
            ("nms_th_low", True),
            ("nms_th_low", [0.1]),
            ("nms_th_low", float("nan")),
            ("nms_th_low", float("inf")),
            ("nms_th_low", 10**400),
        ],
    )
    def test_a_wrong_value_changes_nothing(self, name: str, value: object) -> None:
        session = loaded(square_image())
        lines = session.detect()
        before = values_of(session)
        with pytest.raises(AnalyzerError, match=name):
            session.set_parameters({"edge_max_gap": 2, name: value})
        assert values_of(session) == before
        kept = session.lines
        assert kept is not None
        np.testing.assert_array_equal(kept, lines)

    @pytest.mark.parametrize("faulty", [None, "edge_min_pixels", [("a", 1)]])
    def test_the_values_are_a_mapping(self, faulty: object) -> None:
        with pytest.raises(AnalyzerError, match="mapping"):
            Session().set_parameters(faulty)  # type: ignore[arg-type]

    def test_unchanged_values_keep_the_lines(self) -> None:
        session = loaded(square_image())
        lines = session.detect()
        session.set_parameters({"edge_min_pixels": 10})
        session.set_parameters({})
        kept = session.lines
        assert kept is not None
        np.testing.assert_array_equal(kept, lines)

    def test_every_detector_keeps_its_own_values(self) -> None:
        session = Session("LsdCC")
        session.set_parameters({"edge_min_pixels": 33})
        session.set_detector("LsdEL")
        assert values_of(session)["edge_min_pixels"] == 10
        session.set_detector("LsdCC")
        assert values_of(session)["edge_min_pixels"] == 33

    def test_a_derived_size_is_not_listed(self) -> None:
        session = loaded(square_image(), "LsdFBW")
        session.detect()
        assert values_of(session)["edge_min_pixels"] == 0
        session.set_parameters({"edge_min_pixels": 12})
        session.detect()
        assert values_of(session)["edge_min_pixels"] == 12


#: The repository's preset file.
PRESET_FILE = Path(__file__).parents[3] / "resources" / "presets" / "lsd_presets.json"


def preset_values(detector: str, preset: str) -> dict[str, object]:
    """Read a preset from the repository's preset file.

    :param detector: The detector's name.
    :param preset: The preset's name.
    :return: The values the preset names.
    """
    content = json.loads(PRESET_FILE.read_text(encoding="utf-8"))
    values: dict[str, object] = content["detectors"][detector][preset]["params"]
    return values


def preset_file(directory: Path, params: dict[str, object]) -> Path:
    """Write a preset file with one ``fast`` preset of ``LsdCC``.

    :param directory: Where to write it.
    :param params: The preset's values.
    :return: The file.
    """
    path = directory / "presets.json"
    content = {"detectors": {"LsdCC": {"fast": {"params": params}}}}
    path.write_text(json.dumps(content), encoding="utf-8")
    return path


class TestColorRejection:
    """A mask and a rejection that would not return together are refused."""

    def test_the_pair_is_refused_when_it_is_set(self) -> None:
        session = Session()
        session.set_detector("LsdEL RCMG")
        before = values_of(session)
        with pytest.raises(AnalyzerError, match="grad_rejection"):
            session.set_parameters({"grad_mask_size": 15, "grad_rejection": 100})
        assert values_of(session) == before

    def test_a_mask_is_refused_beside_the_rejection_already_set(self) -> None:
        session = Session()
        session.set_detector("LsdEL RCMG")
        session.set_parameters({"grad_rejection": 100})
        before = values_of(session)
        with pytest.raises(AnalyzerError, match="grad_rejection"):
            session.set_parameters({"grad_mask_size": 15})
        assert values_of(session) == before
        session.set_parameters({"grad_mask_size": 5})
        assert values_of(session)["grad_mask_size"] == 5


class TestPresets:
    """The fast, balanced and accurate presets are applied."""

    def test_offered_presets(self) -> None:
        assert PRESETS == ("fast", "balanced", "accurate")

    @pytest.mark.parametrize("preset", ["fast", "balanced", "accurate"])
    @pytest.mark.parametrize("name", TUNED)
    def test_every_named_parameter_gets_the_presets_value(
        self, name: str, preset: str
    ) -> None:
        session = Session(name)
        expected = values_of(session) | preset_values(name, preset)
        session.apply_preset(preset)
        assert values_of(session) == expected

    @pytest.mark.parametrize("name", TUNED)
    def test_the_next_detection_uses_the_preset(self, name: str) -> None:
        image = read_by(name, noise_image((120, 160)))
        session = loaded(image, name)
        session.detect()
        session.apply_preset("accurate")
        assert session.lines is None
        detector = bare(name)
        for parameter, value in preset_values(name, "accurate").items():
            kind = detector.get_value(parameter).type_name
            getattr(detector, f"set_{kind}")(parameter, value)
        detector.detect(image)
        np.testing.assert_array_equal(session.detect(), detector.line_segments_array())

    def test_another_parameter_keeps_its_value(self) -> None:
        session = Session()
        session.set_parameters({"grad_kernel_size": 5})
        session.apply_preset("fast")
        assert values_of(session)["grad_kernel_size"] == 5

    def test_the_file_is_found_from_any_directory(
        self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        monkeypatch.chdir(tmp_path)
        session = Session()
        session.apply_preset("balanced")
        # read from the file, because tuning the presets again changes it
        store = json.loads(PRESET_FILE.read_text())["detectors"]
        expected = store["LsdCC"]["balanced"]["params"]["edge_min_pixels"]
        assert values_of(session)["edge_min_pixels"] == expected

    @pytest.mark.parametrize("repository_file", [False, True])
    def test_the_file_inside_the_package_is_read(
        self, tmp_path: Path, repository_file: bool
    ) -> None:
        # the layout of an installed wheel, which holds the file in the package
        package = tmp_path / "site" / "lsfm_analyzer"
        package.mkdir(parents=True)
        for module in Path(__file__).parents[1].glob("*.py"):
            (package / module.name).write_bytes(module.read_bytes())
        (package / "presets").mkdir()
        preset_file(package / "presets", {"edge_min_pixels": 42}).rename(
            package / "presets" / "lsd_presets.json"
        )
        if repository_file:  # one where a checkout has it does not count
            elsewhere = tmp_path / "resources" / "presets"
            elsewhere.mkdir(parents=True)
            preset_file(elsewhere, {"edge_min_pixels": 7}).rename(
                elsewhere / "lsd_presets.json"
            )
        script = f"""
import lsfm_analyzer

assert lsfm_analyzer.__file__.startswith({str(package)!r}), lsfm_analyzer.__file__
session = lsfm_analyzer.Session()
session.apply_preset("fast")
values = {{p.name: p.value for p in session.parameters()}}
assert values["edge_min_pixels"] == 42, values["edge_min_pixels"]
"""
        path = os.pathsep.join([str(package.parent), *sys.path])
        run = subprocess.run(
            [sys.executable, "-c", script],
            cwd=tmp_path,
            env={**os.environ, "PYTHONPATH": path},
            capture_output=True,
            text=True,
            check=False,
        )
        assert run.returncode == 0, run.stderr[-2000:]

    def test_the_caller_names_another_file(self, tmp_path: Path) -> None:
        path = preset_file(tmp_path, {"edge_min_pixels": 42, "nms_th_low": 1})
        session = Session(preset_file=path)
        session.apply_preset("fast")
        assert values_of(session)["edge_min_pixels"] == 42
        assert values_of(session)["nms_th_low"] == 1.0

    def test_a_switch_of_the_file_sets_a_whole_number(
        self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        # as LsdEDLZ of lsfm-contrib takes its switch `validate` as 0 or 1
        monkeypatch.setattr(
            "lsfm_analyzer.session._INT_SWITCHES", frozenset({"edge_max_gap"})
        )
        session = Session(preset_file=preset_file(tmp_path, {"edge_max_gap": True}))
        session.apply_preset("fast")
        assert values_of(session)["edge_max_gap"] == 1
        with pytest.raises(AnalyzerError, match="edge_max_gap"):
            session.set_parameters({"edge_max_gap": False})

    def test_a_switch_value_for_a_number_is_refused(self, tmp_path: Path) -> None:
        session = Session(preset_file=preset_file(tmp_path, {"edge_max_gap": True}))
        before = values_of(session)
        with pytest.raises(AnalyzerError, match="edge_max_gap"):
            session.apply_preset("fast")
        assert values_of(session) == before

    @pytest.mark.parametrize(
        "faulty",
        [
            {"edge_max_gap": 3, "no_such_parameter": 1},
            {"edge_max_gap": 3, "edge_min_pixels": "many"},
            {"edge_max_gap": 3, "edge_min_pixels": 2.5},
        ],
        ids=["unknown-name", "text-for-int", "float-for-int"],
    )
    def test_a_faulty_preset_is_not_applied_in_part(
        self, tmp_path: Path, faulty: dict[str, object]
    ) -> None:
        session = Session(preset_file=preset_file(tmp_path, faulty))
        session.load_image(square_image())
        session.detect()
        before = values_of(session)
        with pytest.raises(AnalyzerError):
            session.apply_preset("fast")
        assert values_of(session) == before
        assert session.lines is not None

    @pytest.mark.parametrize(
        "detector, preset",
        [("LsdCC", "fastest"), ("LsdCC", "balanced"), ("LsdEL", "fast")],
        ids=["unknown-preset", "preset-not-in-file", "detector-not-in-file"],
    )
    def test_a_missing_preset_is_an_error(
        self, tmp_path: Path, detector: str, preset: str
    ) -> None:
        path = preset_file(tmp_path, {"edge_min_pixels": 42})
        session = Session(detector, preset_file=path)
        before = values_of(session)
        with pytest.raises(AnalyzerError, match=preset):
            session.apply_preset(preset)
        assert values_of(session) == before

    @pytest.mark.parametrize("content", [None, "{ no json", "{}"])
    def test_a_file_that_cannot_be_read_is_an_error(
        self, tmp_path: Path, content: str | None
    ) -> None:
        path = tmp_path / "presets.json"
        if content is not None:
            path.write_text(content, encoding="utf-8")
        session = Session(preset_file=path)
        before = values_of(session)
        with pytest.raises(AnalyzerError, match="presets.json"):
            session.apply_preset("fast")
        assert values_of(session) == before


class TestRefusedValues:
    """Values the detectors cannot work with."""

    @pytest.mark.parametrize(
        ("detector", "name", "value"),
        [
            ("LsdCC", "edge_min_pixels", 0),
            ("LsdBurns", "edge_min_pixels", -2147483648),
            ("LsdBurns", "edge_partitions", 0),
            ("LsdCC", "split_error_distance", -1.0),
            ("LsdEL", "split_error_distance", -1.0),
            ("LsdEP", "edge_max_gap", -1),
            ("LsdHoughP", "hough_rho", 1e9),
            ("LsdHoughP", "hough_theta", 1e300),
            ("LsdCC", "edge_min_pixels", 1),
            ("LsdFBW", "angle_th", 0.0),
            ("LsdBurns", "edge_partitions", 100000000),
        ],
    )
    def test_a_refused_value_leaves_all_parameters(
        self, detector: str, name: str, value: float
    ) -> None:
        session = Session(detector)
        before = session.parameters()
        with pytest.raises(AnalyzerError, match=name):
            session.set_parameters({"nms_th_low": 0.001, name: value})
        assert session.parameters() == before

    def test_a_refusal_says_what_is_wrong_and_nothing_more(self) -> None:
        with pytest.raises(AnalyzerError) as refused:
            Session("LsdCC").set_parameters({"edge_min_pixels": 1})
        assert str(refused.value) == "LsdCC: edge_min_pixels must be at least 2, not 1"

    def test_a_resolution_too_fine_for_the_image_is_an_error(self) -> None:
        session = loaded(square_image(), "LsdHoughP")
        session.set_parameters({"hough_theta": 1e-7})
        with pytest.raises(AnalyzerError, match="too fine") as refused:
            session.detect()
        assert "OpenCV" not in str(refused.value)

    def test_fbw_may_derive_its_size(self) -> None:
        Session("LsdFBW").set_parameters({"edge_min_pixels": 0})

    @pytest.mark.parametrize("preset", PRESETS)
    @pytest.mark.parametrize("name", TUNED)
    def test_every_preset_is_taken(self, name: str, preset: str) -> None:
        Session(name).apply_preset(preset)

    @pytest.mark.parametrize("name", DETECTORS)
    def test_the_presets_of_a_detector_are_told(self, name: str) -> None:
        offered = [] if name in NO_PRESETS else list(PRESETS)
        assert Session(name).presets == offered
        profiled = name not in NO_PRESETS
        assert Session(name).has_profile is profiled

    def test_a_preset_file_that_cannot_be_read_offers_none(
        self, tmp_path: Path
    ) -> None:
        assert Session(preset_file=tmp_path / "none.json").presets == []

    def test_phase_congruency_refuses_too_many_scales(self) -> None:
        session = Session("LsdEL PCSQ")
        before = session.parameters()
        with pytest.raises(AnalyzerError, match="grad_numScales"):
            session.set_parameters({"grad_numScales": 100000})
        assert session.parameters() == before


class TestAddedDetectors:
    """A session takes further detectors."""

    def test_an_added_detector_is_used(self) -> None:
        session = Session()
        session.add_detector("Mine", le_lsd.LsdBurns_f64)
        assert session.detectors == [*DETECTORS, "Mine"]
        session.load_image(square_image())
        session.set_detector("Mine")
        np.testing.assert_array_equal(
            session.detect(), detected(square_image(), "LsdBurns").lines
        )
        assert [p.name for p in session.parameters()] == sorted(
            le_lsd.LsdBurns_f64().values()
        )
        assert (session.presets, session.has_profile) == ([], False)
        assert DETECTORS == tuple(Session().detectors)

    def test_an_added_detector_keeps_its_parameters(self) -> None:
        session = Session()
        session.add_detector("Mine", le_lsd.LsdCC_f64)
        session.set_detector("Mine")
        session.set_parameters({"edge_min_pixels": 21})
        session.set_detector("LsdCC")
        assert values_of(session)["edge_min_pixels"] != 21
        session.set_detector("Mine")
        assert values_of(session)["edge_min_pixels"] == 21
        with pytest.raises(AnalyzerError, match="split_error_distance"):
            session.set_parameters(
                {"edge_min_pixels": 22, "split_error_distance": -1.0}
            )
        assert values_of(session)["edge_min_pixels"] == 21

    def test_a_name_the_presets_know_brings_presets_and_profile(self) -> None:
        session = Session()
        session.add_detector("LsdEL SUSAN", le_lsd.LsdEL_f64)
        session.set_detector("LsdEL SUSAN")
        assert session.presets == list(PRESETS)
        assert session.has_profile
        session.apply_preset("balanced")
        expected = preset_values("LsdEL SUSAN", "balanced")
        assert expected.items() <= values_of(session).items()

    def test_adding_the_chosen_name_again_replaces_it(self) -> None:
        session = Session()
        session.add_detector("Mine", le_lsd.LsdCC_f64)
        session.set_detector("Mine")
        session.load_image(square_image())
        session.detect()
        session.add_detector("Mine", le_lsd.LsdBurns_f64)
        assert session.lines is None
        assert session.detectors == [*DETECTORS, "Mine"]
        assert "edge_partitions" in values_of(session)

    @pytest.mark.parametrize(
        ("name", "factory", "message"),
        [
            ("LsdCC", le_lsd.LsdBurns_f64, "built in"),
            ("LsdEL RCMG", le_lsd.LsdBurns_f64, "built in"),
            ("", le_lsd.LsdBurns_f64, "name"),
            (3, le_lsd.LsdBurns_f64, "name"),
            ("Mine", le_lsd.LsdCC, "LsdBase_f64"),
            ("Mine", lambda: None, "LsdBase_f64"),
            ("Mine", "LsdCC", "cannot be made"),
            ("Mine", lambda: 1 / 0, "cannot be made"),
        ],
    )
    def test_a_refused_detector_changes_nothing(
        self, name: Any, factory: Any, message: str
    ) -> None:
        session = detected(square_image())
        with pytest.raises(AnalyzerError, match=message):
            session.add_detector(name, factory)
        assert session.detectors == list(DETECTORS)
        assert session.lines is not None

    def test_the_script_says_that_the_detector_has_to_be_added(
        self, tmp_path: Path
    ) -> None:
        session = Session()
        session.add_detector("Mine", le_lsd.LsdCC_f64)
        session.set_detector("Mine")
        session.set_parameters({"edge_min_pixels": 21})
        source = session.script()
        assert "session = Session()\n" in source
        assert "add it with session.add_detector()" in source
        assert "session.set_detector('Mine')" in source
        assert "'edge_min_pixels': 21" in source
        compile(source, "script", "exec")


def isoluminant_image() -> np.ndarray:
    """Draw two colors of one gray value that meet in a vertical edge.

    :return: An RGB image of 180 rows and 240 columns.
    """
    image = np.zeros((180, 240, 3), dtype=np.uint8)
    image[:, :120] = (200, 0, 0)
    image[:, 120:] = (0, 102, 0)
    return image


def rcmg_lines(image: np.ndarray) -> np.ndarray:
    """Detect with the color detector of the bindings.

    :param image: An RGB image.
    :return: Its lines.
    """
    detector = le_lsd.LsdELRcmg_f64()
    detector.detect(np.ascontiguousarray(image).copy())
    return np.array(detector.line_segments_array())


class TestColor:
    """A color detector reads the colors of the loaded image."""

    def test_only_rcmg_reads_color(self) -> None:
        for name in DETECTORS:
            assert Session(name).reads_color is (name == "LsdEL RCMG")

    @pytest.mark.parametrize("form", ["array", "file"])
    def test_an_edge_between_colors_of_one_gray_value(self, form: str) -> None:
        image = isoluminant_image()
        given: Any = image if form == "array" else encoded(image, "PNG")
        session = loaded(given, "LsdEL RCMG")
        assert np.ptp(session.image) == 0
        lines = session.detect()
        assert len(lines) >= 1
        np.testing.assert_allclose(lines[:, [0, 2]], 119.5, atol=1.0)
        session.set_detector("LsdEL")
        assert session.detect().shape == (0, 6)

    def test_the_colors_are_given_as_a_detector_reads_them(self) -> None:
        session = loaded(isoluminant_image())
        assert session.has_colors
        np.testing.assert_array_equal(session.prepared_colors, isoluminant_image())
        session.prepared_colors[:] = 0  # a copy
        assert np.any(session.prepared_colors)
        session.set_preprocessing(scale=0.5)
        assert session.prepared_colors.shape == (90, 120, 3)

    def test_a_gray_image_has_no_colors(self) -> None:
        session = loaded(square_image())
        assert not session.has_colors
        with pytest.raises(AnalyzerError, match="has no colors"):
            _ = session.prepared_colors
        assert not Session().has_colors
        with pytest.raises(AnalyzerError):
            _ = Session().prepared_colors

    def test_an_alpha_channel_is_dropped(self) -> None:
        image = np.dstack([isoluminant_image(), np.full((180, 240), 7, np.uint8)])
        session = loaded(encoded(image, "PNG"), "LsdEL RCMG")
        assert len(session.detect()) >= 1

    @pytest.mark.parametrize(
        "image",
        [
            square_image(),
            encoded(square_image(), "PNG"),
            encoded(np.dstack([square_image()] * 2), "PNG"),
            encoded(square_image() > 0, "PNG"),
        ],
        ids=["array", "gray", "gray and alpha", "black and white"],
    )
    def test_a_gray_image_is_refused(self, image: Any) -> None:
        session = loaded(image, "LsdEL RCMG")
        with pytest.raises(AnalyzerError, match="needs a color image"):
            session.detect()
        assert session.lines is None

    def test_a_refused_detection_keeps_the_lines_of_nothing_else(self) -> None:
        session = loaded(isoluminant_image(), "LsdEL RCMG")
        session.detect()
        session.load_image(square_image())
        with pytest.raises(AnalyzerError, match="needs a color image"):
            session.detect()

    def test_the_colors_are_copied(self) -> None:
        image = isoluminant_image()
        session = loaded(image, "LsdEL RCMG")
        image[:] = 0
        assert len(session.detect()) >= 1

    def test_scale_and_blur_apply_to_the_colors(self) -> None:
        image = isoluminant_image()
        session = loaded(image, "LsdEL RCMG")
        session.set_preprocessing(scale=0.5, blur=1.0)
        resize = le_imgproc.ResizeOperator(120, 90)
        scaled = np.asarray(resize.apply_copy(image.copy()))
        blur = le_imgproc.GaussianBlurOperator(1.0)
        expected = rcmg_lines(np.asarray(blur.apply_copy(scaled)))
        assert len(expected) >= 1
        np.testing.assert_array_equal(session.detect(), expected)

    def test_the_prepared_colors_are_kept_until_something_changes(self) -> None:
        session = loaded(isoluminant_image(), "LsdEL RCMG")
        session.set_preprocessing(noise=40.0)
        session.detect()
        first = session.layer_image("mag").pixels
        # the noise drawn once stays for another detection and another detector
        session.set_detector("LsdEL")
        session.set_detector("LsdEL RCMG")
        session.detect()
        np.testing.assert_array_equal(session.layer_image("mag").pixels, first)
        # and while only the blur changes, as for the gray image
        session.set_preprocessing(blur=1.0)
        session.set_preprocessing(blur=0.0)
        session.detect()
        np.testing.assert_array_equal(session.layer_image("mag").pixels, first)
        session.set_preprocessing(noise=30.0)
        session.detect()
        assert not np.array_equal(session.layer_image("mag").pixels, first)
        session.load_image(np.dstack([square_image()] * 3))
        session.set_preprocessing(noise=0.0)
        np.testing.assert_array_equal(
            session.detect(), rcmg_lines(np.dstack([square_image()] * 3))
        )

    def test_the_script_repeats_the_lines_of_a_color_file(self, tmp_path: Path) -> None:
        path = tmp_path / "colors.png"
        path.write_bytes(encoded(isoluminant_image(), "PNG"))
        session = loaded(path.read_bytes(), "LsdEL RCMG")
        lines = session.detect()
        repeated = run_script(session.script(), path)
        np.testing.assert_array_equal(repeated.lines, lines)


#: The built-in detectors that have a profile.
PROFILED = tuple(name for name in DETECTORS if name not in NO_PRESETS)

#: The values of a profile as they are by default.
PROFILE = {
    "detail": 50.0,
    "gap_tolerance": 50.0,
    "min_length": 50.0,
    "precision": 50.0,
    "contrast_factor": 1.0,
    "noise_factor": 1.0,
}


def profile_of(name: str, **values: float) -> dict[str, object]:
    """Ask the library's profile of a detector for its parameters.

    :param name: The detector the profiles know.
    :param values: Values of :data:`PROFILE` that differ.
    :return: The value of each parameter.
    """
    given = PROFILE | values
    profile = le_algorithm.DetectorProfile(
        given["detail"],
        given["gap_tolerance"],
        given["min_length"],
        given["precision"],
    )
    profile.contrast_factor = given["contrast_factor"]
    profile.noise_factor = given["noise_factor"]
    return {p["name"]: p["value"] for p in profile.to_params_by_name(name)}


class TestProfiles:
    """A profile is suggested by the image and sets a detector's parameters."""

    def test_the_image_suggests_a_profile(self) -> None:
        session = loaded(noise_image((120, 160)))
        session.set_preprocessing(blur=1.0)
        properties = le_algorithm.ImageAnalyzer.analyze(session.prepared_image)
        hints = properties.suggest_profile()
        suggested = session.suggest_profile()
        assert suggested == ProfileSuggestion(
            contrast=properties.contrast,
            noise_level=properties.noise_level,
            edge_density=properties.edge_density,
            dynamic_range=properties.dynamic_range,
            detail=hints.detail,
            gap_tolerance=hints.gap_tolerance,
            min_length=hints.min_length,
            precision=hints.precision,
            contrast_factor=hints.contrast_factor,
            noise_factor=hints.noise_factor,
        )
        # what it suggests can be applied
        session.apply_profile(**{name: getattr(suggested, name) for name in PROFILE})

    def test_a_suggestion_needs_an_image(self) -> None:
        with pytest.raises(AnalyzerError, match="no image"):
            Session().suggest_profile()

    @pytest.mark.parametrize("shape", SMALL_SHAPES)
    def test_the_smallest_image_has_a_suggestion(self, shape: tuple[int, int]) -> None:
        suggested = loaded(noise_image(shape)).suggest_profile()
        assert all(np.isfinite(value) for value in vars(suggested).values())

    def test_a_profile_sets_the_librarys_values(self) -> None:
        session = detected(square_image())
        before = values_of(session)
        session.apply_profile(detail=80, noise_factor=2)
        expected = profile_of("LsdCC", detail=80, noise_factor=2)
        assert expected["nms_th_low"] != before["nms_th_low"]
        assert values_of(session) == before | expected
        assert session.lines is None

    @pytest.mark.parametrize(
        "name", [name for name in PROFILED if name.startswith("LsdEL ")]
    )
    def test_a_variant_keeps_its_preset_in_the_middle(self, name: str) -> None:
        session = Session(name)
        kernel = values_of(session).get("grad_kernel_size")
        session.apply_profile()
        values = values_of(session)
        assert values.get("grad_kernel_size") == kernel
        for parameter, value in preset_values(name, "balanced").items():
            assert values[parameter] == pytest.approx(value, rel=1e-5)

    def test_a_variant_carries_the_librarys_values_over(self) -> None:
        session = Session("LsdEL QFSt Odd")
        session.set_parameters({"grad_kernel_size": 7})
        session.apply_profile(detail=90, precision=100)
        params = le_algorithm.DetectorProfile(90, 50, 50, 100).to_params_by_name(
            "LsdEL"
        )
        store = le_algorithm.PresetStore(str(PRESET_FILE))
        carried = store.carry_over(params, "LsdEL", "LsdEL QFSt Odd")
        values = values_of(session)
        for parameter in carried:
            name = parameter["name"]
            if name == "grad_kernel_size":
                assert values[name] == 7
            elif name in values:
                assert values[name] == parameter["value"]

    def test_an_added_variant_is_carried_over_too(self) -> None:
        session = Session()
        session.add_detector("LsdEL SUSAN", le_lsd.LsdEL_f64)
        session.set_detector("LsdEL SUSAN")
        session.apply_profile()
        for parameter, value in preset_values("LsdEL SUSAN", "balanced").items():
            assert values_of(session)[parameter] == pytest.approx(value, rel=1e-5)

    @pytest.mark.parametrize("name", PROFILED)
    def test_the_corner_values_are_taken(self, name: str) -> None:
        session = loaded(read_by(name, square_image()), name)
        for corner in itertools.product((0, 100), (0, 100), (0, 100), (0, 100)):
            for contrast, noise in ((0.1, 0.5), (2.0, 2.0)):
                session.apply_profile(
                    detail=corner[0],
                    gap_tolerance=corner[1],
                    min_length=corner[2],
                    precision=corner[3],
                    contrast_factor=contrast,
                    noise_factor=noise,
                )
                assert session.detect().shape[1] == 6

    @pytest.mark.parametrize("name", NO_PRESETS)
    def test_a_detector_without_a_profile_is_refused(self, name: str) -> None:
        session = Session(name)
        before = session.parameters()
        with pytest.raises(AnalyzerError, match="has no profile"):
            session.apply_profile(detail=80)
        assert session.parameters() == before

    @pytest.mark.parametrize("name", PROFILE)
    @pytest.mark.parametrize(
        "value", [-1.0, 101, float("nan"), float("inf"), 10**400, "50", True, None]
    )
    def test_a_faulty_value_changes_nothing(self, name: str, value: object) -> None:
        session = Session()
        before = session.parameters()
        with pytest.raises(AnalyzerError, match=name):
            session.apply_profile(**{name: value})  # type: ignore[arg-type]
        assert session.parameters() == before

    @pytest.mark.parametrize(
        ("name", "value"),
        [
            ("contrast_factor", 0.09),
            ("contrast_factor", 2.01),
            ("noise_factor", 0.49),
            ("noise_factor", 2.01),
        ],
    )
    def test_a_factor_beside_its_range_is_refused(
        self, name: str, value: float
    ) -> None:
        with pytest.raises(AnalyzerError, match=name):
            Session().apply_profile(**{name: value})

    def test_an_unreadable_preset_file_stops_a_variant_alone(
        self, tmp_path: Path
    ) -> None:
        session = Session(preset_file=tmp_path / "none.json")
        session.apply_profile(detail=80)
        session.set_detector("LsdEL RMG")
        before = session.parameters()
        with pytest.raises(AnalyzerError, match="none.json"):
            session.apply_profile()
        assert session.parameters() == before


GRADIENT_LAYERS = ("gx", "gy", "mag")
EDGE_LAYERS = ("gx", "gy", "dir", "mag", "edge_map")
SEGMENT_LAYERS = ("gx", "gy", "mag", "edge_map", "segment_map")
RESPONSE_LAYERS = (*EDGE_LAYERS, "even", "odd", "energy", "phase")

#: The layers each detector offers, in its order.
LAYERS = {
    "LsdBurns": (*GRADIENT_LAYERS, "pmap", "spmap"),
    "LsdCC": SEGMENT_LAYERS,
    "LsdCP": SEGMENT_LAYERS,
    "LsdEL": EDGE_LAYERS,
    "LsdEP": EDGE_LAYERS,
    "LsdFBW": (*GRADIENT_LAYERS, "th_dir"),
    "LsdHoughP": (*EDGE_LAYERS, "canny_map"),
    "LsdED": EDGE_LAYERS,
    "LsdES": EDGE_LAYERS,
    "LsdHough": (*EDGE_LAYERS, "canny_map"),
} | {
    # a quadrature filter gives its responses too, the other edge sources not
    name: EDGE_LAYERS if name in ("LsdEL RMG", "LsdEL RCMG") else RESPONSE_LAYERS
    for name in DETECTORS
    if name.startswith("LsdEL ")
}

#: The detectors that link edge pixels also offer their edge segments, last.
LINKING = tuple(
    name
    for name in DETECTORS
    if name.split()[0] in ("LsdEL", "LsdEP", "LsdED", "LsdES")
)
LAYERS |= {name: (*LAYERS[name], "edge_segments") for name in LINKING}


def detected(image: np.ndarray, detector: str = "LsdCC") -> Session:
    """Open a session on an image and detect its lines.

    :param image: The image to load.
    :param detector: The detector to choose.
    :return: The session.
    """
    session = loaded(image, detector)
    session.detect()
    return session


def layer_of(detector: str, image: np.ndarray, name: str) -> np.ndarray:
    """Read a layer from a detector of the bindings.

    :param detector: The detector's name.
    :param image: The image to detect on.
    :param name: The layer's name.
    :return: A copy of the layer.
    """
    instance = bare(detector)
    instance.detect(read_by(detector, image).copy())
    if name == "edge_segments":
        linking: Any = instance
        return np.array(linking.segment_map())
    return np.array(instance.image_data_by_name(name))


def shown_as(name: str, raw: np.ndarray) -> tuple[np.ndarray, float, float]:
    """Map a layer to 8 bit the way a session shows it.

    :return: The pixels and the values that 0 and 255 stand for.
    """
    if name == "edge_segments":
        # six levels in turn, so that neighbors in the list differ
        pixels = np.where(raw < 0, 0, 64 + 32 * (raw % 6)).astype(np.uint8)
        return pixels, -1, raw.max()
    pixels, _, _ = le_imgproc.to_display(raw)
    return np.asarray(pixels), raw.min(), raw.max()


class LayerStub:
    """A detector that hands out one given layer and notes what it was asked."""

    def __init__(self, layer: np.ndarray | Exception) -> None:
        self.layer = layer
        self.asked: list[str] = []

    def image_data_descriptor(self) -> list[le_lsd.DataDescriptorEntry]:
        return [le_lsd.DataDescriptorEntry("mag", "Gradient magnitude")]

    def image_data_by_name(self, name: str) -> np.ndarray:
        self.asked.append(name)
        if isinstance(self.layer, Exception):
            raise self.layer
        return self.layer


def stubbed(layer: np.ndarray | Exception) -> tuple[Session, LayerStub]:
    """Detect and then put a stub in the detector's place.

    :param layer: What the stub hands out, or raises.
    :return: The session and the stub.
    """
    session = detected(square_image())
    stub = LayerStub(layer)
    # no detector of the library hands out such a layer
    session._instances["LsdCC"] = stub  # type: ignore[assignment]
    return session, stub


class TestLayers:
    """Layers are listed, shown and read at a pixel."""

    @pytest.mark.parametrize("name", DETECTORS)
    def test_every_detector_lists_its_layers(self, name: str) -> None:
        layers = Session(name).layers()
        assert tuple(layer.name for layer in layers) == LAYERS[name]
        assert all(isinstance(layer, Layer) for layer in layers)
        assert all(layer.description for layer in layers)

    @pytest.mark.parametrize("name", DETECTORS)
    def test_every_layer_is_shown_and_read(self, name: str) -> None:
        # a scaled image, so that the layer's size is that of the prepared one
        session = loaded(read_by(name, square_image()[:200]), name)
        session.set_preprocessing(scale=0.5)
        session.detect()
        for layer in LAYERS[name]:
            raw = layer_of(name, session.prepared_image, layer)
            shown = session.layer_image(layer)
            assert shown.pixels.dtype == np.uint8
            assert shown.pixels.shape == raw.shape == (100, 120)
            expected, lowest, highest = shown_as(layer, raw)
            assert (shown.lowest, shown.highest) == (lowest, highest)
            np.testing.assert_array_equal(shown.pixels, expected)
            row, column = np.unravel_index(raw.argmax(), raw.shape)
            for x, y in ((int(column), int(row)), (0, 0), (119, 99), (17, 40)):
                value = session.layer_value(layer, x, y)
                assert type(value) is (float if raw.dtype.kind == "f" else int)
                assert value == raw[y, x]

    @pytest.mark.parametrize("name", [n for n in DETECTORS if "dir" in LAYERS[n]])
    def test_the_direction_of_noise_is_shown_as_its_values_are(self, name: str) -> None:
        # noise has every direction, many of them next to a step of 8 bit
        pixels = np.random.default_rng(5).integers(0, 256, (200, 240), np.uint8)
        session = loaded(read_by(name, pixels), name)
        session.detect()

        shown = session.layer_image("dir")

        raw = layer_of(name, session.prepared_image, "dir")
        expected, lowest, highest = le_imgproc.to_display(raw)
        np.testing.assert_array_equal(shown.pixels, expected)
        assert (shown.lowest, shown.highest) == (lowest, highest)

    def test_0_and_255_stand_for_the_range(self) -> None:
        shown = detected(step_image()).layer_image("gx")
        assert shown.lowest < shown.highest
        assert (shown.pixels.min(), shown.pixels.max()) == (0, 255)

    def test_numpy_coordinates_are_taken(self) -> None:
        session = detected(step_image())
        value = session.layer_value("mag", np.int64(119), np.int32(90))
        assert value == session.layer_value("mag", 119, 90) > 0

    @pytest.mark.parametrize(
        "x, y",
        [(-1, 0), (0, -1), (240, 0), (0, 180), (1.0, 0), (0, True), ("0", 0)],
    )
    def test_a_pixel_outside_the_image_is_refused(self, x: object, y: object) -> None:
        session = detected(step_image())
        with pytest.raises(AnalyzerError):
            session.layer_value("mag", x, y)  # type: ignore[arg-type]

    @pytest.mark.parametrize("name", ["nothing", "", "dir", None, ["mag"]])
    def test_an_unknown_layer_is_refused(self, name: object) -> None:
        # "dir" is a layer of other detectors, not of LsdCC
        session = detected(square_image())
        with pytest.raises(AnalyzerError, match="layer"):
            session.layer_image(name)  # type: ignore[arg-type]
        with pytest.raises(AnalyzerError, match="layer"):
            session.layer_value(name, 0, 0)  # type: ignore[arg-type]

    @pytest.mark.parametrize(
        "change",
        [
            lambda session: session.load_image(step_image()),
            lambda session: session.set_preprocessing(blur=1.0),
            lambda session: session.set_detector("LsdEL"),
            lambda session: session.set_parameters({"edge_min_pixels": 20}),
        ],
        ids=["image", "preprocessing", "detector", "parameter"],
    )
    def test_no_layer_without_lines(self, change: Callable[[Session], None]) -> None:
        session = detected(square_image())
        change(session)
        with pytest.raises(AnalyzerError, match="detect"):
            session.layer_image("mag")
        with pytest.raises(AnalyzerError, match="detect"):
            session.layer_value("mag", 0, 0)

    def test_no_layer_before_a_detection(self) -> None:
        for session in (Session(), loaded(square_image())):
            with pytest.raises(AnalyzerError, match="detect"):
                session.layer_image("mag")

    def test_a_shown_layer_is_a_copy(self) -> None:
        session = detected(square_image())
        value = session.layer_value("mag", 30, 100)
        kept = session.layer_image("mag").pixels
        expected = kept.copy()
        kept_and_written = session.layer_image("mag").pixels
        kept_and_written[:] = 1
        assert session.layer_value("mag", 30, 100) == value
        session.load_image(np.zeros((240, 240), dtype=np.uint8))
        session.detect()
        np.testing.assert_array_equal(kept, expected)

    def test_only_the_asked_layer_is_computed(self) -> None:
        session, stub = stubbed(np.zeros((240, 240), np.int32))
        session.layer_image("mag")
        session.layer_value("mag", 0, 0)
        assert stub.asked == ["mag", "mag"]

    @pytest.mark.parametrize(
        "layer",
        [
            np.zeros((0, 0), np.uint8),
            np.zeros((240, 240, 3), np.uint8),
            np.zeros((120, 240), np.uint8),
            RuntimeError("no such layer"),
        ],
        ids=["empty", "three channels", "other size", "error"],
    )
    def test_a_layer_that_is_no_image_is_refused(
        self, layer: np.ndarray | Exception
    ) -> None:
        session, _ = stubbed(layer)
        with pytest.raises(AnalyzerError, match="mag"):
            session.layer_image("mag")
        with pytest.raises(AnalyzerError, match="mag"):
            session.layer_value("mag", 0, 0)


class TestEdit:
    """A line is moved or set."""

    def test_a_shift_goes_along_the_normal(self) -> None:
        session = detected(step_image())
        before = session.detect()
        nx, ny = before[0, 4:]
        session.move_line(0, shift=2.0)
        after = session.lines
        assert after is not None
        np.testing.assert_allclose(after[0, :4], before[0, :4] + [2 * nx, 2 * ny] * 2)
        np.testing.assert_allclose(after[0, 4:], before[0, 4:])
        np.testing.assert_array_equal(after[1:], before[1:])
        assert session.steps == ["Move line 0"]

    def test_a_move_is_asked_about_without_keeping_it(self) -> None:
        session = detected(square_image())
        before = session.lines
        assert before is not None
        moved = session.moved_line(1, shift=2.0, rotate=10.0, start=-1.0, end=3.0)
        assert moved.shape == (6,) and moved.dtype == np.float64
        assert not np.allclose(moved, before[1])
        np.testing.assert_array_equal(session.lines, before)
        assert session.steps == []
        session.move_line(1, shift=2.0, rotate=10.0, start=-1.0, end=3.0)
        after = session.lines
        assert after is not None
        np.testing.assert_array_equal(after[1], moved)

    def test_shift_rotation_and_ends_apply_in_this_order(self) -> None:
        session = detected(square_image())
        lines = session.detect()
        x1, y1, x2, y2, nx, ny = lines[0]
        shift, angle, start, end = 3.0, 30.0, 2.0, 5.0
        # shifted along the normal, then turned about the center, then both
        # ends moved along the direction (ny, -nx) of the turned line
        ends = np.array([[x1, y1], [x2, y2]]) + shift * np.array([nx, ny])
        center = ends.mean(axis=0)
        cos, sin = np.cos(np.radians(angle)), np.sin(np.radians(angle))
        turn = np.array([[cos, -sin], [sin, cos]])
        ends = (ends - center) @ turn.T + center
        normal = turn @ [nx, ny]
        direction = np.array([normal[1], -normal[0]])
        ends += np.array([[start], [end]]) * direction
        moved = session.moved_line(0, shift=shift, rotate=angle, start=start, end=end)
        np.testing.assert_allclose(moved, [*ends.ravel(), *normal], atol=1e-9)

    def test_a_line_against_its_direction_keeps_its_side(self) -> None:
        session = detected(square_image())
        x1, y1, x2, y2, nx, ny = session.detect()[0]
        backwards = session.lines
        assert backwards is not None
        backwards[0] = [x2, y2, x1, y1, nx, ny]
        session._commit(backwards, "Turn", None)
        moved = session.moved_line(0, shift=1.0)
        np.testing.assert_allclose(
            moved, [x2 + nx, y2 + ny, x1 + nx, y1 + ny, nx, ny], atol=1e-9
        )
        # an end moves from the first point towards the second, so a positive
        # value lengthens at the second point whichever way the line runs
        moved = session.moved_line(0, end=2.0)
        np.testing.assert_allclose(
            moved, [x2, y2, x1 - 2 * ny, y1 + 2 * nx, nx, ny], atol=1e-9
        )

    def test_a_move_by_nothing_is_no_step(self) -> None:
        session = detected(square_image())
        before = session.lines
        session.move_line(0, shift=0, rotate=0.0, start=0.0, end=0.0)
        assert session.steps == []
        np.testing.assert_array_equal(session.lines, before)
        np.testing.assert_array_equal(session.moved_line(0), before[0])  # type: ignore[index]

    @pytest.mark.parametrize("name", ["shift", "rotate", "start", "end"])
    @pytest.mark.parametrize(
        "value", [float("nan"), float("inf"), "1", None, True, 10**400]
    )
    def test_a_faulty_value_changes_nothing(self, name: str, value: object) -> None:
        session = detected(square_image())
        before = session.lines
        for call in (session.move_line, session.moved_line):
            with pytest.raises(AnalyzerError, match=name):
                call(0, **{name: value})  # type: ignore[arg-type]
        np.testing.assert_array_equal(session.lines, before)
        assert session.steps == []

    def test_a_result_without_length_is_refused(self) -> None:
        session = detected(square_image())
        before = session.lines
        assert before is not None
        length = float(np.hypot(*(before[0, 2:4] - before[0, :2])))
        for start, end in (
            (length, 0.0),
            (0.0, -length),
            (length / 2 + 1, -length / 2 - 1),
            (2 * length, 0.0),
        ):
            with pytest.raises(AnalyzerError, match="length"):
                session.move_line(0, start=start, end=end)
        with pytest.raises(AnalyzerError, match="finite"):
            session.move_line(0, start=-1e308, end=1e308)
        np.testing.assert_array_equal(session.lines, before)
        assert session.steps == []

    def test_a_line_is_set_by_its_end_points(self) -> None:
        session = detected(step_image())
        lines = session.detect()
        side = np.sign(lines[0, 4])
        # the line runs from the first point to the second, whichever way
        for first, second in (((10, 20), (30, 60)), ((30, 60), (10, 20))):
            session.set_line(0, *first, *second)
            after = session.lines
            assert after is not None
            np.testing.assert_array_equal(after[0, :4], [*first, *second])
            across = np.subtract(second, first)
            assert abs(float(after[0, 4:] @ across)) < 1e-9
            np.testing.assert_allclose(np.hypot(*after[0, 4:]), 1.0)
            assert np.sign(after[0, 4]) == side
            np.testing.assert_array_equal(after[1:], lines[1:])
        assert session.steps == ["Set line 0", "Set line 0"]

    def test_setting_the_end_points_a_line_has_is_no_step(self) -> None:
        session = detected(square_image())
        lines = session.detect()
        session.set_line(0, *lines[0, :4])
        assert session.steps == []
        np.testing.assert_array_equal(session.lines, lines)

    @pytest.mark.parametrize(
        "points",
        [
            (1.0, 2.0, 1.0, 2.0),
            (float("nan"), 0.0, 1.0, 1.0),
            (0.0, 0.0, float("inf"), 1.0),
            (0.0, "0", 1.0, 1.0),
            (-1e308, 0.0, 1e308, 0.0),
        ],
    )
    def test_faulty_end_points_change_nothing(self, points: tuple[Any, ...]) -> None:
        session = detected(square_image())
        before = session.lines
        with pytest.raises(AnalyzerError):
            session.set_line(0, *points)
        np.testing.assert_array_equal(session.lines, before)
        assert session.steps == []

    @pytest.mark.parametrize("line", [-1, 10**6, 0.0, True, "0", None])
    def test_a_line_that_is_not_there_is_refused(self, line: Any) -> None:
        session = detected(square_image())
        with pytest.raises(AnalyzerError, match="line"):
            session.move_line(line, shift=1.0)
        with pytest.raises(AnalyzerError, match="line"):
            session.moved_line(line, shift=1.0)
        with pytest.raises(AnalyzerError, match="line"):
            session.set_line(line, 0, 0, 1, 1)
        assert session.steps == []

    def test_there_is_nothing_to_change_without_lines(self) -> None:
        for session in (Session(), loaded(square_image())):
            with pytest.raises(AnalyzerError, match="detect"):
                session.move_line(0, shift=1.0)
            with pytest.raises(AnalyzerError, match="detect"):
                session.set_line(0, 0, 0, 1, 1)
            with pytest.raises(AnalyzerError, match="undo"):
                session.undo()


def broken_image() -> NDArray[np.uint8]:
    """Draw a bright bar on black that a dark gap of 4 pixels breaks.

    :return: A gray image of 120 rows and 160 columns.
    """
    image = np.zeros((120, 160), dtype=np.uint8)
    image[30:90, 20:140] = 200
    image[30:90, 78:82] = 0
    return image


class Fails(Tool):
    """Fail where the test says so."""

    name = "Fails"
    broken = False

    def run(self, view: ToolView) -> Lines:
        if type(self).broken:
            raise RuntimeError("out of order")
        return Lines(view.lines[1:])


class TestLinesBefore:
    """The lines before the last step are kept."""

    def test_there_are_none_without_a_step(self) -> None:
        session = Session()
        assert session.previous_lines is None
        session.load_image(broken_image())
        session.detect()
        assert session.previous_lines is None

    def test_after_a_filter_they_are_the_unfiltered_ones(self) -> None:
        session = Session()
        session.load_image(broken_image())
        unfiltered = session.detect()
        session.run_tool("Filter by significance", {"mode": "best", "count": 2})
        before = session.previous_lines
        assert before is not None
        np.testing.assert_array_equal(before, unfiltered)
        before[:] = 0.0
        np.testing.assert_array_equal(session.previous_lines, unfiltered)
        session.undo()
        assert session.previous_lines is None

    def test_they_are_those_of_the_last_step(self) -> None:
        session = detected(broken_image())
        session.move_line(0, shift=1.0)
        between = session.lines
        session.move_line(1, shift=1.0)
        np.testing.assert_array_equal(session.previous_lines, between)
        session.detect()
        assert session.previous_lines is None


class TestRepeatSteps:
    """Tool steps are run again after a new detection."""

    def test_joined_and_filtered_lines_are_so_again(self) -> None:
        session = Session()
        session.load_image(broken_image())
        count = len(session.detect())
        assert session.repeatable == []
        session.run_tool("Join broken lines")
        joined = session.lines
        assert joined is not None and len(joined) < count
        session.run_tool("Filter by significance", {"mode": "best", "count": 3})
        session.set_parameters({"edge_min_pixels": 20})
        other = session.detect()
        assert session.repeatable == ["Join broken lines", "Filter by significance"]
        assert session.steps == []

        session.repeat_steps()

        assert session.steps == ["Join broken lines", "Filter by significance"]
        lines = session.lines
        assert lines is not None and len(lines) == 3
        by_hand = Session()
        by_hand.load_image(broken_image())
        by_hand.set_parameters({"edge_min_pixels": 20})
        np.testing.assert_array_equal(by_hand.detect(), other)
        by_hand.run_tool("Join broken lines")
        by_hand.run_tool("Filter by significance", {"mode": "best", "count": 3})
        np.testing.assert_array_equal(lines, by_hand.lines)
        assert session.script() == by_hand.script()

    def test_a_tool_that_reads_the_selection_is_not_repeated(self) -> None:
        class Reads(Tool):
            name = "Reads"

            def run(self, view: ToolView) -> Lines:
                return Lines(np.delete(view.lines, view.selected or 0, axis=0))

        session = detected(broken_image())
        session.add_tool(Reads)
        session.run_tool("Reads", selected=1)
        session.run_tool("Reads")
        session.detect()
        assert session.repeatable == ["Reads"]

    def test_changes_that_name_a_line_are_not_repeated(self) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        session.move_line(0, shift=1.0)
        session.set_line(1, 5.0, 5.0, 50.0, 60.0)
        session.run_tool("Optimize position", {"selected_only": True}, selected=0)
        session.run_tool("Flip direction", selected=0)
        session.run_tool("Flip normals", selected=-1)
        assert len(session.steps) == 6
        session.detect()
        # the flips are given a selected line and do not read it
        assert session.repeatable == ["Flip normals", "Flip direction", "Flip normals"]

    def test_the_recipe_survives_a_repeat_that_changes_nothing(self) -> None:
        class Once(Tool):
            name = "Once"
            done: list[None] = []

            def run(self, view: ToolView) -> Lines | None:
                if self.done:
                    return None
                self.done.append(None)
                return Lines(view.lines[1:])

        session = detected(broken_image())
        session.add_tool(Once)
        session.run_tool("Once")
        session.run_tool("Flip normals")
        session.detect()
        unchanged = session.lines

        session.repeat_steps()

        assert session.steps == ["Once", "Flip normals"]
        session.undo()
        np.testing.assert_array_equal(session.lines, unchanged)
        session.undo()
        np.testing.assert_array_equal(session.lines, unchanged)
        session.repeat_steps()
        session.detect()
        assert session.repeatable == ["Once", "Flip normals"]

    def test_an_undone_step_is_not_repeated(self) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        session.run_tool("Flip direction")
        session.undo()
        session.detect()
        assert session.repeatable == ["Flip normals"]

    def test_a_detection_without_tool_steps_keeps_them(self) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        session.detect()
        session.detect()
        assert session.repeatable == ["Flip normals"]
        session.move_line(0, shift=1.0)
        session.detect()
        assert session.repeatable == ["Flip normals"]
        session.run_tool("Flip direction")
        session.detect()
        assert session.repeatable == ["Flip direction"]

    @pytest.mark.parametrize(
        "drop",
        [
            lambda session: session.set_preprocessing(blur=1.0),
            lambda session: session.set_detector("LsdEL"),
            lambda session: session.set_parameters({"edge_min_pixels": 20}),
        ],
        ids=["preprocessing", "detector", "parameter"],
    )
    def test_a_changed_setting_keeps_them_for_the_detection(
        self, drop: Callable[[Session], object]
    ) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        drop(session)
        with pytest.raises(AnalyzerError, match="Flip normals.*detect"):
            session.repeat_steps()
        session.detect()
        assert session.repeatable == ["Flip normals"]
        session.repeat_steps()
        assert session.steps == ["Flip normals"]

    def test_a_new_image_drops_them(self) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        session.detect()
        session.run_tool("Flip direction")
        session.load_image(broken_image())
        session.detect()
        assert session.repeatable == []
        with pytest.raises(AnalyzerError, match="repeat"):
            session.repeat_steps()
        assert session.steps == []

    def test_a_tool_that_fails_keeps_the_steps_made(self) -> None:
        session = detected(broken_image())
        session.add_tool(Fails)
        session.run_tool("Flip normals")
        session.run_tool("Fails")
        session.run_tool("Flip direction")
        session.detect()
        Fails.broken = True
        try:
            with pytest.raises(AnalyzerError, match="Fails.*out of order"):
                session.repeat_steps()
        finally:
            Fails.broken = False
        assert session.steps == ["Flip normals"]
        assert session.repeatable == []
        session.detect()
        assert session.repeatable == ["Flip normals", "Fails", "Flip direction"]

    def test_the_steps_are_repeated_once(self) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        session.run_tool("Flip direction")
        session.detect()
        session.repeat_steps()
        lines = session.lines
        assert session.repeatable == []
        with pytest.raises(AnalyzerError, match="repeat"):
            session.repeat_steps()
        np.testing.assert_array_equal(session.lines, lines)

        # offered again only once every repeated step is undone
        session.undo()
        assert session.repeatable == []
        session.undo()
        assert session.repeatable == ["Flip normals", "Flip direction"]
        session.repeat_steps()
        np.testing.assert_array_equal(session.lines, lines)

    def test_an_own_step_on_top_is_undone_without_offering_again(self) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        session.detect()
        session.repeat_steps()
        session.run_tool("Flip direction")
        session.undo()
        assert session.repeatable == []
        session.undo()
        assert session.repeatable == ["Flip normals"]

    def test_a_first_tool_that_fails_is_offered_after_a_detection(self) -> None:
        session = detected(broken_image())
        session.add_tool(Fails)
        session.run_tool("Fails")
        session.detect()
        Fails.broken = True
        try:
            with pytest.raises(AnalyzerError, match="out of order"):
                session.repeat_steps()
        finally:
            Fails.broken = False
        assert (session.steps, session.repeatable) == ([], [])
        session.detect()
        assert session.repeatable == ["Fails"]

    @pytest.mark.parametrize("undone", [0, 1], ids=["all", "part"])
    def test_a_history_of_repeated_steps_keeps_the_recipe(self, undone: int) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        session.run_tool("Flip direction")
        session.detect()
        session.repeat_steps()
        for _ in range(undone):
            session.undo()
        session.move_line(0, shift=1.0)
        session.detect()
        assert session.repeatable == ["Flip normals", "Flip direction"]

    def test_an_own_tool_after_a_repeat_replaces_the_recipe(self) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        session.detect()
        session.repeat_steps()
        session.run_tool("Flip direction")
        session.detect()
        assert session.repeatable == ["Flip normals", "Flip direction"]
        session.run_tool("Flip direction")
        session.detect()
        assert session.repeatable == ["Flip direction"]

    def test_the_list_handed_out_is_a_copy(self) -> None:
        session = detected(broken_image())
        session.run_tool("Flip normals")
        session.detect()
        session.repeatable.clear()
        assert session.repeatable == ["Flip normals"]


class TestSteps:
    """Changes are steps that can be undone."""

    def test_two_changes_are_undone(self) -> None:
        session = detected(square_image())
        detected_lines = session.lines
        session.move_line(1, shift=2.0)
        between = session.lines
        session.set_line(3, 5.0, 5.0, 50.0, 60.0)
        assert session.steps == ["Move line 1", "Set line 3"]
        session.undo()
        np.testing.assert_array_equal(session.lines, between)
        assert session.steps == ["Move line 1"]
        session.undo()
        np.testing.assert_array_equal(session.lines, detected_lines)
        assert session.steps == []
        with pytest.raises(AnalyzerError, match="undo"):
            session.undo()
        np.testing.assert_array_equal(session.lines, detected_lines)

    def test_the_last_fifty_steps_are_undone(self) -> None:
        session = detected(square_image())
        states = [session.lines]
        for _ in range(60):
            session.move_line(0, shift=0.5)
            states.append(session.lines)
        for count in range(59, 9, -1):
            session.undo()
            np.testing.assert_array_equal(session.lines, states[count])
        assert session.steps == ["Move line 0"] * 10
        with pytest.raises(AnalyzerError, match="undo"):
            session.undo()
        np.testing.assert_array_equal(session.lines, states[10])

    @pytest.mark.parametrize(
        "drop",
        [
            lambda session: session.detect(),
            lambda session: session.load_image(step_image()),
            lambda session: session.set_preprocessing(blur=1.0),
            lambda session: session.set_detector("LsdEL"),
            lambda session: session.set_parameters({"edge_min_pixels": 20}),
        ],
        ids=["detect", "image", "preprocessing", "detector", "parameter"],
    )
    def test_what_drops_the_lines_drops_the_steps(
        self, drop: Callable[[Session], object]
    ) -> None:
        session = detected(square_image())
        session.move_line(0, shift=1.0)
        drop(session)
        assert session.steps == []
        with pytest.raises(AnalyzerError, match="undo"):
            session.undo()

    def test_an_array_handed_out_is_not_changed(self) -> None:
        session = detected(square_image())
        lines = session.detect()
        kept = lines.copy()
        given = session.lines
        assert given is not None
        session.move_line(0, shift=1.0)
        moved = session.lines
        assert moved is not None
        moved_kept = moved.copy()
        session.set_line(1, 0, 0, 9, 9)
        session.undo()
        session.undo()
        np.testing.assert_array_equal(lines, kept)
        np.testing.assert_array_equal(given, kept)
        np.testing.assert_array_equal(moved, moved_kept)

    def test_lines_committed_are_copied(self) -> None:
        session = detected(square_image())
        new = session.lines
        assert new is not None
        session._commit(new, "Nothing", None)
        assert session.steps == []
        new = new[:2]
        session._commit(new, "Keep two", None)
        new[:] = 0
        assert session.steps == ["Keep two"]
        kept = session.lines
        assert kept is not None and len(kept) == 2 and kept.any()


def run_script(source: str, image: Path) -> Session:
    """Run a session's script on an image file.

    :param source: The script.
    :param image: The image file to fill in.
    :return: The session the script made.
    """
    placeholder = '"path/to/image"'
    assert source.count(placeholder) == 1
    namespace: dict[str, Any] = {}
    exec(source.replace(placeholder, repr(str(image))), namespace)
    session: Session = namespace["session"]
    return session


class TestWrittenScript:
    """A script repeats a session."""

    @pytest.fixture
    def image_file(self, tmp_path: Path) -> Path:
        path = tmp_path / "square.png"
        path.write_bytes(encoded(square_image(), "PNG"))
        return path

    def test_the_script_repeats_the_lines(self, image_file: Path) -> None:
        session = Session("LsdEL")
        session.load_image(image_file.read_bytes())
        session.set_preprocessing(scale=2.0, blur=0.5)
        session.apply_preset("accurate")
        lines = session.detect()
        session.move_line(1, shift=1.5, rotate=-3.0, start=2, end=np.float64(4))
        x1, y1, x2, y2 = session.lines[0, :4]  # type: ignore[index]
        session.set_line(0, x2, y2, x1, y1)
        session.move_line(np.int64(2), end=-1.0)
        session.undo()
        kept = session.lines
        assert kept is not None and not np.array_equal(kept, lines)
        source = session.script()
        assert "set_preprocessing(scale=2.0, blur=0.5)" in source
        assert "#" not in source.split("session.detect()")[1]
        repeated = run_script(source, image_file)
        np.testing.assert_array_equal(repeated.lines, session.lines)
        assert repeated.steps == session.steps
        assert repeated.parameters() == session.parameters()

    @pytest.mark.parametrize("name", DETECTORS)
    def test_defaults_are_not_written(self, name: str, image_file: Path) -> None:
        image_file.write_bytes(encoded(read_by(name, square_image()), "PNG"))
        session = Session(name)
        session.load_image(image_file.read_bytes())
        lines = session.detect()
        source = session.script()
        assert "set_parameters" not in source
        assert "set_preprocessing" not in source
        repeated = run_script(source, image_file)
        assert repeated.detector == name
        np.testing.assert_array_equal(repeated.lines, lines)

    def test_only_changed_parameters_are_written(self) -> None:
        session = Session()
        session.set_parameters({"edge_min_pixels": 20})
        source = session.script()
        assert "'edge_min_pixels': 20" in source
        assert "nms_th_low" not in source
        compile(source, "script", "exec")

    def test_added_noise_is_said(self) -> None:
        session = Session()
        session.set_preprocessing(noise=3.0)
        source = session.script()
        assert "set_preprocessing(noise=3.0)" in source
        assert any(
            line.startswith("#") and "noise" in line for line in source.splitlines()
        )

    def test_a_step_that_cannot_be_repeated_is_said(self) -> None:
        session = detected(square_image())
        lines = session.detect()
        session._commit(lines[:2], "Keep\ntwo", None)
        source = session.script()
        assert "# The step 'Keep\\ntwo' cannot be repeated" in source
        compile(source, "script", "exec")

    @pytest.mark.parametrize("value", ["nan", "inf", "-inf"])
    def test_a_number_that_is_not_finite_is_python(
        self, value: str, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        # no setter takes such a number, so a detector of the test's holds it
        values = dict(le_lsd.LsdCC_f64().values())
        values["nms_th_low"] = SimpleNamespace(value=float(value))
        detector = SimpleNamespace(values=lambda: values)
        session = Session()
        monkeypatch.setitem(session._instances, "LsdCC", detector)
        source = session.script()
        assert f"'nms_th_low': float(\"{value}\")" in source
        compile(source, "script", "exec")


def direct_profile(
    image: np.ndarray, line: np.ndarray, offsets: list[float]
) -> tuple[np.ndarray, np.ndarray]:
    """Sample a profile with the bindings alone.

    :param image: The image or layer to sample.
    :param line: One row of the lines, running along its direction.
    :param offsets: The sideways offsets.
    :return: Mean and deviation per offset.
    """
    x1, y1, x2, y2, nx, ny = line
    segment = le_geometry.LineSegment_f64(
        nx, ny, nx * x1 + ny * y1, ny * x1 - nx * y1, ny * x2 - nx * y2
    )
    mean, deviation = le_geometry.line_profile_f64(
        np.ascontiguousarray(image), segment, np.array(offsets, dtype=np.float64)
    )
    return mean, deviation


class TestProfile:
    """The profile across a detected line is sampled."""

    @pytest.mark.parametrize(
        "name", [name for name in DETECTORS if name not in RINGING]
    )
    def test_the_sides_of_a_step_edge_are_its_gray_values(self, name: str) -> None:
        session = loaded(read_by(name, step_image()), name)
        lines = session.detect()
        longest = int(np.hypot(*(lines[:, 2:4] - lines[:, :2]).T).argmax())
        mean, deviation = session.profile(longest, [-4.0, 4.0])
        # a positive offset goes with the line's normal
        right = lines[longest, 4] > 0
        np.testing.assert_allclose(mean, [40, 210] if right else [210, 40])
        np.testing.assert_allclose(deviation, [0, 0], atol=1e-9)
        assert mean.dtype == deviation.dtype == np.float64

    def test_the_prepared_image_is_sampled(self) -> None:
        session = loaded(step_image())
        session.set_preprocessing(blur=2.0)
        line = session.detect()[0]
        offsets = [-2.0, 0.0, 2.0]
        mean, deviation = session.profile(0, offsets)
        expected = direct_profile(session.prepared_image, line, offsets)
        np.testing.assert_array_equal(mean, expected[0])
        np.testing.assert_array_equal(deviation, expected[1])
        assert 40 < mean[1] < 210

    @pytest.mark.parametrize("name", DETECTORS)
    def test_every_layer_is_sampled(self, name: str) -> None:
        session = loaded(read_by(name, square_image()), name)
        lines = session.detect()
        last = len(lines) - 1
        offsets = [-1.5, 0.0, 3.0]
        for layer in LAYERS[name]:
            mean, deviation = session.profile(np.int64(last), offsets, layer=layer)
            raw = layer_of(name, session.prepared_image, layer)
            expected = direct_profile(raw, lines[last], offsets)
            np.testing.assert_array_equal(mean, expected[0])
            np.testing.assert_array_equal(deviation, expected[1])

    @pytest.mark.parametrize("layer", [None, "mag"])
    def test_a_move_is_sampled_without_keeping_it(self, layer: str | None) -> None:
        session = detected(step_image())
        before = session.lines
        offsets = [-2.0, 0.0, 2.0]
        move = {"shift": 1.0, "rotate": 2.0, "start": 3.0}
        mean, deviation = session.profile(0, offsets, layer=layer, move=move)
        np.testing.assert_array_equal(session.lines, before)
        assert not np.array_equal(mean, session.profile(0, offsets, layer=layer)[0])
        session.move_line(0, **move)
        kept = session.profile(0, offsets, layer=layer)
        np.testing.assert_array_equal(mean, kept[0])
        np.testing.assert_array_equal(deviation, kept[1])

    @pytest.mark.parametrize(
        ("move", "message"),
        [
            ([1.0], "move"),
            ({"sift": 1.0}, "sift"),
            ({"shift": float("nan")}, "shift"),
            ({"end": -1000.0}, "length"),
        ],
    )
    def test_a_faulty_move_is_not_sampled(self, move: Any, message: str) -> None:
        with pytest.raises(AnalyzerError, match=message):
            detected(step_image()).profile(0, [0.0], move=move)

    def test_the_sampled_side_stays_when_the_points_are_swapped(self) -> None:
        session = detected(step_image())
        swapped = session.lines
        assert swapped is not None
        sides = session.profile(0, [-4.0, 4.0])[0]
        swapped[:, [0, 1, 2, 3]] = swapped[:, [2, 3, 0, 1]]
        session._commit(swapped, "Swap", None)
        np.testing.assert_allclose(session.profile(0, [-4.0, 4.0])[0], sides)

    @pytest.mark.parametrize(
        "offsets", [(0, 2), range(2), np.array([0, 2], dtype=np.int32), []]
    )
    def test_offsets_of_any_number_kind_are_taken(self, offsets: object) -> None:
        session = detected(step_image())
        mean, deviation = session.profile(0, offsets)  # type: ignore[arg-type]
        assert mean.shape == deviation.shape == (len(offsets),)  # type: ignore[arg-type]

    def test_an_offset_outside_the_image_has_no_value(self) -> None:
        mean, deviation = detected(step_image()).profile(0, [1000.0])
        assert np.isnan(mean).all() and np.isnan(deviation).all()

    @pytest.mark.parametrize("line", [-1, 10**6, 0.0, True, "0", None])
    def test_a_line_that_is_not_there_is_refused(self, line: object) -> None:
        session = detected(step_image())
        with pytest.raises(AnalyzerError, match="line"):
            session.profile(line, [0.0])  # type: ignore[arg-type]

    def test_the_index_after_the_last_line_is_refused(self) -> None:
        session = loaded(step_image())
        count = len(session.detect())
        with pytest.raises(AnalyzerError, match="line"):
            session.profile(count, [0.0])

    @pytest.mark.parametrize(
        "offsets",
        [
            1.0,
            None,
            "0",
            ["1"],
            [True],
            [[0.0, 1.0]],
            [0.0, [1.0]],
            [float("nan")],
            [float("inf")],
            [10**400],
        ],
    )
    def test_offsets_that_are_no_numbers_are_refused(self, offsets: object) -> None:
        session = detected(step_image())
        with pytest.raises(AnalyzerError, match="offsets"):
            session.profile(0, offsets)  # type: ignore[arg-type]

    def test_an_unknown_layer_is_refused(self) -> None:
        session = detected(step_image())
        with pytest.raises(AnalyzerError, match="layer"):
            session.profile(0, [0.0], layer="nothing")

    @pytest.mark.parametrize("layer", [None, "mag"])
    def test_no_profile_without_lines(self, layer: str | None) -> None:
        session = detected(step_image())
        session.set_preprocessing(blur=1.0)
        for without in (Session(), loaded(step_image()), session):
            with pytest.raises(AnalyzerError, match="detect"):
                without.profile(0, [0.0], layer=layer)


def beside_the_edge() -> Session:
    """Detect the step edge and set its first line one pixel beside it.

    The Sobel magnitude is at its largest in the columns 119 and 120.

    :return: The session.
    """
    session = detected(step_image())
    session.set_line(0, 118.0, 30.0, 118.0, 150.0)
    return session


class TestQualitySurface:
    """The quality of a line is sampled over shift and rotation."""

    def test_a_line_beside_an_edge_has_its_best_position_on_it(self) -> None:
        session = beside_the_edge()
        surface = session.quality_surface(0, shift=2.0)
        assert surface.values.shape == (41, 41)
        assert surface.values.dtype == np.float64
        best = session.moved_line(0, shift=surface.best_shift)
        assert 118.9 < best[0] < 120.1
        assert abs(surface.best_rotation) < 0.25
        assert surface.best_value > surface.value

    def test_the_middle_of_the_grid_is_the_line(self) -> None:
        surface = beside_the_edge().quality_surface(0, samples=5)
        assert surface.values[2, 2] == surface.value

    def test_the_grid_has_the_shifts_and_rotations_of_a_move(self) -> None:
        session = beside_the_edge()
        grid = session.quality_surface(0, shift=2.0, rotation=3.0, samples=5)
        # rows are rotations and columns shifts, both from one end to the other
        for row, col in ((0, 0), (0, 4), (4, 1), (1, 3)):
            move = {"shift": col - 2.0, "rotate": (row - 2) * 1.5}
            moved = session.quality_surface(0, samples=3, move=move)
            assert grid.values[row, col] == pytest.approx(moved.value)

    def test_it_is_what_the_optimizer_of_the_library_gives(self) -> None:
        session = beside_the_edge()
        lines = session.lines
        assert lines is not None
        x1, y1, x2, y2, nx, ny = lines[0]
        ends = (ny * x1 - nx * y1, ny * x2 - nx * y2)
        segment = le_geometry.LineSegment_f64(
            nx, ny, nx * x1 + ny * y1, min(ends), max(ends)
        )
        gradient = le_imgproc.SobelGradient()
        gradient.process(session.prepared_image)
        optimizer = le_algorithm.PrecisionOptimize(
            {"search_range_d": 2.0, "search_range_r": 3.0, "interpolation": 3}
        )
        expected = optimizer.surface(np.asarray(gradient.magnitude()), segment, 7, 7)
        surface = session.quality_surface(
            0, shift=2.0, rotation=3.0, samples=7, interpolation="bicubic"
        )
        np.testing.assert_array_equal(surface.values, expected[0])
        given = (surface.value, surface.best_shift, surface.best_rotation)
        assert (*given, surface.best_value) == expected[1:]

    def test_the_best_position_is_where_the_tool_puts_the_line(self) -> None:
        session = beside_the_edge()
        best = session.quality_surface(0, shift=2.0, rotation=1.0)
        moved = session.moved_line(0, shift=best.best_shift, rotate=best.best_rotation)
        session.run_tool(
            "Optimize position", {"shift": 2.0, "selected_only": True}, selected=0
        )
        lines = session.lines
        assert lines is not None
        np.testing.assert_allclose(lines[0], moved, atol=1e-6)

    def test_it_reads_a_layer_on_request(self) -> None:
        session = beside_the_edge()
        sobel = session.quality_surface(0, shift=2.0, samples=5)
        layer = session.quality_surface(0, shift=2.0, samples=5, layer="mag")
        assert layer.values.shape == (5, 5)
        assert not np.array_equal(layer.values, sobel.values)
        with pytest.raises(AnalyzerError, match="no layer"):
            session.quality_surface(0, layer="none")

    @pytest.mark.parametrize(
        "values", [{"step": 5.0}, {"points": 7}, {"fast": True, "points": 7}]
    )
    def test_the_samples_along_the_line_can_be_chosen(
        self, values: dict[str, Any]
    ) -> None:
        session = beside_the_edge()
        surface = session.quality_surface(0, shift=2.0, **values)
        best = session.moved_line(0, shift=surface.best_shift)
        assert 118.9 < best[0] < 120.1

    def test_it_changes_no_line(self) -> None:
        session = beside_the_edge()
        before = (session.lines, session.steps)
        session.quality_surface(0, move={"shift": 1.0, "rotate": 5.0})
        np.testing.assert_array_equal(session.lines, before[0])
        assert session.steps == before[1]

    def test_a_move_is_sampled_without_keeping_it(self) -> None:
        session = beside_the_edge()
        move = {"shift": -1.0, "rotate": 2.0, "start": 3.0}
        moved = session.quality_surface(0, samples=5, move=move)
        session.move_line(0, **move)
        kept = session.quality_surface(0, samples=5)
        np.testing.assert_array_equal(moved.values, kept.values)
        assert moved.value == kept.value

    def test_the_gradient_is_kept_until_the_image_changes(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        made = []
        kind = le_imgproc.SobelGradient

        def counted() -> le_imgproc.SobelGradient:
            made.append(True)
            return kind()

        session = beside_the_edge()
        monkeypatch.setattr(le_imgproc, "SobelGradient", counted)
        sharp = session.quality_surface(0)
        session.quality_surface(0)
        session.detect()
        session.quality_surface(0)
        assert len(made) == 1
        session.set_preprocessing(blur=2.0)
        session.detect()
        blurred = session.quality_surface(0)
        assert len(made) == 2
        assert blurred.values.max() < sharp.values.max()
        session.load_image(square_image())
        session.detect()
        session.quality_surface(0)
        assert len(made) == 3

    @pytest.mark.parametrize(
        ("values", "message"),
        [
            ({"samples": 40}, "samples"),
            ({"step": 0.0}, "step"),
            ({"step": float("inf")}, "step"),
            ({"points": -1}, "points"),
            ({"points": 10_001}, "points"),
            ({"points": 2.5}, "points"),
            ({"fast": 1}, "fast"),
            ({"samples": 1}, "samples"),
            ({"samples": 103}, "samples"),
            ({"samples": 10**30 + 1}, "samples"),
            ({"samples": 41.0}, "samples"),
            ({"samples": True}, "samples"),
            ({"samples": None}, "samples"),
            ({"shift": 0}, "shift"),
            ({"shift": -1.0}, "shift"),
            ({"shift": 20.5}, "shift"),
            ({"shift": float("nan")}, "shift"),
            ({"shift": "1"}, "shift"),
            ({"rotation": 0.0}, "rotation"),
            ({"rotation": 46}, "rotation"),
            ({"rotation": None}, "rotation"),
            ({"interpolation": "linear"}, "interpolation"),
            ({"interpolation": 2}, "interpolation"),
            ({"move": {"up": 1.0}}, "up"),
            ({"move": {"end": -1000.0}}, "length"),
        ],
    )
    def test_a_grid_that_cannot_be_is_refused(
        self, values: dict[str, Any], message: str
    ) -> None:
        with pytest.raises(AnalyzerError, match=message):
            beside_the_edge().quality_surface(0, **values)

    def test_the_largest_grid_is_taken(self) -> None:
        surface = beside_the_edge().quality_surface(
            0, shift=20, rotation=45, samples=np.int64(101)
        )
        assert surface.values.shape == (101, 101)
        assert np.isfinite(surface.values).all()

    def test_a_grid_that_reads_too_much_is_refused(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = beside_the_edge()
        monkeypatch.setattr("lsfm_analyzer.session._MAX_SURFACE_READS", 1000)
        with pytest.raises(AnalyzerError, match="samples"):
            session.quality_surface(0, samples=101)

    def test_no_surface_without_a_line(self) -> None:
        for without in (Session(), loaded(step_image())):
            with pytest.raises(AnalyzerError, match="detect"):
                without.quality_surface(0)
        with pytest.raises(AnalyzerError, match="line"):
            beside_the_edge().quality_surface(10**6)


class TestGradientArrows:
    """Gradient arrows are computed from the prepared image."""

    def test_a_step_edge_has_arrows_to_the_brighter_side(self) -> None:
        arrows = loaded(step_image()).gradient_arrows()
        assert arrows.dtype == np.float32 and arrows.ndim == 2
        assert arrows.shape[0] >= 180 and arrows.shape[1] == 4
        x1, y1, x2, y2 = arrows.T
        np.testing.assert_array_equal(y1, y2)
        assert (x2 > x1).all()
        assert ((x1 >= 118) & (x2 <= 121)).all()

    def test_a_flat_image_has_none(self) -> None:
        flat = np.full((20, 30), 90, dtype=np.uint8)
        assert loaded(flat).gradient_arrows(threshold=0).shape == (0, 4)

    def test_they_are_those_of_the_library(self) -> None:
        image = noise_image((40, 60))
        gradient = le_imgproc.SobelGradient()
        gradient.process(image)
        planes = (gradient.gx(), gradient.gy(), gradient.magnitude())
        session = loaded(image)
        np.testing.assert_array_equal(
            session.gradient_arrows(),
            le_imgproc.gradient_arrows(*planes, 1, 10.0, True),
        )
        np.testing.assert_array_equal(
            session.gradient_arrows(cell=np.int64(5), threshold=200, scaled=False),
            le_imgproc.gradient_arrows(*planes, 5, 200.0, False),
        )

    def test_they_follow_the_prepared_image(self) -> None:
        session = loaded(step_image())
        sharp = session.gradient_arrows()
        session.set_preprocessing(blur=2.0)
        blurred = session.gradient_arrows()
        assert len(blurred) > len(sharp)
        session.load_image(np.full((20, 30), 90, dtype=np.uint8))
        assert len(session.gradient_arrows()) == 0

    def test_they_need_no_detection_and_change_nothing(self) -> None:
        session = beside_the_edge()
        before = (session.lines, session.steps)
        session.gradient_arrows(cell=100, threshold=0)
        np.testing.assert_array_equal(session.lines, before[0])
        assert session.steps == before[1]

    @pytest.mark.parametrize(
        ("values", "message"),
        [
            ({"cell": 0}, "cell"),
            ({"cell": 101}, "cell"),
            ({"cell": 10**30}, "cell"),
            ({"cell": 1.5}, "cell"),
            ({"cell": True}, "cell"),
            ({"cell": None}, "cell"),
            ({"threshold": -1}, "threshold"),
            ({"threshold": float("nan")}, "threshold"),
            ({"threshold": float("inf")}, "threshold"),
            ({"threshold": "10"}, "threshold"),
            ({"scaled": 1}, "scaled"),
            ({"scaled": "yes"}, "scaled"),
            ({"scaled": None}, "scaled"),
        ],
    )
    def test_a_faulty_value_is_refused(
        self, values: dict[str, Any], message: str
    ) -> None:
        with pytest.raises(AnalyzerError, match=message):
            loaded(step_image()).gradient_arrows(**values)

    def test_a_cell_that_gives_too_many_blocks_is_refused(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        # the step image has 180 x 240 pixels, 36 x 48 blocks of 5
        monkeypatch.setattr("lsfm_analyzer.session._MAX_ARROWS", 36 * 48)
        session = loaded(step_image())
        session.gradient_arrows(cell=5)
        with pytest.raises(AnalyzerError, match="larger cell"):
            session.gradient_arrows(cell=4)

    def test_no_arrows_without_an_image(self) -> None:
        with pytest.raises(AnalyzerError, match="no image"):
            Session().gradient_arrows()


class TestPhaseArrows:
    """Phase arrows are computed from a quadrature detector's layers."""

    DETECTOR = "LsdEL QFSt Odd"

    def detected(self) -> Session:
        session = loaded(step_image())
        session.set_detector(self.DETECTOR)
        session.detect()
        return session

    def test_the_quadrature_detectors_list_the_responses(self) -> None:
        names = [layer.name for layer in Session(self.DETECTOR).layers()]
        assert names == list(LAYERS[self.DETECTOR])
        assert {"even", "odd", "energy", "phase"} <= set(names)
        assert "phase" not in [layer.name for layer in Session("LsdCC").layers()]

    def test_they_are_those_of_the_library(self) -> None:
        session = self.detected()
        phase, energy, angle = (
            np.asarray(session._layer(name), dtype=np.float64)
            for name in ("phase", "energy", "dir")
        )
        np.testing.assert_array_equal(
            session.phase_arrows(cell=4),
            le_imgproc.angle_arrows(phase, energy, 4, 10.0, True),
        )
        np.testing.assert_array_equal(
            session.phase_arrows(cell=4, direction=True),
            le_imgproc.angle_arrows(phase + angle, energy, 4, 10.0, True),
        )

    def test_a_step_edge_has_the_phase_zero(self) -> None:
        # blocks of 16 pixels: the one from column 112 has the edge in its middle,
        # where the even responses of both sides cancel
        arrows = self.detected().phase_arrows(cell=16, threshold=1)
        x1, y1, x2, y2 = arrows.T
        edge = (x1 + x2) / 2 == 119.5
        assert edge.any()
        assert (x2[edge] > x1[edge]).all()
        assert np.abs(y2 - y1)[edge].max() < 0.01 * np.abs(x2 - x1)[edge].max()

    def test_they_need_a_detection(self) -> None:
        session = loaded(step_image())
        session.set_detector(self.DETECTOR)
        with pytest.raises(AnalyzerError, match="detect"):
            session.phase_arrows()

    def test_a_detector_without_a_phase_is_refused(self) -> None:
        session = loaded(step_image())
        session.detect()
        with pytest.raises(AnalyzerError, match="no layer 'phase'"):
            session.phase_arrows()

    @pytest.mark.parametrize(
        ("values", "message"),
        [
            ({"cell": 0}, "cell"),
            ({"threshold": -1}, "threshold"),
            ({"scaled": 1}, "scaled"),
            ({"direction": "yes"}, "direction"),
        ],
    )
    def test_a_faulty_value_is_refused(
        self, values: dict[str, Any], message: str
    ) -> None:
        with pytest.raises(AnalyzerError, match=message):
            self.detected().phase_arrows(**values)


def ramp_image() -> NDArray[np.uint8]:
    """Draw an image whose value is its row, 60 brighter right of column 120.

    :return: A gray image of 180 rows and 240 columns.
    """
    image = np.repeat(np.arange(180, dtype=np.uint8)[:, np.newaxis], 240, axis=1)
    image[:, 120:] += 60
    return image


class TestLineSamples:
    """A line is sampled at points."""

    def test_along_an_edge_the_values_are_those_of_its_side(self) -> None:
        session = detected(step_image())
        session.set_line(0, 125.0, 30.0, 125.0, 150.0)
        values = session.line_samples(0, [0.0, 7.5, 120.0], [0.0])
        assert values.dtype == np.float64
        np.testing.assert_array_equal(values, [[210.0, 210.0, 210.0]])

    def test_a_cross_section_has_both_sides(self) -> None:
        session = detected(step_image())
        session.set_line(0, 119.5, 30.0, 119.5, 150.0)
        values = session.line_samples(0, [60.0], [-5.0, 5.0])
        assert values.shape == (2, 1)
        # a positive offset goes with the line's normal
        lines = session.lines
        assert lines is not None
        expected = [40.0, 210.0] if lines[0, 4] > 0 else [210.0, 40.0]
        np.testing.assert_array_equal(values[:, 0], expected)

    @pytest.mark.parametrize("flipped", [False, True])
    def test_a_position_counts_from_the_first_end_point(self, flipped: bool) -> None:
        session = detected(ramp_image())
        # the line runs upwards and downwards: one of the two is against the
        # direction of the library's segment, whichever normal it has
        for first, second in ((120.0, 20.0), (20.0, 120.0)):
            session.set_line(0, 50.0, first, 50.0, second)
            if flipped:  # the other normal, the same order of the end points
                session.run_tool("Flip normals")
                session.run_tool("Flip direction")
            step = 10.0 if second > first else -10.0
            values = session.line_samples(0, [0.0, 10.0, 100.0], [0.0])
            np.testing.assert_allclose(values[0], [first, first + step, second])

    @pytest.mark.parametrize("layer", [None, "mag"])
    @pytest.mark.parametrize(
        "interpolation", ["nearest", "nearest_round", "bilinear", "bicubic"]
    )
    def test_they_are_those_of_the_library(
        self, layer: str | None, interpolation: str
    ) -> None:
        session = detected(square_image())
        session.set_line(0, 30.3, 28.0, 80.0, 33.7)
        lines = session.lines
        assert lines is not None
        x1, y1, x2, y2, nx, ny = lines[0]
        ends = (ny * x1 - nx * y1, ny * x2 - nx * y2)
        segment = le_geometry.LineSegment_f64(
            nx, ny, nx * x1 + ny * y1, min(ends), max(ends)
        )
        positions = np.array([0.0, 3.25, 40.0])
        along = positions if ends[0] < ends[1] else abs(ends[1] - ends[0]) - positions
        offsets = [-2.0, 0.25]
        image = (
            session.prepared_image
            if layer is None
            else layer_of("LsdCC", session.prepared_image, layer)
        )
        expected = le_geometry.line_samples_f64(
            np.ascontiguousarray(image),
            segment,
            along,
            np.array(offsets),
            interpolation,
        )
        values = session.line_samples(
            0, positions, offsets, layer=layer, interpolation=interpolation
        )
        np.testing.assert_allclose(values, expected)

    def test_beyond_the_border_there_is_no_value(self) -> None:
        values = detected(step_image()).line_samples(0, [0.0, 1e300], [0.0, -1000.0])
        assert np.isfinite(values[0, 0])
        assert np.isnan(values[0, 1]) and np.isnan(values[1]).all()

    def test_no_points_give_no_values(self) -> None:
        session = detected(step_image())
        assert session.line_samples(0, [], [0.0, 1.0]).shape == (2, 0)
        assert session.line_samples(0, [0.0, 1.0], []).shape == (0, 2)

    def test_a_move_is_sampled_without_keeping_it(self) -> None:
        session = detected(step_image())
        before = session.lines
        move = {"shift": 3.0, "rotate": 4.0, "start": 5.0}
        values = session.line_samples(0, [0.0, 50.0], [-2.0, 2.0], move=move)
        np.testing.assert_array_equal(session.lines, before)
        session.move_line(0, **move)
        kept = session.line_samples(0, [0.0, 50.0], [-2.0, 2.0])
        np.testing.assert_array_equal(values, kept)

    @pytest.mark.parametrize(
        ("positions", "offsets", "values", "message"),
        [
            (1.0, [0.0], {}, "positions"),
            (["1"], [0.0], {}, "positions"),
            ([float("nan")], [0.0], {}, "positions"),
            ([0.0], None, {}, "offsets"),
            ([0.0], [float("inf")], {}, "offsets"),
            ([0.0], [0.0], {"interpolation": "linear"}, "interpolation"),
            ([0.0], [0.0], {"interpolation": None}, "interpolation"),
            ([0.0], [0.0], {"layer": "nothing"}, "layer"),
            ([0.0], [0.0], {"move": {"up": 1.0}}, "up"),
            (np.zeros(10_001), np.zeros(1000), {}, "ten million"),
        ],
    )
    def test_a_faulty_request_is_refused(
        self,
        positions: Any,
        offsets: Any,
        values: dict[str, Any],
        message: str,
    ) -> None:
        with pytest.raises(AnalyzerError, match=message):
            detected(step_image()).line_samples(0, positions, offsets, **values)

    def test_no_samples_without_a_line(self) -> None:
        with pytest.raises(AnalyzerError, match="detect"):
            loaded(step_image()).line_samples(0, [0.0], [0.0])
        with pytest.raises(AnalyzerError, match="line"):
            detected(step_image()).line_samples(10**6, [0.0], [0.0])


class TestProfileSampling:
    """The profile takes a sample distance and an interpolation."""

    def test_the_default_is_a_sample_every_pixel_and_bilinear(self) -> None:
        session = detected(noise_image((60, 80)))
        offsets = [-1.5, 0.0, 2.0]
        for given, default in zip(
            session.profile(0, offsets, step=1, interpolation="bilinear"),
            session.profile(0, offsets),
        ):
            np.testing.assert_array_equal(given, default)

    def test_they_are_those_of_the_library(self) -> None:
        session = detected(noise_image((60, 80)))
        session.set_line(0, 10.0, 12.0, 60.0, 31.0)
        lines = session.lines
        assert lines is not None
        x1, y1, x2, y2, nx, ny = lines[0]
        ends = (ny * x1 - nx * y1, ny * x2 - nx * y2)
        segment = le_geometry.LineSegment_f64(
            nx, ny, nx * x1 + ny * y1, min(ends), max(ends)
        )
        offsets = [-1.5, 0.0, 2.0]
        expected = le_geometry.line_profile_f64(
            session.prepared_image, segment, np.array(offsets), 0.25, "bicubic"
        )
        given = session.profile(0, offsets, step=0.25, interpolation="bicubic")
        np.testing.assert_array_equal(given[0], expected[0])
        np.testing.assert_array_equal(given[1], expected[1])
        assert not np.array_equal(given[0], session.profile(0, offsets)[0])

    @pytest.mark.parametrize(
        ("values", "message"),
        [
            ({"step": 0}, "step"),
            ({"step": -1.0}, "step"),
            ({"step": float("nan")}, "step"),
            ({"step": "1"}, "step"),
            ({"step": None}, "step"),
            ({"step": 1e-9}, "step"),
            ({"step": 5e-324}, "step"),
            ({"interpolation": "cubic"}, "interpolation"),
        ],
    )
    def test_a_faulty_sampling_is_refused(
        self, values: dict[str, Any], message: str
    ) -> None:
        with pytest.raises(AnalyzerError, match=message):
            detected(step_image()).profile(0, [0.0], **values)

    def test_too_many_samples_over_all_offsets_are_refused(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = detected(step_image())
        session.set_line(0, 100.0, 40.0, 100.0, 139.0)
        monkeypatch.setattr("lsfm_analyzer.session._MAX_PROFILE_SAMPLES", 1000)
        session.profile(0, np.zeros(10))
        with pytest.raises(AnalyzerError, match="samples"):
            session.profile(0, np.zeros(11))
        with pytest.raises(AnalyzerError, match="samples"):
            session.profile(0, np.zeros(6), step=0.5)


#: Ground truth of two images, in the application's CSV format.
TWO_IMAGES = (
    b"image_name,x1,y1,x2,y2\r\na.png,0,0,10,0\r\nb.png,0,5,10,5\r\nb.png,0,9,10,9\r\n"
)


class TestGroundTruth:
    """A session holds ground truth for its image."""

    def test_a_new_session_has_none(self) -> None:
        session = Session()
        assert session.ground_truth_images == []
        assert session.ground_truth is None

    @pytest.mark.parametrize(
        "given", [bytes, bytearray, memoryview, bytes.decode], ids=repr
    )
    def test_one_image_is_chosen_by_itself(self, given: Callable[[bytes], Any]) -> None:
        session = Session()
        session.load_ground_truth(given(b"0,0,10,0\n1,2,3,4\n"))
        assert session.ground_truth_images == [""]
        truth = session.ground_truth
        assert truth is not None and truth.dtype == np.float64
        # the library keeps a segment in normal form, which rounds its ends
        np.testing.assert_allclose(truth, [[0, 0, 10, 0], [1, 2, 3, 4]], atol=1e-12)

    def test_several_images_wait_for_a_name(self) -> None:
        session = Session()
        session.load_ground_truth(TWO_IMAGES)
        assert session.ground_truth_images == ["a.png", "b.png"]
        unchosen = session.ground_truth
        assert unchosen is None
        session.select_ground_truth("b.png")
        truth = session.ground_truth
        assert truth is not None
        np.testing.assert_allclose(truth, [[0, 5, 10, 5], [0, 9, 10, 9]], atol=1e-12)

    @pytest.mark.parametrize("name", ["c.png", "", None, 0, ["a.png"]])
    def test_an_unknown_name_keeps_the_choice(self, name: Any) -> None:
        session = Session()
        session.load_ground_truth(TWO_IMAGES)
        session.select_ground_truth("a.png")
        with pytest.raises(AnalyzerError, match="image"):
            session.select_ground_truth(name)
        truth = session.ground_truth
        assert truth is not None and len(truth) == 1

    def test_without_ground_truth_nothing_is_chosen(self) -> None:
        with pytest.raises(AnalyzerError, match="no ground truth"):
            Session().select_ground_truth("a.png")

    def test_it_hands_out_copies(self) -> None:
        session = Session()
        session.load_ground_truth(b"0,0,10,0\n")
        session.ground_truth[0, 0] = 7  # type: ignore[index]
        session.ground_truth_images.append("x")
        assert session.ground_truth is not None
        assert session.ground_truth[0, 0] == pytest.approx(0)
        assert session.ground_truth_images == [""]

    def test_it_stays_when_the_image_changes(self) -> None:
        session = loaded(square_image())
        session.load_ground_truth(b"0,0,10,0\n")
        before = session.ground_truth
        session.load_image(step_image())
        session.set_preprocessing(scale=0.5)
        np.testing.assert_array_equal(session.ground_truth, before)

    def test_clearing_forgets_it(self) -> None:
        session = Session()
        session.load_ground_truth(b"0,0,10,0\n")
        session.clear_ground_truth()
        assert session.ground_truth is None
        assert session.ground_truth_images == []
        session.clear_ground_truth()

    @pytest.mark.parametrize(
        ("faulty", "message"),
        [
            (b"0,0,10,0\n0,0,nan,0\n", "line 2"),
            (b"", "no ground truth line"),
            (b"image_name,x1,y1,x2,y2\n", "no ground truth line"),
            (b"/etc/passwd", "line 1"),
            ("0,0,1,0\n\udcff", "UTF-8"),
            (Path("truth.csv"), "bytes or str"),
            (None, "bytes or str"),
            (7, "bytes or str"),
        ],
    )
    def test_a_refused_file_keeps_the_one_before(
        self, faulty: Any, message: str
    ) -> None:
        session = Session()
        session.load_ground_truth(TWO_IMAGES)
        session.select_ground_truth("b.png")
        with pytest.raises(AnalyzerError, match=message):
            session.load_ground_truth(faulty)
        assert session.ground_truth_images == ["a.png", "b.png"]
        truth = session.ground_truth
        assert truth is not None and len(truth) == 2

    @pytest.mark.parametrize(
        "normalized", [{}, le_algorithm.NormalizedGroundTruth()], ids=["map", "object"]
    )
    def test_normalized_coordinates_use_the_prepared_images_rows(
        self, normalized: Any
    ) -> None:
        session = loaded(square_image())  # 240 rows
        session.set_preprocessing(scale=0.5)  # 120 rows
        session.load_ground_truth(b"0.03125,0.03125,0.0625,0.03125\n", normalized)
        truth = session.ground_truth
        assert truth is not None
        np.testing.assert_allclose(
            truth, [[31.96875, 87.96875, 63.96875, 87.96875]], rtol=0, atol=1e-12
        )

    def test_the_options_of_normalized_coordinates_can_be_set(self) -> None:
        session = loaded(square_image())
        session.load_ground_truth(
            b"0.25,0.125,0.5,0.125\n",
            {"image_width": 800, "image_height": 400, "reduced_scale": 2, "offset": 0},
        )
        truth = session.ground_truth
        assert truth is not None
        np.testing.assert_allclose(truth, [[100, 215, 200, 215]], atol=1e-12)

    @pytest.mark.parametrize(
        ("normalized", "message"),
        [
            ({"width": 1}, "width"),
            ({"reduced_scale": 0}, "above 0"),
            ({"image_width": -1}, "above 0"),
            ({"offset": float("inf")}, "offset"),
            ({"image_height": "1"}, "image_height"),
            ({"image_height": True}, "image_height"),
            ({"image_height": 10**400}, "image_height"),
            (True, "normalized"),
            ([16384], "normalized"),
        ],
    )
    def test_faulty_options_are_refused(self, normalized: Any, message: str) -> None:
        session = loaded(square_image())
        with pytest.raises(AnalyzerError, match=message):
            session.load_ground_truth(b"0,0,1,0\n", normalized)
        assert session.ground_truth is None

    def test_normalized_coordinates_need_an_image(self) -> None:
        with pytest.raises(AnalyzerError, match="no image"):
            Session().load_ground_truth(b"0,0,1,0\n", {})


class Replace(Tool):
    """Put the given lines in place of the detected ones."""

    name = "Replace"
    rows: NDArray[np.float64] = np.zeros((0, 4))

    def run(self, view: ToolView) -> Lines:
        return Lines(self.rows)


def with_lines(rows: Any, truth: bytes | None = None) -> Session:
    """Open a session that holds the given lines.

    :param rows: The lines, x1, y1, x2, y2 each.
    :param truth: A ground truth file to load.
    :return: The session.
    """
    session = loaded(square_image())
    session.detect()
    tool = Replace()
    tool.rows = np.array(rows, dtype=np.float64).reshape(-1, 4)
    session.add_tool(tool)
    session.run_tool("Replace")
    if truth is not None:
        session.load_ground_truth(truth)
    return session


#: Two truth lines; of the lines below, the first lies 1 pixel beside the first.
TRUTH = b"10,10,110,10\n10,100,110,100\n"
NEAR_AND_FAR = [(10, 11, 110, 11), (10, 200, 110, 200)]


class TestEvaluate:
    """Detected lines are scored against ground truth."""

    def test_one_line_matches_and_one_does_not(self) -> None:
        result = with_lines(NEAR_AND_FAR, TRUTH).evaluate()
        assert (result.precision, result.recall, result.f1) == (0.5, 0.5, 0.5)
        assert result.sap == 0.5
        assert (
            result.true_positives,
            result.false_positives,
            result.false_negatives,
            result.truth_count,
        ) == (1, 1, 1, 2)
        assert result.line_truth.dtype == result.truth_line.dtype == np.int32
        assert result.line_truth.tolist() == [0, -1]
        assert result.truth_line.tolist() == [0, -1]

    def test_the_partners_are_by_index(self) -> None:
        lines = [(0, 200, 9, 200), (10, 100, 110, 100), (10, 10, 110, 10)]
        result = with_lines(lines, TRUTH).evaluate()
        assert result.line_truth.tolist() == [-1, 1, 0]
        assert result.truth_line.tolist() == [2, 1]

    def test_the_threshold_sets_what_matches(self) -> None:
        session = with_lines([(10, 17, 110, 17)], TRUTH)
        assert session.evaluate().true_positives == 0
        assert session.evaluate(threshold=7).true_positives == 1
        # sAP has thresholds of its own, 5, 10 and 15 pixels
        assert session.evaluate(threshold=50).sap == session.evaluate(0.5).sap
        assert session.evaluate().sap == pytest.approx((0 + 2 / 3 + 2 / 3) / 3)

    def test_the_scores_are_the_librarys(self) -> None:
        session = detected(square_image())
        session.load_ground_truth(b"30,30,210,30\n30,30,30,212\n0,0,9,9\n")
        lines, truth = session.lines, session.ground_truth
        assert lines is not None and truth is not None
        measure = le_algorithm.AccuracyMeasure_f64(3.0)
        expected = measure.evaluate_rows(lines, truth)
        result = session.evaluate(3.0)
        assert (result.precision, result.recall, result.f1) == (
            expected.precision,
            expected.recall,
            expected.f1,
        )
        assert result.sap == measure.structural_ap_rows(lines, truth)
        assert (result.line_truth >= 0).sum() == result.true_positives

    def test_no_lines_found_are_scored(self) -> None:
        result = with_lines([], TRUTH).evaluate()
        assert (result.precision, result.recall, result.true_positives) == (0, 0, 0)
        assert result.false_negatives == 2
        assert result.line_truth.tolist() == []
        assert result.truth_line.tolist() == [-1, -1]

    def test_it_says_that_ground_truth_is_missing(self) -> None:
        with pytest.raises(AnalyzerError, match="no ground truth is loaded"):
            detected(square_image()).evaluate()

    def test_it_says_that_no_image_is_chosen(self) -> None:
        session = detected(square_image())
        session.load_ground_truth(TWO_IMAGES)
        with pytest.raises(AnalyzerError, match="choose one of the 2 images"):
            session.evaluate()

    def test_it_says_that_there_is_no_detection(self) -> None:
        session = loaded(square_image())
        session.load_ground_truth(TRUTH)
        with pytest.raises(AnalyzerError, match="detect"):
            session.evaluate()

    @pytest.mark.parametrize(
        "threshold", [0.49, 50.1, 0, -1, float("nan"), float("inf"), "5", None, True]
    )
    def test_a_faulty_threshold_is_refused(self, threshold: Any) -> None:
        with pytest.raises(AnalyzerError, match="threshold"):
            with_lines(NEAR_AND_FAR, TRUTH).evaluate(threshold)

    def test_too_many_pairs_are_refused_before_the_library(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = with_lines(NEAR_AND_FAR, TRUTH)
        monkeypatch.setattr("lsfm_analyzer.session._MAX_PAIRS", 4)
        session.evaluate()
        monkeypatch.setattr("lsfm_analyzer.session._MAX_PAIRS", 3)
        monkeypatch.setattr(le_algorithm, "AccuracyMeasure_f64", None)
        with pytest.raises(AnalyzerError, match="2 truth lines and 2 lines"):
            session.evaluate()

    def test_the_bound_on_pairs(self) -> None:
        # 20,000 truth lines of one image, the most a file holds, and 1001 lines
        session = with_lines(np.tile([0.0, 0.0, 9.0, 0.0], (1001, 1)))
        session.load_ground_truth(b"0,0,9,0\n" * 20000)
        with pytest.raises(AnalyzerError, match="20000000"):
            session.evaluate()

    def test_a_line_that_cannot_be_measured_is_refused(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = with_lines(NEAR_AND_FAR, TRUTH)
        lines = session.lines
        assert lines is not None
        lines[0, 0] = np.nan
        monkeypatch.setattr(session, "_lines", lines)
        with pytest.raises(AnalyzerError, match="not finite"):
            session.evaluate()


class TestMatches:
    """The inspector's matches, and a chosen pair compared."""

    #: Beside the first truth line, across it, and nowhere near one.
    LINES = [(10, 11, 110, 11), (10, 9, 110, 11), (10, 200, 110, 200)]

    def test_they_come_as_two_arrays(self) -> None:
        result = with_lines(self.LINES, TRUTH).match_ground_truth()
        assert result.pairs.dtype == np.int32
        assert result.values.dtype == np.float64
        assert result.pairs.tolist() == [[0, 0], [0, 1]]
        np.testing.assert_allclose(result.values[0], [1, 0, 0, 1, 1], atol=1e-9)

    def test_they_are_the_librarys(self) -> None:
        session = detected(square_image())
        session.load_ground_truth(b"30,30,210,30\n30,30,30,210\n")
        lines, truth = session.lines, session.ground_truth
        assert lines is not None and truth is not None
        expected = le_algorithm.match_ground_truth(truth, lines, 3.0, 10.0, 2.0)
        result = session.match_ground_truth(distance=3, angle=10, error=2)
        assert len(result.pairs)
        np.testing.assert_array_equal(result.pairs, expected[0])
        np.testing.assert_array_equal(result.values, expected[1])

    def test_a_check_is_left_out(self) -> None:
        session = with_lines([(10, 13, 110, 13)], TRUTH)
        assert len(session.match_ground_truth().pairs) == 0
        # the angle alone passes the parallel truth line 87 pixels away too
        assert len(session.match_ground_truth(distance=None, error=None).pairs) == 2
        assert len(session.match_ground_truth(distance=4, error=None).pairs) == 1
        assert len(session.match_ground_truth(None, None, 3.5).pairs) == 1
        assert len(session.match_ground_truth(None, 0.0, None).pairs) == 2

    def test_the_widest_checks(self) -> None:
        session = with_lines(self.LINES, TRUTH)
        assert len(session.match_ground_truth(500_000, 180, 500_000).pairs) == 6

    @pytest.mark.parametrize(
        ("checks", "message"),
        [
            ({"distance": None, "angle": None, "error": None}, "at least one"),
            ({"distance": -1}, "distance"),
            ({"distance": 500_001}, "distance"),
            ({"distance": float("nan")}, "distance"),
            ({"distance": "1"}, "distance"),
            ({"angle": -0.1}, "angle"),
            ({"angle": 180.5}, "angle"),
            ({"angle": True}, "angle"),
            ({"error": -1}, "error"),
            ({"error": float("inf")}, "error"),
        ],
    )
    def test_faulty_checks_are_refused(
        self, checks: dict[str, Any], message: str
    ) -> None:
        with pytest.raises(AnalyzerError, match=message):
            with_lines(self.LINES, TRUTH).match_ground_truth(**checks)

    def test_too_many_pairs_are_refused_before_matching(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = with_lines(self.LINES, TRUTH)
        monkeypatch.setattr("lsfm_analyzer.session._MAX_PAIRS", 6)
        session.match_ground_truth()
        monkeypatch.setattr("lsfm_analyzer.session._MAX_PAIRS", 5)
        monkeypatch.setattr(le_algorithm, "match_ground_truth", None)
        with pytest.raises(AnalyzerError, match="2 truth lines and 3 lines"):
            session.match_ground_truth()

    def test_too_many_matches_are_refused(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = with_lines(self.LINES, TRUTH)
        monkeypatch.setattr("lsfm_analyzer.session._MAX_MATCHES", 2)
        assert len(session.match_ground_truth().pairs) == 2
        monkeypatch.setattr("lsfm_analyzer.session._MAX_MATCHES", 1)
        with pytest.raises(AnalyzerError, match="more than 1 matches"):
            session.match_ground_truth()

    def test_the_bound_on_matches(self) -> None:
        # 1000 truth lines and 1001 lines on one another
        session = with_lines(np.tile([0.0, 0.0, 9.0, 0.0], (1001, 1)))
        session.load_ground_truth(b"0,0,9,0\n" * 1000)
        with pytest.raises(AnalyzerError, match="more than 1000000 matches"):
            session.match_ground_truth()

    def test_nothing_to_match(self) -> None:
        with pytest.raises(AnalyzerError, match="no ground truth"):
            detected(square_image()).match_ground_truth()
        with pytest.raises(AnalyzerError, match="detect"):
            session = loaded(square_image())
            session.load_ground_truth(TRUTH)
            session.match_ground_truth()

    def test_any_pair_is_compared(self) -> None:
        session = with_lines(self.LINES, TRUTH)
        values = session.compare_to_truth(1, 0)
        assert values.dtype == np.float64 and values.shape == (5,)
        # 89 pixels above the second truth line, on the other side of its normal
        np.testing.assert_allclose(values, [89, 0, 0, -89, -89], atol=1e-9)

    def test_an_error_value_that_is_no_number(self) -> None:
        # a line that crosses the truth line at right angles, ending on one point
        session = with_lines([(60, 9, 60, 11)], TRUTH)
        values = session.compare_to_truth(0, 0)
        assert values[1] == pytest.approx(90)
        lines, truth = session.lines, session.ground_truth
        assert lines is not None and truth is not None
        np.testing.assert_array_equal(
            values, le_algorithm.compare_to_truth(truth[0], lines[0])
        )

    @pytest.mark.parametrize(
        ("truth", "line", "message"),
        [
            (2, 0, "truth line"),
            (-1, 0, "truth line"),
            (0.0, 0, "truth line"),
            (True, 0, "truth line"),
            (None, 0, "truth line"),
            (10**400, 0, "truth line"),
            (0, 3, "no line"),
            (0, -1, "no line"),
            (0, "0", "no line"),
        ],
    )
    def test_a_faulty_pair_is_refused(
        self, truth: Any, line: Any, message: str
    ) -> None:
        with pytest.raises(AnalyzerError, match=message):
            with_lines(self.LINES, TRUTH).compare_to_truth(truth, line)


def _raise(*_: object) -> None:
    raise RuntimeError("no")


class _Keep(Tool):
    """Drop the first line."""

    name = "Keep"

    def run(self, view: ToolView) -> Lines:
        return Lines(view.lines[1:])


class _ThreadedRead(Tool):
    """Read a layer on another thread."""

    name = "Read in a thread"
    read: ClassVar[list[tuple[int, ...]]] = []

    def run(self, view: ToolView) -> None:
        reader = threading.Thread(
            target=lambda: self.read.append(view.layer("mag").shape), daemon=True
        )
        reader.start()
        reader.join(10)


def heard(session: Session) -> list[Change]:
    """Collect what a session reports from now on."""
    changes: list[Change] = []
    session.subscribe(changes.append)
    return changes


class TestChanges:
    """A session says what each call has changed."""

    def test_each_changing_call_is_reported_once(self) -> None:
        session = Session()
        changes = heard(session)
        session.load_image(square_image())
        session.set_preprocessing(blur=1.0)
        session.set_detector("LsdEL")
        session.apply_preset("fast")
        session.detect()
        session.move_line(0, shift=1.0)
        session.undo()
        session.load_ground_truth("10,10,20,20\n")
        session.clear_ground_truth()
        session.add_tool(_Keep)
        session.run_tool("Keep")
        assert [sorted(change.parts) for change in changes] == [
            ["image"],
            ["settings"],
            ["settings"],
            ["settings"],
            ["detection"],
            ["lines"],
            ["lines"],
            ["truth"],
            ["truth"],
            ["tools"],
            ["lines"],
        ]
        revisions = [change.revision for change in changes]
        assert revisions == sorted(set(revisions))
        assert revisions[-1] == session.revision

    def test_the_selection_is_kept_while_the_lines_are_the_same_ones(self) -> None:
        session = detected(square_image())
        changes = heard(session)
        session.move_line(0, shift=1.0)
        session.load_ground_truth("10,10,20,20\n")
        session.detect()  # the step is dropped, and with it the moved line
        session.detect()  # the same lines, and nothing to drop
        session.set_preprocessing(blur=2.0)
        assert [change.keeps_selection for change in changes] == [
            True,
            True,
            False,
            False,
        ]

    def test_a_call_that_changes_nothing_reports_nothing(self) -> None:
        session = detected(square_image())
        changes = heard(session)
        revision = session.revision
        session.set_detector("LsdCC")
        values = {p.name: p.value for p in session.parameters()}
        session.set_parameters({"edge_min_pixels": values["edge_min_pixels"]})
        session.set_preprocessing()
        session.detect()
        session.clear_ground_truth()
        _ = session.lines, session.image, session.layers()
        with pytest.raises(AnalyzerError):
            session.set_parameters({"nothing": 1})
        assert changes == []
        assert session.revision == revision

    def test_a_detection_that_fails_reports_the_lost_lines(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = detected(square_image())
        changes = heard(session)
        monkeypatch.setattr(
            type(session._instances["LsdCC"]), "detect", _raise, raising=False
        )
        with pytest.raises(AnalyzerError):
            session.detect()
        assert [sorted(change.parts) for change in changes] == [["detection"]]
        assert session.lines is None

    def test_a_listener_that_fails_is_logged_and_the_call_succeeds(
        self, caplog: pytest.LogCaptureFixture
    ) -> None:
        session = Session()
        session.subscribe(_raise)
        changes = heard(session)
        session.load_image(square_image())
        assert len(changes) == 1
        assert "a listener of the session failed" in caplog.text

    def test_a_subscription_ends(self) -> None:
        session = Session()
        changes: list[Change] = []
        unsubscribe = session.subscribe(changes.append)
        unsubscribe()
        unsubscribe()
        session.load_image(square_image())
        assert changes == []


class TestListeners:
    """What a listener does, and ends."""

    def test_a_listeners_own_change_is_marked(self) -> None:
        session = detected(square_image())
        changes: list[Change] = []

        def react(change: Change) -> None:
            changes.append(change)
            if not change.from_listener:
                session.move_line(0, shift=0.5)

        session.subscribe(react)
        session.move_line(0, shift=0.5)
        session.move_line(0, shift=0.5)
        assert [c.from_listener for c in changes] == [False, True, False, True]

    def test_ending_a_subscription_twice_keeps_the_other(self) -> None:
        session = detected(square_image())
        changes: list[Change] = []
        end = session.subscribe(changes.append)
        session.subscribe(changes.append)
        end()
        end()
        session.move_line(0, shift=0.5)
        assert len(changes) == 1


class TestThreads:
    """Calls of several threads run one after another."""

    def test_the_lock_holds_the_session_over_several_calls(self) -> None:
        session = detected(square_image())
        seen: list[int] = []
        other = threading.Thread(
            target=lambda: seen.append(len(session.detect())), daemon=True
        )
        with session.lock:
            session.set_parameters({"edge_min_pixels": 10000})
            other.start()
            other.join(0.2)
            assert other.is_alive()
            assert session.lines is None
        other.join(10)
        assert seen == [0]

    def test_every_public_member_takes_the_lock(self) -> None:
        unlocked = {"lock", "revision", "subscribe"}
        public = {
            name: member.fget if isinstance(member, property) else member
            for name, member in vars(Session).items()
            if not name.startswith("_") and name not in unlocked
        }
        assert "detect" in public
        assert [n for n, f in public.items() if not hasattr(f, "__wrapped__")] == []

    def test_a_tool_reads_a_layer_from_a_thread_of_its_own(self) -> None:
        session = detected(square_image(), "LsdEL")
        session.add_tool(_ThreadedRead)
        _ThreadedRead.read.clear()
        session.run_tool("Read in a thread")
        assert _ThreadedRead.read == [square_image().shape]


class TestExports:
    """The session writes the files the front ends save."""

    def test_the_csv_has_every_line_with_all_of_its_digits(self) -> None:
        session = detected(square_image())
        rows = session.csv().splitlines()
        assert rows[0] == "x1,y1,x2,y2,normal_x,normal_y"
        lines = session.lines
        assert lines is not None
        read = np.array([[float(v) for v in row.split(",")] for row in rows[1:]])
        np.testing.assert_array_equal(read, lines)

    def test_there_is_no_csv_without_lines(self) -> None:
        with pytest.raises(AnalyzerError, match="before a detect"):
            Session().csv()

    def test_the_latex_holds_both_sets_of_matches(self) -> None:
        session = detected(square_image())
        lines = session.lines
        assert lines is not None
        truth = "".join(f"a_b.png,{','.join(map(str, row[:4]))}\n" for row in lines)
        session.load_ground_truth(truth)
        before = session.match_ground_truth()
        np.testing.assert_array_equal(before.lines, lines[before.pairs[:, 1]])
        session.move_line(0, shift=0.5)
        text = session.latex(before, session.match_ground_truth())
        assert text.count("\\begin{table}") == 3
        assert "Previous Line Information: a\\_b.png" in text


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
