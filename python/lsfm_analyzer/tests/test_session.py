"""Tests of one analyzer session."""

from __future__ import annotations

import io
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from numpy.typing import NDArray
from PIL import Image

import le_imgproc
import le_lsd
from lsfm_analyzer import (
    DETECTORS,
    PRESETS,
    AnalyzerError,
    Preprocessing,
    Session,
)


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


def noise_image(shape: tuple[int, int]) -> NDArray[np.uint8]:
    return np.random.default_rng(1).integers(0, 256, shape).astype(np.uint8)


class TestImage:
    """An image is loaded and turned into gray values."""

    def test_color_file_becomes_gray(self) -> None:
        session = Session()
        session.load_image(encoded(color_image(), "PNG"))
        assert session.image.dtype == np.uint8
        np.testing.assert_array_equal(session.image, gray_of(color_image()))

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
        assert DETECTORS == (
            "LsdBurns",
            "LsdCC",
            "LsdCP",
            "LsdEL",
            "LsdEP",
            "LsdFBW",
            "LsdHoughP",
        )

    @pytest.mark.parametrize("name", DETECTORS)
    def test_every_detector_returns_its_lines(self, name: str) -> None:
        session = Session()
        session.set_detector(name)
        assert session.detector == name
        session.load_image(square_image())
        lines = session.detect()
        assert lines.ndim == 2
        assert lines.shape[1] == 6
        assert lines.shape[0] >= 4
        assert lines.dtype == np.float64
        # x1, y1, x2, y2 lie on the square, the normal has unit length
        assert (lines[:, :4] >= 25).all()
        assert (lines[:, :4] <= 215).all()
        np.testing.assert_allclose(np.hypot(lines[:, 4], lines[:, 5]), 1.0)

    @pytest.mark.parametrize("name", DETECTORS)
    def test_a_kept_array_is_not_changed(self, name: str) -> None:
        session = Session(name)
        session.load_image(square_image())
        lines = session.detect()
        kept = lines.copy()
        session.load_image(step_image())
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

    @pytest.mark.parametrize("shape", [(1, 1), (1, 64), (64, 1), (2, 64), (64, 2)])
    @pytest.mark.parametrize("name", DETECTORS)
    def test_a_too_small_image_is_refused(
        self, name: str, shape: tuple[int, int]
    ) -> None:
        # without the refusal some detectors crash or never return here
        session = Session(name)
        session.load_image(np.full(shape, 90, dtype=np.uint8))
        with pytest.raises(AnalyzerError, match="3 pixels"):
            session.detect()

    @pytest.mark.parametrize("shape", [(3, 3), (3, 64), (64, 3)])
    @pytest.mark.parametrize("name", DETECTORS)
    def test_the_smallest_image_is_answered(
        self, name: str, shape: tuple[int, int]
    ) -> None:
        session = Session(name)
        session.load_image(np.full(shape, 90, dtype=np.uint8))
        assert session.detect().shape == (0, 6)

    @pytest.mark.parametrize("shape", [(3, 3), (3, 64), (64, 3)])
    @pytest.mark.parametrize("name", DETECTORS)
    def test_the_smallest_textured_image_is_answered(
        self, name: str, shape: tuple[int, int]
    ) -> None:
        session = Session(name)
        session.load_image(noise_image(shape))
        assert session.detect().shape[1] == 6

    @pytest.mark.parametrize("name", DETECTORS)
    def test_a_too_wide_image_is_refused(self, name: str) -> None:
        session = Session(name)
        session.load_image(np.full((3, 32767), 90, dtype=np.uint8))
        with pytest.raises(AnalyzerError, match="32766 pixels wide"):
            session.detect()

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


def loaded(image: np.ndarray, detector: str = "LsdCC") -> Session:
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
NO_LINES = {
    name: ("edge_min_len", 1000.0) if name == "LsdHoughP" else ("edge_min_pixels", 1000)
    for name in DETECTORS
}


class TestParameters:
    """The parameters of the detector are listed and set."""

    @pytest.mark.parametrize("name", DETECTORS)
    def test_every_parameter_is_listed(self, name: str) -> None:
        detector = getattr(le_lsd, f"{name}_f64")()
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
        session = loaded(square_image(), name)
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


class TestPresets:
    """The fast, balanced and accurate presets are applied."""

    def test_offered_presets(self) -> None:
        assert PRESETS == ("fast", "balanced", "accurate")

    @pytest.mark.parametrize("preset", ["fast", "balanced", "accurate"])
    @pytest.mark.parametrize("name", DETECTORS)
    def test_every_named_parameter_gets_the_presets_value(
        self, name: str, preset: str
    ) -> None:
        session = Session(name)
        expected = values_of(session) | preset_values(name, preset)
        session.apply_preset(preset)
        assert values_of(session) == expected

    @pytest.mark.parametrize("name", DETECTORS)
    def test_the_next_detection_uses_the_preset(self, name: str) -> None:
        image = noise_image((120, 160))
        session = loaded(image, name)
        session.detect()
        session.apply_preset("accurate")
        assert session.lines is None
        detector = getattr(le_lsd, f"{name}_f64")()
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
        assert values_of(session)["edge_min_pixels"] == 28

    def test_the_caller_names_another_file(self, tmp_path: Path) -> None:
        path = preset_file(tmp_path, {"edge_min_pixels": 42, "nms_th_low": 1})
        session = Session(preset_file=path)
        session.apply_preset("fast")
        assert values_of(session)["edge_min_pixels"] == 42
        assert values_of(session)["nms_th_low"] == 1.0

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


class TestBounds:
    """Values that would crash or hang a detection."""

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
            ("LsdHoughP", "hough_theta", 1e-6),
            ("LsdHoughP", "hough_rho", 100.0),
            ("LsdCC", "edge_min_pixels", 1),
            ("LsdCC", "edge_min_pixels", 65536),
            ("LsdBurns", "edge_min_pixels", 65536),
            ("LsdFBW", "edge_min_pixels", 65536),
            ("LsdBurns", "edge_partitions", 100000000),
        ],
    )
    def test_a_value_that_would_crash_is_refused(
        self, detector: str, name: str, value: float
    ) -> None:
        session = Session(detector)
        before = session.parameters()
        with pytest.raises(AnalyzerError, match=name):
            session.set_parameters({name: value})
        assert session.parameters() == before

    def test_fbw_may_derive_its_size(self) -> None:
        Session("LsdFBW").set_parameters({"edge_min_pixels": 0})

    @pytest.mark.parametrize("preset", PRESETS)
    @pytest.mark.parametrize("name", DETECTORS)
    def test_every_preset_is_within_the_bounds(self, name: str, preset: str) -> None:
        Session(name).apply_preset(preset)

    def test_detections_at_the_bounds_return(self) -> None:
        # in a process of its own, because a failure ends the interpreter
        script = """
import itertools

import numpy as np

from lsfm_analyzer import DETECTORS, Session
from lsfm_analyzer.session import _BOUNDS, _LOWEST

images = [
    np.random.default_rng(1).integers(0, 256, shape).astype(np.uint8)
    for shape in [(3, 3), (7, 9), (240, 320)]
]
for name in DETECTORS:
    listed = {p.name: p.type for p in Session(name).parameters()}
    edges = []
    for parameter in sorted(set(listed) & set(_BOUNDS)):
        low, high = _BOUNDS[parameter]
        low = _LOWEST.get((name, parameter), low)
        # an open upper bound is taken large
        high = 1000.0 if high == float("inf") else high
        kind = int if listed[parameter] == "int" else float
        edges.append([(parameter, kind(low)), (parameter, kind(high))])
    for image in images:
        for values in itertools.product(*edges):
            session = Session(name)
            session.set_parameters(dict(values))
            session.load_image(image)
            session.detect()
"""
        path = os.pathsep.join(sys.path)
        run = subprocess.run(
            [sys.executable, "-c", script],
            env={**os.environ, "PYTHONPATH": path},
            capture_output=True,
            text=True,
            timeout=240,
            check=False,
        )
        assert run.returncode == 0, run.stderr[-2000:]


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
