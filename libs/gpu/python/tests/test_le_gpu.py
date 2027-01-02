"""Tests of the le_gpu module: the backend policy, the calibration and the operators."""

from __future__ import annotations

import json
import threading
from pathlib import Path

import le_edge
import le_geometry
import le_gpu
import le_imgproc
import le_lfd
import le_lsd
import numpy as np
import numpy.typing as npt
import pytest

PIXELS_1080P = 1920 * 1080
PIXELS_4K = 3840 * 2160


def test_cpu_mode_chooses_cpu() -> None:
    policy = le_gpu.BackendPolicy(mode="cpu")
    choice = le_gpu.choose_backend(
        policy, "gradient.sobel.3", PIXELS_4K, on_device=True, cuda_usable=True
    )
    assert choice.backend == "cpu"
    assert choice.reason


def test_defaults_match_the_library() -> None:
    policy = le_gpu.BackendPolicy()
    assert policy.mode == "auto"
    assert policy.min_pixels == le_gpu.DEFAULT_MIN_PIXELS == 76_800
    assert policy.device == 0


def test_auto_uses_the_threshold_with_a_usable_device() -> None:
    policy = le_gpu.BackendPolicy(mode="auto", min_pixels=4_000_000)
    below = le_gpu.choose_backend(
        policy, "gradient.sobel.3", PIXELS_1080P, cuda_usable=True
    )
    above = le_gpu.choose_backend(
        policy, "gradient.sobel.3", PIXELS_4K, cuda_usable=True
    )
    assert (below.backend, above.backend) == ("cpu", "cuda")
    on_device = le_gpu.choose_backend(
        policy, "gradient.sobel.3", 100, on_device=True, cuda_usable=True
    )
    assert on_device.backend == "cuda"


def test_auto_without_a_device_is_cpu() -> None:
    choice = le_gpu.choose_backend(
        le_gpu.BackendPolicy(min_pixels=0), "op", PIXELS_4K, cuda_usable=False
    )
    assert choice.backend == "cpu"


def test_a_cpu_build_never_offers_the_gpu_by_default() -> None:
    if le_gpu.cuda_device_count() > 0:
        pytest.skip("this machine has a CUDA device")
    assert not le_gpu.cuda_available()
    assert le_gpu.cuda_device(0) is None
    assert (
        le_gpu.choose_backend(le_gpu.BackendPolicy(mode="cuda"), "op", 100).backend
        == "cpu"
    )


def test_unknown_mode_raises_value_error() -> None:
    with pytest.raises(ValueError, match="gpu"):
        le_gpu.BackendPolicy(mode="gpu")


def test_environment_sets_the_fields(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("LSFM_BACKEND", "cpu")
    monkeypatch.setenv("LSFM_MIN_PIXELS", "500000")
    monkeypatch.setenv("LSFM_CUDA_DEVICE", "1")
    policy = le_gpu.BackendPolicy.from_environment()
    assert (policy.mode, policy.min_pixels, policy.device) == ("cpu", 500_000, 1)


def test_unset_environment_leaves_the_defaults(monkeypatch: pytest.MonkeyPatch) -> None:
    for name in ("LSFM_BACKEND", "LSFM_MIN_PIXELS", "LSFM_CUDA_DEVICE"):
        monkeypatch.delenv(name, raising=False)
    policy = le_gpu.BackendPolicy.from_environment()
    assert (policy.mode, policy.min_pixels, policy.device) == ("auto", 76_800, 0)


@pytest.mark.parametrize(
    ("name", "value"),
    [("LSFM_BACKEND", "cuada"), ("LSFM_MIN_PIXELS", "-3"), ("LSFM_CUDA_DEVICE", "one")],
)
def test_malformed_variable_raises_value_error(
    monkeypatch: pytest.MonkeyPatch, name: str, value: str
) -> None:
    monkeypatch.setenv(name, value)
    with pytest.raises(ValueError, match=name):
        le_gpu.BackendPolicy.from_environment()


def make_calibration() -> le_gpu.Calibration:
    calibration = le_gpu.Calibration(le_gpu.CudaDevice("Test GPU", 8, 6, 6 << 30, True))
    calibration.set_samples(
        "gradient.sobel.3",
        [
            le_gpu.CalibrationSample(500_000, 1.0, 2.0),
            le_gpu.CalibrationSample(1_000_000, 2.0, 1.0),
        ],
    )
    calibration.set_samples(
        "gradient.gauss.5", [le_gpu.CalibrationSample(500_000, 1.0, 2.0)]
    )
    return calibration


def test_a_calibration_overrides_min_pixels() -> None:
    calibration = make_calibration()
    policy = le_gpu.BackendPolicy(min_pixels=4_000_000)
    assert calibration.min_pixels("gradient.sobel.3") == 1_000_000
    calibrated = le_gpu.choose_backend(
        policy, "gradient.sobel.3", 1_500_000, cuda_usable=True, calibration=calibration
    )
    other = le_gpu.choose_backend(
        policy, "gradient.scharr", 1_500_000, cuda_usable=True, calibration=calibration
    )
    never = le_gpu.choose_backend(
        policy, "gradient.gauss.5", PIXELS_4K, cuda_usable=True, calibration=calibration
    )
    assert (calibrated.backend, other.backend, never.backend) == ("cuda", "cpu", "cpu")
    assert calibration.min_pixels("gradient.gauss.5") == le_gpu.NEVER_PIXELS
    assert calibration.min_pixels("unknown") is None


def test_the_crossover_is_the_start_of_the_last_gpu_win() -> None:
    samples = [
        le_gpu.CalibrationSample(150_000, 0.1, 0.4),
        le_gpu.CalibrationSample(1_000_000, 1.0, 0.9),
        le_gpu.CalibrationSample(2_073_600, 1.5, 2.0),
        le_gpu.CalibrationSample(8_294_400, 9.0, 4.0),
    ]
    assert le_gpu.find_crossover(samples) == 8_294_400
    with pytest.raises(ValueError, match="sample"):
        le_gpu.find_crossover([])


def test_a_calibration_round_trips_through_a_file(tmp_path: Path) -> None:
    calibration = make_calibration()
    path = tmp_path / "nested" / "calibration.json"
    calibration.save(str(path))
    read = le_gpu.Calibration.load(str(path))
    assert read == calibration
    assert sorted(read.operations) == ["gradient.gauss.5", "gradient.sobel.3"]
    assert read.matches(le_gpu.CudaDevice("Test GPU", 8, 6))
    assert not read.matches(le_gpu.CudaDevice("Other GPU", 8, 6))


def test_a_corrupt_calibration_file_raises_naming_it(tmp_path: Path) -> None:
    path = tmp_path / "corrupt.json"
    path.write_text("not a calibration")
    with pytest.raises(RuntimeError, match="corrupt.json"):
        le_gpu.Calibration.load(str(path))


def test_the_default_calibration_path_follows_the_variable(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("LSFM_CALIBRATION", "/data/cal.json")
    assert le_gpu.default_calibration_path() == "/data/cal.json"


def _image(rows: int = 40, cols: int = 52) -> "np.ndarray":
    rng = np.random.default_rng(3)
    return rng.integers(0, 256, size=(rows, cols), dtype=np.uint8)


def _sobel3_gx(img: "np.ndarray") -> "np.ndarray":
    """The 3x3 Sobel x derivative with a mirrored border, by sums of shifted copies."""
    padded = np.pad(img.astype(np.int32), 1, mode="reflect")
    rows, cols = img.shape
    smoothed = padded[0:rows, :] + 2 * padded[1 : rows + 1, :] + padded[2 : rows + 2, :]
    return (smoothed[:, 2 : cols + 2] - smoothed[:, 0:cols]).astype(np.int16)


def test_switched_gradient_cpu_mode() -> None:
    img = _image()
    gradient = le_gpu.SwitchedGradient("sobel", 3, le_gpu.BackendPolicy(mode="cpu"))
    gradient.process(img)
    assert gradient.backend == "cpu"
    assert gradient.operation == "gradient.sobel.3"
    assert gradient.reason
    assert gradient.gx.dtype == np.int16 and gradient.gx.shape == img.shape
    assert gradient.gy.dtype == np.int16
    assert gradient.magnitude.dtype == np.float32
    assert gradient.direction.dtype == np.float32

    np.testing.assert_array_equal(gradient.gx, _sobel3_gx(img))
    expected = np.sqrt(
        gradient.gx.astype(np.float32) ** 2 + gradient.gy.astype(np.float32) ** 2
    )
    np.testing.assert_allclose(gradient.magnitude, expected, rtol=1e-5)
    assert float(np.abs(gradient.direction).max()) <= np.pi + 1e-6


def test_switched_gradient_results_survive_the_next_image() -> None:
    gradient = le_gpu.SwitchedGradient("scharr", 3, le_gpu.BackendPolicy(mode="cpu"))
    first = _image()
    gradient.process(first)
    kept = gradient.gx
    saved = kept.copy()
    gradient.process(255 - first)
    np.testing.assert_array_equal(kept, saved)


def test_switched_gradient_rejects_bad_input() -> None:
    gradient = le_gpu.SwitchedGradient("gaussian", 7, le_gpu.BackendPolicy(mode="cpu"))
    with pytest.raises(ValueError):
        gradient.process(np.zeros((8, 8), dtype=np.float32))
    with pytest.raises(ValueError):
        le_gpu.SwitchedGradient("prewitt")


def _cpu() -> le_gpu.BackendPolicy:
    return le_gpu.BackendPolicy(mode="cpu")


_QUADRATURE_RESULTS = (
    "even",
    "odd_x",
    "odd_y",
    "odd",
    "direction",
    "energy",
    "phase",
)
_CONGRUENCY_RESULTS = (*_QUADRATURE_RESULTS, "phase_congruency")


def _step_image(rows: int = 64, cols: int = 80) -> "np.ndarray":
    """Dark on the left, bright from column cols / 2 on: one vertical edge inside."""
    img = np.full((rows, cols), 40, dtype=np.uint8)
    img[:, cols // 2 :] = 200
    return img


def _check_odd_derived_results(
    op: "le_gpu.SwitchedQuadratureLgf | le_gpu.SwitchedPhaseCongruency",
) -> None:
    """The magnitude, direction, energy and phase follow from even and odd."""
    even, odd_x, odd_y = op.even, op.odd_x, op.odd_y
    odd = np.hypot(odd_x, odd_y)
    scale = float(odd.max())
    np.testing.assert_allclose(op.odd, odd, atol=1e-4 * scale)
    np.testing.assert_allclose(op.energy, np.hypot(odd, even), atol=1e-4 * scale)
    strong = odd > 0.1 * scale
    for angle, expected in (
        (op.direction, np.arctan2(odd_y, odd_x)),
        (op.phase, np.arctan2(even, odd)),
    ):
        difference = np.angle(np.exp(1j * (angle - expected)))
        assert float(np.abs(difference[strong]).max()) < 1e-2


def test_switched_quadrature_cpu_mode() -> None:
    img = _image(45, 61)
    quadrature = le_gpu.SwitchedQuadratureLgf(policy=_cpu())
    quadrature.process(img)
    assert quadrature.backend == "cpu"
    assert quadrature.choice.backend == "cpu"
    assert quadrature.reason == quadrature.choice.reason != ""
    assert quadrature.operation == "frequency.quadrature_lgf.1"
    for name in _QUADRATURE_RESULTS:
        result = getattr(quadrature, name)
        assert result.dtype == np.float32 and result.shape == img.shape, name

    expected = le_imgproc.QuadratureLGF()
    expected.process(img)
    odd_x, odd_y = expected.odd_xy()
    np.testing.assert_array_equal(quadrature.even, expected.even())
    np.testing.assert_array_equal(quadrature.odd_x, odd_x)
    np.testing.assert_array_equal(quadrature.odd_y, odd_y)
    np.testing.assert_array_equal(quadrature.odd, expected.odd())
    np.testing.assert_array_equal(quadrature.direction, expected.direction())
    np.testing.assert_array_equal(quadrature.energy, expected.energy())
    np.testing.assert_array_equal(quadrature.phase, expected.phase())
    _check_odd_derived_results(quadrature)


def test_switched_quadrature_takes_its_parameters() -> None:
    img = _image()
    quadrature = le_gpu.SwitchedQuadratureLgf(
        wavelength=8.0, sigma_on_f=0.65, policy=_cpu()
    )
    quadrature.process(img)
    expected = le_imgproc.QuadratureLGF(8.0, 0.65)
    expected.process(img)
    np.testing.assert_array_equal(quadrature.even, expected.even())


@pytest.mark.parametrize("kind", ["pc_lgf", "pc_sqf"])
def test_switched_phase_congruency_cpu_mode(kind: str) -> None:
    img = _step_image()
    congruency = le_gpu.SwitchedPhaseCongruency(kind, policy=_cpu())
    congruency.process(img)
    assert congruency.backend == "cpu"
    assert congruency.choice.backend == "cpu"
    assert congruency.reason == congruency.choice.reason != ""
    assert congruency.operation == f"frequency.{kind}.4"
    for name in _CONGRUENCY_RESULTS:
        result = getattr(congruency, name)
        assert result.dtype == np.float32 and result.shape == img.shape, name

    _check_odd_derived_results(congruency)
    measure = congruency.phase_congruency
    assert float(measure.min()) >= 0.0 and float(measure.max()) <= 1.0
    # Away from the borders, where the transform wraps around, the peak is on the
    # step between columns 39 and 40; the flat areas stay well below it
    assert set(np.argmax(measure[:, 8:72], axis=1) + 8) <= {39, 40}
    peak = float(measure[:, 39:41].max())
    assert peak > 0.5
    assert float(measure[:, 16:24].max()) < 0.1
    assert float(measure[:, 56:64].max()) < 0.6 * peak
    # The odd response of a vertical edge points along x
    assert float(np.abs(congruency.odd_x[:, 39:41]).min()) > 3 * float(
        np.abs(congruency.odd_y[:, 39:41]).max()
    )


@pytest.mark.parametrize("kind", ["pc_lgf", "pc_sqf"])
def test_switched_phase_congruency_maps_each_keyword(kind: str) -> None:
    # Values a float holds exactly, each used once, so a swapped pair shows
    parameters = {
        "kind": kind,
        "scales": 3,
        "min_wavelength": 3.5,
        "wavelength_factor": 2.25,
        "sigma_on_f": 0.625,
        "scale": 1.25,
        "scale_factor": 2.5,
        "kernel_spacing": 1.75,
        "k": 2.75,
        "cut_off": 0.375,
        "gain": 9.5,
        "deviation_gain": 1.125,
        "noise_method": 4.5,
    }
    congruency = le_gpu.SwitchedPhaseCongruency(**parameters, policy=_cpu())
    assert congruency.parameters == parameters


def test_switched_quadrature_maps_each_keyword() -> None:
    quadrature = le_gpu.SwitchedQuadratureLgf(
        wavelength=8.5, sigma_on_f=0.625, policy=_cpu()
    )
    assert quadrature.parameters == {"wavelength": 8.5, "sigma_on_f": 0.625}


def test_switched_phase_congruency_takes_its_parameters() -> None:
    congruency = le_gpu.SwitchedPhaseCongruency(
        "pc_lgf", scales=2, noise_method=1e9, policy=_cpu()
    )
    assert congruency.operation == "frequency.pc_lgf.2"
    congruency.process(_step_image())
    # A noise threshold above every energy leaves no phase congruency
    assert float(congruency.phase_congruency.max()) == 0.0


@pytest.mark.parametrize("kind", ["pc_lgf", "pc_sqf"])
def test_switched_phase_congruency_takes_the_rayleigh_noise(kind: str) -> None:
    congruency = le_gpu.SwitchedPhaseCongruency(kind, noise_method=-2, policy=_cpu())
    assert congruency.parameters["noise_method"] == -2
    congruency.process(_step_image())
    rayleigh = congruency.phase_congruency
    assert np.isfinite(rayleigh).all()
    assert float(rayleigh.max()) > 0.0

    median = le_gpu.SwitchedPhaseCongruency(kind, policy=_cpu())
    median.process(_step_image())
    assert not np.array_equal(rayleigh, median.phase_congruency)


@pytest.mark.parametrize(
    ("kind", "results"),
    [
        ("quadrature", _QUADRATURE_RESULTS),
        ("pc_lgf", _CONGRUENCY_RESULTS),
        ("pc_sqf", _CONGRUENCY_RESULTS),
    ],
)
def test_switched_frequency_results_survive_the_next_image(
    kind: str, results: "tuple[str, ...]"
) -> None:
    op = (
        le_gpu.SwitchedQuadratureLgf(policy=_cpu())
        if kind == "quadrature"
        else le_gpu.SwitchedPhaseCongruency(kind, policy=_cpu())
    )
    first = _image()
    op.process(first)
    kept = {name: getattr(op, name) for name in results}
    saved = {name: array.copy() for name, array in kept.items()}
    op.process(255 - first)
    for name, array in kept.items():
        np.testing.assert_array_equal(array, saved[name], err_msg=name)


def test_switched_frequency_takes_any_array_layout() -> None:
    image = _image(90, 120)
    read_only = image.copy()
    read_only.flags.writeable = False
    quadrature = le_gpu.SwitchedQuadratureLgf(policy=_cpu())
    for view in (image[10:74, 20:100], image[:, ::2], image.T, read_only):
        quadrature.process(np.array(view, order="C"))
        expected = quadrature.even
        quadrature.process(view)
        assert expected.shape == view.shape
        np.testing.assert_array_equal(quadrature.even, expected)


@pytest.mark.parametrize(
    "image",
    [
        np.zeros((8, 8), dtype=np.float32),
        np.zeros((8, 8, 3), dtype=np.uint8),
        np.zeros((8, 8, 1), dtype=np.uint8),
        np.zeros(8, dtype=np.uint8),
        np.zeros((0, 0), dtype=np.uint8),
    ],
    ids=["float32", "color", "three-dimensional", "one-dimensional", "empty"],
)
def test_switched_frequency_rejects_bad_input(image: "np.ndarray") -> None:
    with pytest.raises(ValueError):
        le_gpu.SwitchedQuadratureLgf(policy=_cpu()).process(image)
    with pytest.raises(ValueError):
        le_gpu.SwitchedPhaseCongruency(policy=_cpu()).process(image)


@pytest.mark.parametrize(
    "arguments",
    [
        {"kind": "pc_lgsf"},
        {"noise_method": -3.0},
        {"noise_method": -0.5},
        {"scales": 0},
        {"scales": 17},
        {"min_wavelength": 0.0},
        {"wavelength_factor": 1.0},
        {"k": float("nan")},
        {"kind": "pc_sqf", "scale_factor": 1.0},
    ],
)
def test_switched_phase_congruency_rejects_bad_parameters(
    arguments: "dict[str, object]",
) -> None:
    with pytest.raises(ValueError):
        le_gpu.SwitchedPhaseCongruency(**arguments)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    "arguments", [{"wavelength": 0.0}, {"sigma_on_f": 1.0}, {"sigma_on_f": -1.0}]
)
def test_switched_quadrature_rejects_bad_parameters(
    arguments: "dict[str, float]",
) -> None:
    with pytest.raises(ValueError):
        le_gpu.SwitchedQuadratureLgf(**arguments)


def test_calibrate_frequency_needs_a_device() -> None:
    if le_gpu.cuda_available():
        pytest.skip("this machine has a CUDA device; calibrating would time it")
    calibration = make_calibration()
    with pytest.raises(RuntimeError):
        le_gpu.calibrate_frequency(calibration, [(64, 64)], repetitions=1)
    assert calibration == make_calibration()


def test_calibrate_gradient_needs_a_device() -> None:
    if le_gpu.cuda_available():
        pytest.skip("this machine has a CUDA device; calibrating would time it")
    with pytest.raises(RuntimeError):
        le_gpu.calibrate_gradient([(64, 64)], repetitions=1)


_EDGE_SOURCES = (
    (le_gpu.SwitchedEdgeSourceSobel, "edges.sobel.3"),
    (le_gpu.SwitchedEdgeSourceScharr, "edges.scharr.3"),
    (le_gpu.SwitchedEdgeSourceLaplace, "edges.sobel.3.laplace.3"),
)


def _square_image() -> "np.ndarray":
    img = np.full((80, 96), 30, dtype=np.uint8)
    img[20:60, 24:72] = 210
    return img


@pytest.mark.parametrize(("cls", "operation"), _EDGE_SOURCES)
def test_switched_edge_source_cpu_mode(cls: type, operation: str) -> None:
    img = _square_image()
    source = cls(policy=_cpu())
    assert isinstance(source, le_edge.EdgeSourceI)
    assert source.operation == operation
    source.process(img)
    assert source.backend == source.choice.backend == "cpu"
    assert source.reason == source.choice.reason != ""

    gx, gy = source.gx(), source.gy()
    assert gx.dtype == gy.dtype == np.int16
    if operation != "edges.scharr.3":
        np.testing.assert_array_equal(gx, _sobel3_gx(img))
    magnitude = source.magnitude()
    assert magnitude.dtype == np.int32
    np.testing.assert_array_equal(
        magnitude, gx.astype(np.int32) ** 2 + gy.astype(np.int32) ** 2
    )
    direction_map = source.direction_map()
    assert direction_map.dtype == np.int8 and direction_map.shape == img.shape
    seeds = np.asarray(source.seeds())
    assert len(seeds) > 100
    assert (direction_map.ravel()[seeds] >= 0).all()
    # Every edge pixel lies at the outline of the square
    rows, cols = np.nonzero(direction_map >= 0)
    near_row = np.minimum(np.abs(rows - 19.5), np.abs(rows - 59.5)) < 2
    near_col = np.minimum(np.abs(cols - 23.5), np.abs(cols - 71.5)) < 2
    assert (near_row | near_col).all()
    assert set(source.results()) >= {"gx", "gy", "mag", "dir"}


@pytest.mark.parametrize(
    "detector",
    [
        le_edge.EsdDrawing_i32,
        le_edge.EsdSimple_i32,
        le_edge.EsdLinking_i32,
        le_edge.EsdPattern_i32,
    ],
)
def test_switched_edge_source_feeds_a_segment_detector(detector: type) -> None:
    source = le_gpu.SwitchedEdgeSourceSobel(policy=_cpu())
    source.process(_square_image())
    esd = detector()
    esd.detect(source)
    points = esd.points()
    assert len(esd.segments()) > 0
    # EsdDrawing goes on through pixels the suppression dropped
    assert (source.magnitude().ravel()[points] > 0).all()
    if detector is not le_edge.EsdDrawing_i32:
        assert (source.direction_map().ravel()[points] >= 0).all()


def test_a_detector_of_float_magnitudes_refuses_a_switched_edge_source() -> None:
    source = le_gpu.SwitchedEdgeSourceSobel(policy=_cpu())
    source.process(_square_image())
    with pytest.raises(ValueError, match="CV_32SC1"):
        le_edge.EsdLinking().detect(source)


def test_switched_edge_source_takes_thresholds_options_and_a_policy() -> None:
    img = _image()
    every = le_gpu.SwitchedEdgeSourceSobel(low=0.0, high=0.0, policy=_cpu())
    strong = le_gpu.SwitchedEdgeSourceSobel(low=0.2, high=0.4, policy=_cpu())
    every.process(img)
    strong.process(img)
    assert len(every.seeds()) > len(strong.seeds()) > 0
    assert (every.direction_map() >= 0).sum() > (strong.direction_map() >= 0).sum()

    every.set_int("grad_kernel_size", 5)
    assert every.operation == "edges.sobel.5"
    assert every.policy.mode == "cpu"
    every.policy = le_gpu.BackendPolicy(mode="auto", min_pixels=123)
    assert (every.policy.mode, every.policy.min_pixels) == ("auto", 123)


def test_switched_edge_source_results_survive_the_next_image() -> None:
    source = le_gpu.SwitchedEdgeSourceLaplace(policy=_cpu())
    source.process(_square_image())
    names = ("gx", "gy", "magnitude", "direction", "direction_map", "hysteresis")
    kept = {name: getattr(source, name)() for name in names}
    kept.update({key: value.data for key, value in source.results().items()})
    assert "laplace" in kept
    saved = {name: array.copy() for name, array in kept.items()}
    source.process(_image(80, 96))
    for name, array in kept.items():
        np.testing.assert_array_equal(array, saved[name], err_msg=name)


def test_switched_edge_source_takes_any_array_layout() -> None:
    img = _image(60, 90)
    source = le_gpu.SwitchedEdgeSourceSobel(policy=_cpu())
    source.process(img[::2, ::3].copy())
    expected = source.magnitude()
    source.process(img[::2, ::3])
    np.testing.assert_array_equal(source.magnitude(), expected)
    for bad in (img.astype(np.float32), img[..., None], img[0]):
        with pytest.raises(ValueError, match="two-dimensional uint8"):
            source.process(bad)


@pytest.mark.parametrize(
    "cls", [le_gpu.SwitchedEdgeSourceSobel, le_gpu.SwitchedEdgeSourceLaplace]
)
def test_switched_edge_source_refuses_an_image_its_border_covers(cls: type) -> None:
    source = cls(policy=_cpu())
    source.set_int("nms_border", 3)
    for bad in (_image(6, 90), _image(90, 5), np.zeros((0, 0), np.uint8)):
        with pytest.raises(ValueError, match="nms_border is 3"):
            source.process(bad)
    source.process(_image(7, 90))
    assert source.direction_map().shape == (7, 90)


def test_calibrate_edges_needs_a_device() -> None:
    calibration = make_calibration()
    if le_gpu.cuda_available():
        with pytest.raises(ValueError, match="Test GPU"):
            le_gpu.calibrate_edges(calibration, [(64, 64)], repetitions=1)
    else:
        with pytest.raises(RuntimeError):
            le_gpu.calibrate_edges(calibration, [(64, 64)], repetitions=1)
    assert calibration == make_calibration()


def test_calibrate_edges_adds_its_timings_on_a_device() -> None:
    if not le_gpu.cuda_available():
        pytest.skip("no CUDA device")
    calibration = le_gpu.calibrate_gradient([(64, 64)], repetitions=1)
    before = set(calibration.operations)
    le_gpu.calibrate_edges(calibration, [(64, 64), (128, 64)], repetitions=1)
    added = {operation for _, operation in _EDGE_SOURCES}
    assert set(calibration.operations) == before | added
    operations = json.loads(calibration.to_json())["operations"]
    for operation in added:
        samples = operations[operation]["samples"]
        assert [sample["pixels"] for sample in samples] == [64 * 64, 128 * 64]
        assert all(sample["cpu_ms"] > 0 and sample["gpu_ms"] > 0 for sample in samples)


def _descriptors(rows: int, seed: int, cols: int = 72) -> "np.ndarray":
    return np.random.default_rng(seed).random((rows, cols), dtype=np.float32)


def _cpu_matcher(k: int = 1, radius: float = 0.0) -> le_gpu.SwitchedMatcher:
    return le_gpu.SwitchedMatcher(k, radius, le_gpu.BackendPolicy(mode="cpu"))


def _brute_force(
    queries: "np.ndarray",
    candidates: "np.ndarray",
    k: int,
    radius: float = 0.0,
    query_mask: "np.ndarray | None" = None,
    candidate_mask: "np.ndarray | None" = None,
) -> "tuple[np.ndarray, np.ndarray, np.ndarray]":
    """Per included query, the k nearest included candidates within the radius."""
    matches: list[tuple[int, int, float]] = []
    for q, query in enumerate(queries.astype(np.float64)):
        if query_mask is not None and not query_mask[q]:
            continue
        distances = np.sqrt(((candidates.astype(np.float64) - query) ** 2).sum(axis=1))
        order = [
            int(c)
            for c in np.argsort(distances, kind="stable")
            if candidate_mask is None or candidate_mask[c]
        ]
        for c in order[: k if k > 0 else None]:
            if radius <= 0.0 or distances[c] <= radius:
                matches.append((q, c, float(distances[c])))
    return (
        np.array([m[0] for m in matches], dtype=np.int32),
        np.array([m[1] for m in matches], dtype=np.int32),
        np.array([m[2] for m in matches], dtype=np.float32),
    )


def _assert_matches(
    result: "tuple[np.ndarray, np.ndarray, np.ndarray]",
    expected: "tuple[np.ndarray, np.ndarray, np.ndarray]",
) -> None:
    for array, dtype in zip(result, (np.int32, np.int32, np.float32)):
        assert array.dtype == dtype and array.ndim == 1
    np.testing.assert_array_equal(result[0], expected[0])
    np.testing.assert_array_equal(result[1], expected[1])
    np.testing.assert_allclose(result[2], expected[2], rtol=1e-6)


def test_switched_matcher_cpu_mode() -> None:
    queries, candidates = _descriptors(20, seed=5), _descriptors(31, seed=6)
    matcher = le_gpu.SwitchedMatcher(policy=le_gpu.BackendPolicy(mode="cpu"))
    result = matcher.match(queries, candidates)
    assert matcher.backend == "cpu"
    assert matcher.reason == "mode cpu"
    assert result[0].shape == (20,)
    _assert_matches(result, _brute_force(queries, candidates, k=1))


@pytest.mark.parametrize("k", [0, 3, 40])
def test_switched_matcher_keeps_k_neighbors(k: int) -> None:
    queries, candidates = _descriptors(20, seed=5), _descriptors(31, seed=6)
    result = _cpu_matcher(k=k).match(queries, candidates)
    _assert_matches(result, _brute_force(queries, candidates, k=k))


def test_switched_matcher_drops_matches_beyond_the_radius() -> None:
    queries, candidates = _descriptors(20, seed=5), _descriptors(31, seed=6)
    all_distances = np.sort(_brute_force(queries, candidates, k=4)[2])
    half = all_distances.size // 2
    radius = float(all_distances[half - 1] + all_distances[half]) / 2.0
    expected = _brute_force(queries, candidates, k=4, radius=radius)
    assert 0 < expected[0].size < all_distances.size
    _assert_matches(_cpu_matcher(4, radius).match(queries, candidates), expected)


@pytest.mark.parametrize("masked", ["queries", "candidates", "both"])
def test_switched_matcher_skips_masked_descriptors(masked: str) -> None:
    queries, candidates = _descriptors(20, seed=5), _descriptors(31, seed=6)
    query_mask = np.arange(20) % 3 != 0 if masked != "candidates" else None
    candidate_mask = (
        (np.arange(31) % 2).astype(np.uint8) if masked != "queries" else None
    )
    result = _cpu_matcher(k=2).match(queries, candidates, query_mask, candidate_mask)
    expected = _brute_force(
        queries, candidates, 2, query_mask=query_mask, candidate_mask=candidate_mask
    )
    _assert_matches(result, expected)


def test_switched_matcher_takes_a_list_as_a_mask() -> None:
    queries, candidates = _descriptors(3, seed=5), _descriptors(4, seed=6)
    result = _cpu_matcher().match(queries, candidates, query_mask=[0, 1, 0])
    np.testing.assert_array_equal(result[0], [1])


def test_switched_matcher_mask_includes_every_non_zero_entry() -> None:
    queries, candidates = _descriptors(4, seed=5), _descriptors(5, seed=6)
    for mask in (np.array([1.0, 0.0, 0.5, 0.0]), np.array([256, 0, -1, 0])):
        result = _cpu_matcher().match(queries, candidates, query_mask=mask)
        np.testing.assert_array_equal(result[0], [0, 2])


def test_switched_matcher_results_survive_the_next_match() -> None:
    queries, candidates = _descriptors(20, seed=5), _descriptors(31, seed=6)
    matcher = _cpu_matcher(k=2)
    kept = matcher.match(queries, candidates)
    saved = tuple(array.copy() for array in kept)
    matcher.match(_descriptors(50, seed=7), _descriptors(9, seed=8))
    for array, copy in zip(kept, saved):
        assert array.flags.owndata
        np.testing.assert_array_equal(array, copy)


@pytest.mark.parametrize(
    ("queries", "candidates"), [(0, 5), (5, 0), (0, 0)], ids=["q", "c", "both"]
)
def test_switched_matcher_without_a_pair_gives_empty_arrays(
    queries: int, candidates: int
) -> None:
    matcher = _cpu_matcher()
    result = matcher.match(
        _descriptors(queries, seed=5), _descriptors(candidates, seed=6)
    )
    _assert_matches(result, _brute_force(np.zeros((0, 72)), np.zeros((0, 72)), k=1))
    assert matcher.backend == "cpu"
    masked = matcher.match(
        _descriptors(queries, seed=5),
        _descriptors(candidates, seed=6),
        np.ones(queries, dtype=bool),
        np.ones(candidates, dtype=bool),
    )
    assert masked[0].shape == (0,)


def test_switched_matcher_without_a_match_gives_empty_arrays() -> None:
    queries, candidates = _descriptors(4, seed=5), _descriptors(5, seed=6)
    nothing = _brute_force(np.zeros((0, 72)), np.zeros((0, 72)), k=1)
    _assert_matches(_cpu_matcher(radius=1e-3).match(queries, candidates), nothing)
    _assert_matches(
        _cpu_matcher().match(queries, candidates, candidate_mask=[0] * 5), nothing
    )


def test_switched_matcher_rejects_bad_input() -> None:
    queries, candidates = _descriptors(4, seed=5), _descriptors(5, seed=6)
    matcher = _cpu_matcher()
    with pytest.raises(ValueError, match="CV_32FC1"):
        matcher.match(queries.astype(np.float64), candidates)
    with pytest.raises(ValueError):
        matcher.match(queries, candidates.astype(np.int64))
    with pytest.raises(ValueError, match="72"):
        matcher.match(queries, _descriptors(5, seed=6, cols=36))
    with pytest.raises(ValueError, match="two dimensions"):
        matcher.match(queries[0], candidates)
    with pytest.raises(ValueError, match="contiguous"):
        matcher.match(queries, candidates[:, ::2])
    with pytest.raises(ValueError, match="query mask"):
        matcher.match(queries, candidates, query_mask=[1, 1])
    with pytest.raises(ValueError, match="candidate mask"):
        matcher.match(queries, candidates, candidate_mask=[1] * 4)
    # An empty mask is a mask of the wrong length, not the absence of one.
    with pytest.raises(ValueError, match="query mask"):
        matcher.match(queries, candidates, query_mask=[])
    with pytest.raises(ValueError, match="candidate mask"):
        matcher.match(queries, candidates, candidate_mask=np.zeros(0, dtype=bool))
    with pytest.raises(ValueError, match="query mask"):
        matcher.match(queries, candidates, query_mask=np.ones((4, 1), dtype=bool))
    with pytest.raises(ValueError, match="k of at least 0"):
        le_gpu.SwitchedMatcher(k=-1)
    for radius in (-1.0, float("nan")):
        with pytest.raises(ValueError, match="radius"):
            le_gpu.SwitchedMatcher(radius=radius)


def test_the_matcher_operation_names_the_descriptor_size() -> None:
    assert le_gpu.matcher_operation(72) == "match.l2.72"


def _gradients(
    dtype: str = "int16", rows: int = 80, cols: int = 96
) -> "tuple[np.ndarray, np.ndarray]":
    rng = np.random.default_rng(9)
    dx, dy = rng.integers(-255, 256, size=(2, rows, cols)).astype(dtype)
    return dx.copy(), dy.copy()


def _lines() -> "list[le_geometry.LineSegment]":
    ends = [
        [10.0, 20.0, 60.0, 20.0],
        [80.5, 10.25, 12.75, 61.5],
        [-40.0, -10.0, 50.0, 30.0],  # leaves the image
        [40.0, 40.0, 40.5, 40.0],  # shorter than a pixel
    ]
    return [le_geometry.LineSegment.from_endpoints(*points) for points in ends]


def _assert_as_the_cpu(actual: np.ndarray, expected: np.ndarray) -> None:
    """Compare descriptors of le_gpu with those of the CPU class in le_lfd."""
    if getattr(le_gpu, "_fast_math"):
        # With fast-math the two modules order their sums differently.
        np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-5)
    else:
        np.testing.assert_array_equal(actual, expected)


@pytest.mark.parametrize("dtype", ["int16", "float32"])
@pytest.mark.parametrize(("bands", "band_width"), [(9, 7), (5, 3)])
def test_switched_lbd_cpu_mode(dtype: str, bands: int, band_width: int) -> None:
    dx, dy = _gradients(dtype)
    lbd = le_gpu.SwitchedLbd(bands, band_width, le_gpu.BackendPolicy(mode="cpu"))
    descriptors = lbd.describe(dx, dy, _lines())
    assert lbd.backend == "cpu"
    assert lbd.reason == "mode cpu"
    assert descriptors.dtype == np.float32
    assert descriptors.shape == (4, 8 * bands)
    creator = le_lfd.FdcLBD(
        dx.astype(np.float32), dy.astype(np.float32), bands, band_width
    )
    _assert_as_the_cpu(descriptors, creator.create_mat(_lines()))
    # The comparison is not one of zeros alone, which only the short line gives.
    np.testing.assert_array_equal(
        (descriptors == 0).all(axis=1), [False, False, False, True]
    )


def test_switched_lbd_defaults_and_operation() -> None:
    lbd = le_gpu.SwitchedLbd()
    assert lbd.operation == "lbd.9x7"
    assert le_gpu.SwitchedLbd(bands=5, band_width=3).operation == "lbd.5x3"
    dx, dy = _gradients()
    assert lbd.describe(dx, dy, []).shape == (0, 72)
    assert lbd.backend == "cpu"


def test_switched_lbd_results_survive_the_next_call() -> None:
    dx, dy = _gradients()
    lbd = le_gpu.SwitchedLbd(policy=le_gpu.BackendPolicy(mode="cpu"))
    kept = lbd.describe(dx, dy, _lines())
    saved = kept.copy()
    lbd.describe(dy, dx, _lines())
    np.testing.assert_array_equal(kept, saved)
    del lbd
    np.testing.assert_array_equal(kept, saved)


def test_switched_lbd_descriptors_can_be_matched() -> None:
    dx, dy = _gradients()
    lbd = le_gpu.SwitchedLbd(policy=le_gpu.BackendPolicy(mode="cpu"))
    descriptors = lbd.describe(dx, dy, _lines()[:3])
    queries, candidates, distances = _cpu_matcher().match(descriptors, descriptors)
    np.testing.assert_array_equal(queries, [0, 1, 2])
    np.testing.assert_array_equal(candidates, [0, 1, 2])
    np.testing.assert_array_equal(distances, [0.0, 0.0, 0.0])


def test_switched_lbd_rejects_bad_input() -> None:
    dx, dy = _gradients()
    lbd = le_gpu.SwitchedLbd(policy=le_gpu.BackendPolicy(mode="cpu"))
    with pytest.raises(ValueError, match="CV_16SC1"):
        lbd.describe(dx, dy.astype(np.float32), _lines())
    with pytest.raises(ValueError, match="CV_16SC1"):
        lbd.describe(dx.astype(np.uint8), dy.astype(np.uint8), _lines())
    with pytest.raises(ValueError, match="gradient images of 96x80 and 96x79"):
        lbd.describe(dx, dy[:79], _lines())
    far = le_geometry.LineSegment.from_endpoints(0.0, 0.0, 1e9, 0.0)
    with pytest.raises(ValueError, match="line 1 that reaches beyond"):
        lbd.describe(dx, dy, [_lines()[0], far])
    with pytest.raises(ValueError, match="bands"):
        le_gpu.SwitchedLbd(bands=0)
    with pytest.raises(ValueError, match="band width"):
        le_gpu.SwitchedLbd(band_width=101)


def _intensities(dtype: str) -> np.ndarray:
    image = np.random.default_rng(10).integers(0, 256, size=(80, 96))
    return image.astype("uint8" if dtype == "int16" else dtype).copy()


@pytest.mark.parametrize("dtype", ["int16", "float32"])
@pytest.mark.parametrize("spec", [(-1.0, 1.0, 1.0), (-2.5, 0.5, 0.75)])
def test_switched_lr_descriptor_cpu_mode(
    dtype: str, spec: "tuple[float, float, float]"
) -> None:
    gx, gy = _gradients(dtype)
    img = _intensities(dtype)
    lr = le_gpu.SwitchedLrDescriptor(*spec, le_gpu.BackendPolicy(mode="cpu"))
    descriptors = lr.describe(gx, gy, img, _lines())
    assert lr.backend == "cpu"
    assert lr.reason == "mode cpu"
    assert descriptors.dtype == np.float32
    assert descriptors.shape == (4, 40)
    data = {
        name: array.astype(np.float32)
        for name, array in (("gx", gx), ("gy", gy), ("img", img))
    }
    creator = le_lfd.FdcGenericLR(data, *spec)
    np.testing.assert_array_equal(descriptors, creator.create_mat(_lines()))
    # The comparison is not one of values that are all NaN.
    assert np.isfinite(descriptors[0]).all()


def test_switched_lr_descriptor_defaults_and_operation() -> None:
    lr = le_gpu.SwitchedLrDescriptor()
    assert lr.operation == "lr.grad_img"
    gx, gy = _gradients()
    img = _intensities("int16")
    assert lr.describe(gx, gy, img, []).shape == (0, 40)
    assert lr.backend == "cpu"
    assert "no position to sample" in lr.reason
    explicit = le_gpu.SwitchedLrDescriptor(pos=2.0, step_dir=1.0, lstep=1.0)
    np.testing.assert_array_equal(
        lr.describe(gx, gy, img, _lines()), explicit.describe(gx, gy, img, _lines())
    )


def test_switched_lr_descriptor_results_survive_the_next_call() -> None:
    gx, gy = _gradients()
    img = _intensities("int16")
    lr = le_gpu.SwitchedLrDescriptor(policy=le_gpu.BackendPolicy(mode="cpu"))
    kept = lr.describe(gx, gy, img, _lines())
    saved = kept.copy()
    lr.describe(gy, gx, img, _lines())
    np.testing.assert_array_equal(kept, saved)
    del lr
    np.testing.assert_array_equal(kept, saved)


def test_switched_lr_descriptor_rejects_bad_input() -> None:
    gx, gy = _gradients()
    img = _intensities("int16")
    lr = le_gpu.SwitchedLrDescriptor(policy=le_gpu.BackendPolicy(mode="cpu"))
    with pytest.raises(ValueError, match="CV_16SC1"):
        lr.describe(gx, gy, img.astype(np.float32), _lines())
    with pytest.raises(ValueError, match="an image of 96x79"):
        lr.describe(gx, gy, img[:79], _lines())
    far = le_geometry.LineSegment.from_endpoints(0.0, 0.0, 1e9, 0.0)
    with pytest.raises(ValueError, match="line 1 that reaches beyond"):
        lr.describe(gx, gy, img, [_lines()[0], far])
    with pytest.raises(ValueError, match="lstep above 0"):
        le_gpu.SwitchedLrDescriptor(lstep=0.0)
    with pytest.raises(ValueError, match="finite pos"):
        le_gpu.SwitchedLrDescriptor(pos=float("nan"))


def rectangle_image() -> np.ndarray:
    """Return a bright rectangle, 100 by 60 pixels, on dark ground."""
    image = np.full((120, 160), 20, np.uint8)
    image[30:90, 30:130] = 200
    return image


def test_lsd_chains_cpu_mode() -> None:
    detector = le_gpu.LsdChains(policy=le_gpu.BackendPolicy(mode="cpu"))
    assert isinstance(detector, le_lsd.LsdBase)
    detector.detect(rectangle_image())
    assert detector.backend == "cpu"
    assert detector.reason
    assert detector.operation == "lsd.chains"
    assert len(detector.lines()) == len(detector.line_segments()) == 4
    gx, gy = detector.image_data()
    assert gx.shape == gy.shape == (120, 160)
    assert gx.dtype == np.int16
    graph = detector.line_graph(le_lsd.LineGraphBuilder())
    assert len(graph.constraints()) == 4

    # One segment along each side, whichever way it runs, up to the corners.
    sides = {"left": 0, "right": 0, "top": 0, "bottom": 0}
    for x1, y1, x2, y2 in detector.end_points():
        if abs(x1 - x2) < 1:
            sides["left" if x1 < 80 else "right"] += 1
            assert abs(y1 - y2) > 50
        else:
            assert abs(y1 - y2) < 1
            sides["top" if y1 < 60 else "bottom"] += 1
            assert abs(x1 - x2) > 90
    assert set(sides.values()) == {1}


def test_lsd_chains_line_graph_on_the_device_is_that_of_the_cpu() -> None:
    if not le_gpu.cuda_available():
        pytest.skip("needs a CUDA device")
    image = rectangle_image()
    cpu = le_gpu.LsdChains(policy=le_gpu.BackendPolicy(mode="cpu"))
    device = le_gpu.LsdChains(policy=le_gpu.BackendPolicy(mode="cuda"))
    cpu.detect(image)
    device.detect(image)
    assert device.backend == "cuda", device.reason
    np.testing.assert_allclose(device.end_points(), cpu.end_points(), atol=1e-3)
    for actual, expected in zip(device.image_data(), cpu.image_data()):
        np.testing.assert_array_equal(actual, expected)
    builder = le_lsd.LineGraphBuilder()
    assert len(device.line_graph(builder).constraints()) == len(
        cpu.line_graph(builder).constraints()
    )


def test_lsd_chains_settings() -> None:
    policy = le_gpu.BackendPolicy(mode="cpu")
    detector = le_gpu.LsdChains(
        th_low=0.01, th_high=0.02, min_pix=80, err_dist=1.5, policy=policy
    )
    detector.detect(rectangle_image())
    assert len(detector.line_segments()) == 2  # the short sides have 60 pixels
    detector.set_value("edge_min_pixels", le_imgproc.Value(10))
    detector.detect(rectangle_image())
    assert len(detector.line_segments()) == 4
    with pytest.raises(ValueError, match="grad_kernel_size"):
        detector.set_value("grad_kernel_size", le_imgproc.Value(9))
    with pytest.raises(ValueError, match="nms_th_low"):
        le_gpu.LsdChains(th_low=0.0, policy=policy)
    with pytest.raises(ValueError, match="edge_max_gap"):
        le_gpu.LsdChains(max_gap=-1, policy=policy)
    with pytest.raises(ValueError, match="line_flags"):
        le_gpu.LsdChains(flags=1, policy=policy)


def dotted_edge_image() -> np.ndarray:
    """An edge along row 40, bright below, that a flat patch hides for a few pixels."""
    image = np.full((80, 160), 20, np.uint8)
    image[40:] = 200
    image[36:44, 78:81] = 110
    return image


def longest(segments: list[le_geometry.LineSegment]) -> float:
    return max(float(segment.length) for segment in segments)


def test_lsd_chains_gap_search_and_corner_rule() -> None:
    policy = le_gpu.BackendPolicy(mode="cpu")
    image = dotted_edge_image()
    detector = le_gpu.LsdChains(policy=policy)
    detector.detect(image)
    assert longest(detector.line_segments()) < 90
    detector.set_value("edge_max_gap", le_imgproc.Value(8))
    detector.detect(image)
    assert longest(detector.line_segments()) > 150

    # The corner rule is LsdCC's flag of the same value.
    cornered = le_gpu.LsdChains(max_gap=8, flags=2, policy=policy)
    assert cornered.get_value("line_flags").get_int() == 2
    stream = le_gpu.LineStream(max_gap=8, flags=2, policy=policy)
    cornered.detect(image)
    assert stream.push(image)
    lines = stream.pop()
    assert lines is not None
    assert [s.end_points() for s in lines.segments] == [
        s.end_points() for s in cornered.line_segments()
    ]


def test_lsd_chains_results_outlive_the_next_image() -> None:
    detector = le_gpu.LsdChains(policy=le_gpu.BackendPolicy(mode="cpu"))
    detector.detect(rectangle_image())
    segments = detector.line_segments()
    before = [(s.start_point(), s.end_point()) for s in segments]
    detector.detect(np.zeros((50, 50), np.uint8))
    assert detector.line_segments() == []
    assert [(s.start_point(), s.end_point()) for s in segments] == before


def test_lsd_chains_takes_any_layout_and_refuses_other_arrays() -> None:
    detector = le_gpu.LsdChains(policy=le_gpu.BackendPolicy(mode="cpu"))
    image = rectangle_image()
    detector.detect(image)
    expected = detector.end_points()
    padded = np.zeros((130, 170), np.uint8)
    padded[5:125, 5:165] = image
    read_only = image.copy()
    read_only.flags.writeable = False
    for same in (padded[5:125, 5:165], read_only, np.asfortranarray(image)):
        detector.detect(same)
        assert detector.end_points() == expected
    for other in (image.astype(np.float32), np.dstack([image] * 3), image[:, :, None]):
        detector.detect(image)
        assert detector.line_segments()
        with pytest.raises(ValueError, match="two-dimensional uint8"):
            detector.detect(other)
        assert detector.line_segments() == []
    with pytest.raises(ValueError, match="not empty"):
        detector.detect(np.zeros((0, 0), np.uint8))


def _random_lines(count: int, seed: int) -> "list[le_geometry.LineSegment]":
    """Return lines of 10 to 150 pixels inside an image of 640x480 pixels."""
    rng = np.random.default_rng(seed)
    lines: list[le_geometry.LineSegment] = []
    while len(lines) < count:
        start = rng.uniform([5.0, 5.0], [630.0, 470.0])
        angle, length = rng.uniform([0.0, 10.0], [2.0 * np.pi, 150.0])
        end = start + length * np.array([np.cos(angle), np.sin(angle)])
        if np.all((end > 5.0) & (end < [630.0, 470.0])):
            lines.append(le_geometry.LineSegment.from_endpoints(*start, *end))
    return lines


def _shifted(
    lines: "list[le_geometry.LineSegment]", x: float, y: float
) -> "list[le_geometry.LineSegment]":
    ends = [line.end_points() for line in lines]
    return [
        le_geometry.LineSegment.from_endpoints(
            points[0] + x, points[1] + y, points[2] + x, points[3] + y
        )
        for points in ends
    ]


def test_switched_stereo_line_filter_cpu_mode() -> None:
    left = _random_lines(150, 1)
    right = _shifted(left, -4.0, 0.0) + _random_lines(150, 2)
    spec = (64.0, 20.0, 0.5)
    stereo = le_gpu.SwitchedStereoLineFilter(
        480, *spec, le_gpu.BackendPolicy(mode="cpu")
    )
    pairs = stereo.candidates(left, right)
    assert stereo.backend == "cpu"
    assert stereo.reason == "mode cpu"
    assert pairs.dtype == np.int32
    assert pairs.shape[1] == 2
    rows = pairs.tolist()
    assert rows == sorted(rows)
    # Every moved line is found again.
    assert {(i, i) for i in range(150)} <= {(i, j) for i, j in rows}

    reference = le_lfd.StereoLineFilter(480, *spec)
    reference.train(left, right)
    assert not any(reference.filter(i, j) for i, j in rows)


def test_switched_motion_line_filter_takes_the_movement() -> None:
    previous = [le_geometry.LineSegment.from_endpoints(100.0, 100.0, 160.0, 130.0)]
    current = _shifted(previous, 300.0, 200.0)
    motion = le_gpu.SwitchedMotionLineFilter(
        640, 480, policy=le_gpu.BackendPolicy(mode="cpu")
    )
    assert motion.candidates(current, previous).shape == (0, 2)
    pairs = motion.candidates(current, previous, movement=(300.0, 200.0))
    assert pairs.tolist() == [[0, 0]]
    assert pairs.dtype == np.int32
    assert motion.backend == "cpu"
    assert motion.reason == "mode cpu"


def test_switched_motion_line_filter_takes_a_largest_distance() -> None:
    previous = [le_geometry.LineSegment.from_endpoints(100.0, 100.0, 160.0, 130.0)]
    current = _shifted(previous, 3.0, 4.0)
    policy = le_gpu.BackendPolicy(mode="cpu")
    for max_distance, count in ((6.0, 1), (4.0, 0), (0.0, 1)):
        motion = le_gpu.SwitchedMotionLineFilter(
            640, 480, max_distance=max_distance, policy=policy
        )
        assert len(motion.candidates(current, previous)) == count, max_distance


def test_switched_line_filter_operations_and_empty_lists() -> None:
    stereo = le_gpu.SwitchedStereoLineFilter(480)
    motion = le_gpu.SwitchedMotionLineFilter(640, 480)
    assert stereo.operation == "filter.stereo"
    assert motion.operation == "filter.motion"
    assert stereo.candidates([], _lines()).shape == (0, 2)
    assert motion.candidates(_lines(), []).shape == (0, 2)
    assert "no pair" in stereo.reason
    assert "no pair" in motion.reason


def test_switched_line_filters_reject_bad_input() -> None:
    with pytest.raises(ValueError, match="height"):
        le_gpu.SwitchedStereoLineFilter(0)
    with pytest.raises(ValueError, match="image size"):
        le_gpu.SwitchedMotionLineFilter(0, 480)
    far = le_geometry.LineSegment.from_endpoints(0.0, 0.0, 3.0e7, 0.0)
    stereo = le_gpu.SwitchedStereoLineFilter(480)
    with pytest.raises(ValueError, match="right image.* got line 1"):
        stereo.candidates(_lines(), [_lines()[0], far])
    motion = le_gpu.SwitchedMotionLineFilter(640, 480)
    with pytest.raises(ValueError, match="previous frame, moved.* got line 0"):
        motion.candidates(_lines(), _lines(), movement=(3.0e7, 0.0))


def test_switched_motion_line_filter_takes_lines_the_movement_puts_outside() -> None:
    motion = le_gpu.SwitchedMotionLineFilter(640, 480)
    assert len(motion.candidates(_lines(), _lines(), movement=(0.0, 0.0))) > 0
    outside = motion.candidates(_lines(), _lines(), movement=(2000.0, 0.0))
    assert outside.shape == (0, 2)


Images = tuple[npt.NDArray[np.int16], npt.NDArray[np.int16], npt.NDArray[np.uint8]]


def _two_images(disparity: int) -> tuple[Images, Images]:
    """The gradients and the image of two views, the second moved to the left."""
    rng = np.random.default_rng(3)
    gx = rng.integers(-1020, 1021, (480, 640 + disparity), dtype=np.int16)
    gy = rng.integers(-1020, 1021, gx.shape, dtype=np.int16)
    img = rng.integers(0, 256, gx.shape, dtype=np.uint8)
    first = (gx[:, :640].copy(), gy[:, :640].copy(), img[:, :640].copy())
    second = (
        gx[:, disparity:].copy(),
        gy[:, disparity:].copy(),
        img[:, disparity:].copy(),
    )
    return first, second


def test_switched_stereo_line_matcher_cpu_mode() -> None:
    left_images, right_images = _two_images(8)
    left = _random_lines(60, 1)
    right = _shifted(left, -8.0, 0.0)[::-1] + _random_lines(60, 2)
    policy = le_gpu.BackendPolicy(mode="cpu")
    stereo = le_gpu.SwitchedStereoLineMatcher(480, policy=policy)
    pairs, distances = stereo.match(left_images, left, right_images, right)
    assert stereo.backend == "cpu"
    assert stereo.reason == "mode cpu"
    assert stereo.operation == "match.stereo"
    assert pairs.dtype == np.int32
    assert distances.dtype == np.float32
    assert distances.shape == (len(pairs),)
    moved = [(i, j) for i, j in pairs.tolist() if i + j == 59]
    assert len(moved) >= 50

    lr = le_gpu.SwitchedLrDescriptor(policy=policy)
    again, same = stereo.match_descriptors(
        lr.describe(*left_images, left), left, lr.describe(*right_images, right), right
    )
    np.testing.assert_array_equal(again, pairs)
    np.testing.assert_array_equal(same, distances)

    limit = float(np.median(distances)) + 1.0
    limited = le_gpu.SwitchedStereoLineMatcher(480, max_distance=limit, policy=policy)
    near, _ = limited.match(left_images, left, right_images, right)
    np.testing.assert_array_equal(near, pairs[distances <= limit])


def test_switched_motion_line_matcher_takes_the_movement() -> None:
    current_images, previous_images = _two_images(8)
    current = _random_lines(60, 1)
    previous = _shifted(current, -8.0, 0.0)[::-1]
    policy = le_gpu.BackendPolicy(mode="cpu")
    motion = le_gpu.SwitchedMotionLineMatcher(640, 480, max_distance=5.0, policy=policy)
    pairs, distances = motion.match(
        current_images, current, previous_images, previous, movement=(8.0, 0.0)
    )
    assert motion.backend == "cpu"
    assert motion.operation == "match.motion"
    assert distances.dtype == np.float32
    assert len([i for i, j in pairs.tolist() if i + j == 59]) >= 50

    # Without the movement every pair is 8 pixels apart.
    assert motion.match(current_images, current, previous_images, previous)[
        0
    ].shape == (0, 2)
    lr = le_gpu.SwitchedLrDescriptor(policy=policy)
    again, same = motion.match_descriptors(
        lr.describe(*current_images, current),
        current,
        lr.describe(*previous_images, previous),
        previous,
        movement=(8.0, 0.0),
    )
    np.testing.assert_array_equal(again, pairs)
    np.testing.assert_array_equal(same, distances)


def test_switched_line_matchers_reject_bad_input() -> None:
    with pytest.raises(ValueError, match="height"):
        le_gpu.SwitchedStereoLineMatcher(0)
    with pytest.raises(ValueError, match="lstep above 0"):
        le_gpu.SwitchedMotionLineMatcher(640, 480, lstep=0.0)
    images, _ = _two_images(8)
    gx, gy, img = images
    stereo = le_gpu.SwitchedStereoLineMatcher(480)
    with pytest.raises(ValueError, match="right side got gradients of"):
        stereo.match(images, _lines(), (gx, gy, img[:100].copy()), _lines())
    full = np.zeros((len(_lines()), 40), np.float32)
    for wrong in (full[:1], full.astype(np.float64)):
        with pytest.raises(ValueError, match="right side needs a CV_32FC1 row of 40"):
            stereo.match_descriptors(full, _lines(), wrong, _lines())


def end_points(lines: le_gpu.StreamedLines) -> list[object]:
    return [(s.start_point(), s.end_point()) for s in lines.segments]


def test_line_stream_cpu_mode() -> None:
    policy = le_gpu.BackendPolicy(mode="cpu")
    detector = le_gpu.LsdChains(policy=policy)
    stream = le_gpu.LineStream(policy=policy)
    assert stream.pop() is None
    assert not stream.ready()

    # Two frames, whose array the caller reuses at once.
    first = rectangle_image()
    second = np.roll(first, 9, axis=1)
    frame = first.copy()
    assert stream.push(frame)
    frame[:] = second
    assert stream.push(frame)
    frame[:] = 0
    assert not stream.push(frame)  # the default depth is 2
    assert stream.pending == 2

    for number, image in enumerate((first, second)):
        lines = stream.pop()
        assert lines is not None
        assert lines.frame == number
        assert lines.backend == "cpu"
        assert lines.reason
        assert lines.milliseconds > 0
        detector.detect(image)
        assert len(lines.segments) == 4
        assert end_points(lines) == [
            (s.start_point(), s.end_point()) for s in detector.line_segments()
        ]
    assert stream.pop() is None


def test_line_stream_lets_other_threads_run_while_it_waits() -> None:
    stream = le_gpu.LineStream(policy=le_gpu.BackendPolicy(mode="cpu"))
    image = np.random.default_rng(1).integers(0, 256, (3000, 3000), dtype=np.uint8)
    ended = threading.Event()
    ticks = 0

    def tick() -> None:
        nonlocal ticks
        while not ended.wait(0.001):
            ticks += 1

    other = threading.Thread(target=tick)
    other.start()
    try:
        assert stream.push(image)
        before = ticks
        assert stream.pop() is not None
        # A pop that kept the interpreter lock would leave time for one or two.
        assert ticks - before >= 10
    finally:
        ended.set()
        other.join()


def test_line_stream_descriptors() -> None:
    policy = le_gpu.BackendPolicy(mode="cpu")
    image = rectangle_image()
    stream = le_gpu.LineStream(policy=policy, descriptors=(9, 7))
    assert stream.push(image)
    assert stream.push(np.zeros_like(image))
    lines = stream.pop()
    assert lines is not None
    assert lines.descriptor_backend == "cpu"
    assert lines.descriptors is not None
    assert lines.descriptors.shape == (4, 72)

    # The Sobel derivatives: the difference of the neighbors, smoothed across it.
    padded = np.pad(image.astype(np.int16), 1, mode="reflect")
    smooth_y = padded[:-2] + 2 * padded[1:-1] + padded[2:]
    smooth_x = padded[:, :-2] + 2 * padded[:, 1:-1] + padded[:, 2:]
    dx = np.ascontiguousarray(smooth_y[:, 2:] - smooth_y[:, :-2])
    dy = np.ascontiguousarray(smooth_x[2:] - smooth_x[:-2])
    expected = le_gpu.SwitchedLbd(policy=policy).describe(dx, dy, lines.segments)
    np.testing.assert_array_equal(lines.descriptors, expected)

    empty = stream.pop()
    assert empty is not None
    assert empty.segments == []
    assert empty.descriptors is not None
    assert empty.descriptors.shape == (0, 72)

    plain = le_gpu.LineStream(0.004, 0.012, 10, 0, 2.0, 0, 3, 2, policy)
    assert plain.push(image)
    without = plain.pop()
    assert without is not None
    assert without.descriptors is None
    assert without.descriptor_backend is None
    with pytest.raises(ValueError, match="bands"):
        le_gpu.LineStream(policy=policy, descriptors=(0, 7))


def test_line_stream_settings_and_refused_arrays() -> None:
    policy = le_gpu.BackendPolicy(mode="cpu")
    stream = le_gpu.LineStream(min_pix=80, kernel_size=5, depth=1, policy=policy)
    assert stream.push(rectangle_image())
    assert not stream.push(rectangle_image())
    lines = stream.pop()
    assert lines is not None
    assert len(lines.segments) == 2  # the short sides have 60 pixels
    with pytest.raises(ValueError, match="two-dimensional uint8"):
        stream.push(rectangle_image().astype(np.float32))
    assert stream.pending == 0
    with pytest.raises(ValueError, match="depth"):
        le_gpu.LineStream(depth=0, policy=policy)
    with pytest.raises(ValueError, match="nms_th_high"):
        le_gpu.LineStream(th_low=0.5, policy=policy)


if __name__ == "__main__":
    import sys

    # Propagate pytest's exit status: py_test runs this file as a script and
    # passes only when the script exits 0.
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
