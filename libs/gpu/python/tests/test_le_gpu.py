"""Tests of the le_gpu module: the backend policy, the choice and the calibration."""

from __future__ import annotations

from pathlib import Path

import le_gpu
import numpy as np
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
    assert policy.min_pixels == le_gpu.DEFAULT_MIN_PIXELS == 4_000_000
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
    assert (policy.mode, policy.min_pixels, policy.device) == ("auto", 4_000_000, 0)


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


def test_calibrate_gradient_needs_a_device() -> None:
    if le_gpu.cuda_available():
        pytest.skip("this machine has a CUDA device; calibrating would time it")
    with pytest.raises(RuntimeError):
        le_gpu.calibrate_gradient([(64, 64)], repetitions=1)
