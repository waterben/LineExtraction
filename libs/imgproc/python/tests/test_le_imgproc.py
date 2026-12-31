"""Tests for le_imgproc Python bindings.

Verifies that the pybind11 bindings for FilterI, GradientI, LaplaceI,
and concrete gradient filters work correctly from Python across all
type presets (uint8, uint16, float32, float64).
"""

import threading
import time
from collections.abc import Callable
from typing import Any

import numpy as np
import pytest

import le_imgproc


# ============================================================================
# Core types (shared across all presets)
# ============================================================================


class TestRangeTypes:
    """Test Range type bindings."""

    def test_range_d_construction(self) -> None:
        r = le_imgproc.RangeD(0.0, 1.0)
        assert r.lower == pytest.approx(0.0)
        assert r.upper == pytest.approx(1.0)

    def test_range_d_size(self) -> None:
        r = le_imgproc.RangeD(-1.0, 1.0)
        assert r.size() == pytest.approx(2.0)

    def test_range_d_swap(self) -> None:
        r = le_imgproc.RangeD(0.0, 10.0)
        r.swap()
        assert r.lower == pytest.approx(10.0)
        assert r.upper == pytest.approx(0.0)

    def test_range_d_repr(self) -> None:
        r = le_imgproc.RangeD(0.0, 1.0)
        assert "RangeD" in repr(r)

    def test_range_i(self) -> None:
        r = le_imgproc.RangeI(-10, 10)
        assert r.lower == -10
        assert r.upper == 10
        assert r.size() == 20

    def test_range_f(self) -> None:
        r = le_imgproc.RangeF(0.0, 1.0)
        assert r.lower == pytest.approx(0.0)
        assert r.upper == pytest.approx(1.0)

    def test_range_s(self) -> None:
        r = le_imgproc.RangeS(-100, 100)
        assert r.lower == -100
        assert r.upper == 100
        assert r.size() == 200

    def test_range_uchar(self) -> None:
        r = le_imgproc.RangeUChar(0, 255)
        assert r.lower == 0
        assert r.upper == 255
        assert r.size() == 255

    def test_range_ushort(self) -> None:
        r = le_imgproc.RangeUShort(0, 65535)
        assert r.lower == 0
        assert r.upper == 65535
        assert r.size() == 65535


class TestValue:
    """Test Value type binding."""

    def test_value_int(self) -> None:
        v = le_imgproc.Value(42)
        assert v.get_int() == 42

    def test_value_float(self) -> None:
        v = le_imgproc.Value(3.14)
        assert v.get_float() == pytest.approx(3.14)

    def test_value_bool(self) -> None:
        v = le_imgproc.Value(True)
        assert v.get_bool() is True

    def test_value_string(self) -> None:
        v = le_imgproc.Value("hello")
        assert v.get_string() == "hello"

    def test_value_repr(self) -> None:
        v = le_imgproc.Value(42)
        assert "Value" in repr(v)

    @pytest.mark.parametrize(
        ("given", "type_name"),
        [
            (True, "bool"),
            (False, "bool"),
            (42, "int"),
            (-(2**31), "int"),
            (2**40, "int"),
            (3.14, "float"),
            (2.0, "float"),
            ("hello", "str"),
            ("", "str"),
        ],
    )
    def test_type_and_python_value(
        self, given: bool | int | float | str, type_name: str
    ) -> None:
        v = le_imgproc.Value(given)
        assert v.type_name == type_name
        assert type(v.value) is type(given)
        assert v.value == given
        with pytest.raises(AttributeError):
            v.value = given
        with pytest.raises(AttributeError):
            v.type_name = type_name

    @pytest.mark.parametrize(
        ("given", "type_name", "expected"),
        [
            (np.int64(2**40), "int", 2**40),
            (np.uint8(7), "int", 7),
            (np.float32(1.5), "float", 1.5),
            (np.float64(2.5), "float", 2.5),
            (np.bool_(True), "bool", True),
        ],
    )
    def test_numpy_scalar_keeps_its_type(
        self, given: Any, type_name: str, expected: bool | int | float
    ) -> None:
        v = le_imgproc.Value(given)
        assert v.type_name == type_name
        assert v.value == expected

    def test_large_int_is_not_cut(self) -> None:
        assert le_imgproc.Value(2**40).get_int() == 2**40


class TestFilterData:
    """Test FilterData binding."""

    def test_empty_construction(self) -> None:
        fd = le_imgproc.FilterData()
        # cvnp returns a 0x0 array for empty cv::Mat (shared memory semantics)
        assert fd.data.size == 0

    def test_construction_with_data(self) -> None:
        img = np.zeros((10, 10), dtype=np.uint8)
        fd = le_imgproc.FilterData(img, 0.0, 255.0)
        assert fd.data is not None
        assert fd.range.lower == pytest.approx(0.0)
        assert fd.range.upper == pytest.approx(255.0)

    def test_repr(self) -> None:
        img = np.zeros((10, 10), dtype=np.uint8)
        fd = le_imgproc.FilterData(img, 0.0, 255.0)
        assert "FilterData" in repr(fd)


# ============================================================================
# Default preset (uint8 / uchar) — no suffix
# ============================================================================


class TestSobelGradient:
    """Test SobelGradient (DerivativeGradient with Sobel) binding."""

    def test_construction(self) -> None:
        grad = le_imgproc.SobelGradient()
        assert grad.name() == "derivative_sobel"

    def test_construction_with_range(self) -> None:
        grad = le_imgproc.SobelGradient(0, 255)
        r = grad.intensity_range()
        assert r.lower == 0
        assert r.upper == 255

    def test_process_single_channel(self) -> None:
        grad = le_imgproc.SobelGradient()

        # Create image with vertical edge (64-wide for SIMD alignment)
        img = np.zeros((64, 64), dtype=np.uint8)
        img[:, 32:] = 255

        grad.process(img)

        mag = grad.magnitude()
        assert mag is not None
        assert mag.shape == (64, 64)
        assert mag.dtype == np.float32  # float magnitude

        direction = grad.direction()
        assert direction is not None
        assert direction.shape == (64, 64)
        assert direction.dtype == np.float32

    def test_gx_gy(self) -> None:
        grad = le_imgproc.SobelGradient()
        img = np.zeros((64, 64), dtype=np.uint8)
        img[:, 32:] = 255

        grad.process(img)

        gx = grad.gx()
        gy = grad.gy()
        assert gx is not None
        assert gy is not None
        assert gx.shape == (64, 64)
        assert gy.shape == (64, 64)

        # Vertical edge should have strong gx response
        assert np.max(np.abs(gx)) > 0

    def test_results_dict(self) -> None:
        grad = le_imgproc.SobelGradient()
        img = np.zeros((64, 64), dtype=np.uint8)
        img[:, 32:] = 255
        grad.process(img)

        results = grad.results()
        assert "gx" in results
        assert "gy" in results
        assert "mag" in results
        assert "dir" in results

        # Each result should be a FilterData
        assert isinstance(results["mag"], le_imgproc.FilterData)

    def test_magnitude_range(self) -> None:
        grad = le_imgproc.SobelGradient()
        mr = grad.magnitude_range()
        assert isinstance(mr, le_imgproc.RangeF)
        assert mr.lower == pytest.approx(0.0)
        assert mr.upper > 0

    def test_direction_range(self) -> None:
        grad = le_imgproc.SobelGradient()
        dr = grad.direction_range()
        assert isinstance(dr, le_imgproc.RangeF)

    def test_magnitude_threshold(self) -> None:
        grad = le_imgproc.SobelGradient()
        t = grad.magnitude_threshold(0.5)
        assert t > 0


class TestScharrGradient:
    """Test ScharrGradient binding."""

    def test_construction(self) -> None:
        grad = le_imgproc.ScharrGradient()
        assert grad.name() == "derivative_scharr"

    def test_process(self) -> None:
        grad = le_imgproc.ScharrGradient()
        img = np.zeros((64, 64), dtype=np.uint8)
        img[:, 32:] = 200
        grad.process(img)

        mag = grad.magnitude()
        assert mag is not None
        assert mag.shape == (64, 64)


class TestPrewittGradient:
    """Test PrewittGradient binding."""

    def test_construction(self) -> None:
        grad = le_imgproc.PrewittGradient()
        assert grad.name() == "derivative_prewitt"

    def test_process(self) -> None:
        grad = le_imgproc.PrewittGradient()
        img = np.zeros((64, 64), dtype=np.uint8)
        img[:, 32:] = 200
        grad.process(img)

        mag = grad.magnitude()
        assert mag is not None
        assert np.max(mag) > 0


class TestValueManager:
    """Test ValueManager parameter access via concrete filters."""

    @pytest.mark.parametrize(
        "getter",
        ["get_value", "get_int", "get_float", "get_double", "get_bool", "get_string"],
    )
    def test_unknown_name_raises(self, getter: str) -> None:
        grad = le_imgproc.SobelGradient()
        with pytest.raises(KeyError, match="no_such_name"):
            getattr(grad, getter)("no_such_name")

    def test_int_beyond_the_parameter_is_refused(self) -> None:
        grad = le_imgproc.SobelGradient()
        before = grad.get_int("grad_kernel_size")
        with pytest.raises(TypeError):
            grad.set_int("grad_kernel_size", 2**40)
        with pytest.raises(RuntimeError):
            grad.set_value("grad_kernel_size", le_imgproc.Value(2**40))
        assert grad.get_int("grad_kernel_size") == before

    def test_get_values(self) -> None:
        grad = le_imgproc.SobelGradient()
        vals = grad.values()
        assert isinstance(vals, dict)
        assert len(vals) > 0

    def test_get_set_value(self) -> None:
        grad = le_imgproc.SobelGradient()
        # Get kernel size parameter
        v = grad.get_value("grad_kernel_size")
        assert v is not None

        # Set new kernel size
        grad.set_int("grad_kernel_size", 5)
        v2 = grad.get_value("grad_kernel_size")
        assert v2.get_int() == 5

    def test_descriptions(self) -> None:
        grad = le_imgproc.SobelGradient()
        descriptions = grad.descriptions()
        assert descriptions.keys() == grad.values().keys()
        assert all(isinstance(text, str) and text for text in descriptions.values())
        assert "kernel size" in descriptions["grad_kernel_size"].lower()


# ============================================================================
# Abstract interface existence (ensures trampolines registered per preset)
# ============================================================================


class TestAbstractInterfaces:
    """Test that abstract interfaces exist for all presets."""

    @pytest.mark.parametrize(
        "cls_name",
        ["FilterI", "FilterI_16u", "FilterI_f32", "FilterI_f64"],
    )
    def test_filter_interface_exists(self, cls_name: str) -> None:
        cls = getattr(le_imgproc, cls_name)
        assert cls is not None

    @pytest.mark.parametrize(
        "cls_name",
        ["GradientI", "GradientI_16u", "GradientI_f32", "GradientI_f64"],
    )
    def test_gradient_interface_exists(self, cls_name: str) -> None:
        cls = getattr(le_imgproc, cls_name)
        assert cls is not None

    @pytest.mark.parametrize(
        "cls_name",
        ["LaplaceI", "LaplaceI_16u", "LaplaceI_f32", "LaplaceI_f64"],
    )
    def test_laplace_interface_exists(self, cls_name: str) -> None:
        cls = getattr(le_imgproc, cls_name)
        assert cls is not None

    @pytest.mark.parametrize(
        "cls_name",
        [
            "GradientBase",
            "GradientBase_16u",
            "GradientBase_f32",
            "GradientBase_f64",
        ],
    )
    def test_gradient_base_exists(self, cls_name: str) -> None:
        cls = getattr(le_imgproc, cls_name)
        assert cls is not None


# ============================================================================
# Python subclasses of the abstract interfaces
# ============================================================================


class _MyGradient(le_imgproc.GradientI):
    def magnitude_range(self) -> Any:
        return le_imgproc.RangeF(0.0, 10.0)

    def intensity_range(self) -> Any:
        return le_imgproc.RangeUChar(1, 2)

    def direction_range(self) -> Any:
        return le_imgproc.RangeF(0.0, 1.0)


class _MyLaplace(le_imgproc.LaplaceI):
    def laplace_range(self) -> Any:
        return le_imgproc.RangeI(-8, 8)


class TestPythonSubclasses:
    """C++ calls a Python subclass by the names the methods have in Python."""

    @pytest.mark.parametrize(
        "name", ["intensity_range", "magnitude_range", "direction_range"]
    )
    def test_base_method_reaches_the_override(self, name: str) -> None:
        mine = _MyGradient()
        found = getattr(le_imgproc.GradientI, name)(mine)
        expected = getattr(mine, name)()
        assert (found.lower, found.upper) == (expected.lower, expected.upper)

    def test_cpp_default_uses_the_python_magnitude_range(self) -> None:
        assert _MyGradient().magnitude_threshold(0.5) == pytest.approx(5.0)

    def test_cpp_default_uses_the_python_laplace_range(self) -> None:
        assert _MyLaplace().laplace_threshold(0.5) == 8

    def test_missing_override_raises(self) -> None:
        with pytest.raises(RuntimeError, match="intensity_range"):
            _MyLaplace().intensity_range()


# ============================================================================
# Parametrised multi-type gradient tests
# ============================================================================


def _make_edge_image(dtype: np.dtype, high: float) -> np.ndarray:
    """Create a 64x64 image with a vertical edge at column 32."""
    img = np.zeros((64, 64), dtype=dtype)
    img[:, 32:] = high
    return img


class TestSobelGradientPresets:
    """Test SobelGradient across all type presets."""

    @pytest.mark.parametrize(
        "suffix, dtype, high",
        [
            ("", np.uint8, 255),
            ("_16u", np.uint16, 60000),
            ("_f32", np.float32, 1.0),
            ("_f64", np.float64, 1.0),
        ],
    )
    def test_construction(self, suffix: str, dtype: np.dtype, high: float) -> None:
        cls = getattr(le_imgproc, "SobelGradient" + suffix)
        grad = cls()
        assert grad.name() == "derivative_sobel"

    @pytest.mark.parametrize(
        "suffix, dtype, high",
        [
            ("", np.uint8, 255),
            ("_16u", np.uint16, 60000),
            ("_f32", np.float32, 1.0),
            ("_f64", np.float64, 1.0),
        ],
    )
    def test_process_and_results(
        self, suffix: str, dtype: np.dtype, high: float
    ) -> None:
        cls = getattr(le_imgproc, "SobelGradient" + suffix)
        grad = cls()
        img = _make_edge_image(dtype, high)

        grad.process(img)

        mag = grad.magnitude()
        assert mag is not None
        assert mag.shape == (64, 64)
        assert np.max(mag) > 0, f"No gradient response for {suffix}"

        direction = grad.direction()
        assert direction is not None
        assert direction.shape == (64, 64)

        gx = grad.gx()
        gy = grad.gy()
        assert gx.shape == (64, 64)
        assert gy.shape == (64, 64)

    @pytest.mark.parametrize(
        "suffix, dtype, high",
        [
            ("", np.uint8, 255),
            ("_16u", np.uint16, 60000),
            ("_f32", np.float32, 1.0),
            ("_f64", np.float64, 1.0),
        ],
    )
    def test_results_dict(self, suffix: str, dtype: np.dtype, high: float) -> None:
        cls = getattr(le_imgproc, "SobelGradient" + suffix)
        grad = cls()
        img = _make_edge_image(dtype, high)
        grad.process(img)

        results = grad.results()
        for key in ("gx", "gy", "mag", "dir"):
            assert key in results, f"Missing '{key}' in results for {suffix}"
            assert isinstance(results[key], le_imgproc.FilterData)

    @pytest.mark.parametrize(
        "suffix, dtype, high",
        [
            ("", np.uint8, 255),
            ("_f32", np.float32, 1.0),
        ],
    )
    def test_magnitude_range(self, suffix: str, dtype: np.dtype, high: float) -> None:
        cls = getattr(le_imgproc, "SobelGradient" + suffix)
        grad = cls()
        mr = grad.magnitude_range()
        assert mr.lower == pytest.approx(0.0)
        assert mr.upper > 0


class TestScharrGradientPresets:
    """Test ScharrGradient across all type presets."""

    @pytest.mark.parametrize(
        "suffix, dtype, high",
        [
            ("", np.uint8, 200),
            ("_16u", np.uint16, 50000),
            ("_f32", np.float32, 1.0),
            ("_f64", np.float64, 1.0),
        ],
    )
    def test_process(self, suffix: str, dtype: np.dtype, high: float) -> None:
        cls = getattr(le_imgproc, "ScharrGradient" + suffix)
        grad = cls()
        assert grad.name() == "derivative_scharr"

        img = _make_edge_image(dtype, high)
        grad.process(img)

        mag = grad.magnitude()
        assert mag is not None
        assert np.max(mag) > 0, f"No gradient response for ScharrGradient{suffix}"


class TestPrewittGradientPresets:
    """Test PrewittGradient across all type presets."""

    @pytest.mark.parametrize(
        "suffix, dtype, high",
        [
            ("", np.uint8, 200),
            ("_16u", np.uint16, 50000),
            ("_f32", np.float32, 1.0),
            ("_f64", np.float64, 1.0),
        ],
    )
    def test_process(self, suffix: str, dtype: np.dtype, high: float) -> None:
        cls = getattr(le_imgproc, "PrewittGradient" + suffix)
        grad = cls()
        assert grad.name() == "derivative_prewitt"

        img = _make_edge_image(dtype, high)
        grad.process(img)

        mag = grad.magnitude()
        assert mag is not None
        assert np.max(mag) > 0, f"No gradient response for PrewittGradient{suffix}"


# ============================================================================
# Float-preset specific tests (intensity range with floating point bounds)
# ============================================================================


class TestFloatPreset:
    """Test float32 preset construction with custom intensity range."""

    def test_sobel_f32_custom_range(self) -> None:
        grad = le_imgproc.SobelGradient_f32(0.0, 1.0)
        r = grad.intensity_range()
        assert r.lower == pytest.approx(0.0)
        assert r.upper == pytest.approx(1.0)

    def test_sobel_f64_custom_range(self) -> None:
        grad = le_imgproc.SobelGradient_f64(0.0, 1.0)
        r = grad.intensity_range()
        assert r.lower == pytest.approx(0.0)
        assert r.upper == pytest.approx(1.0)

    def test_sobel_16u_custom_range(self) -> None:
        grad = le_imgproc.SobelGradient_16u(0, 4095)
        r = grad.intensity_range()
        assert r.lower == 0
        assert r.upper == 4095

    def test_value_manager_on_f32(self) -> None:
        grad = le_imgproc.SobelGradient_f32()
        vals = grad.values()
        assert isinstance(vals, dict)
        assert len(vals) > 0

        grad.set_int("grad_kernel_size", 5)
        v = grad.get_value("grad_kernel_size")
        assert v.get_int() == 5


# ============================================================================
# Phase 2: Laplace filters
# ============================================================================


class TestLaplaceSimple:
    """Test LaplaceSimple binding."""

    def test_construction(self) -> None:
        lap = le_imgproc.LaplaceSimple()
        assert lap.name() != ""

    def test_process(self) -> None:
        # Default uchar/int preset: cv::filter2D does not support
        # CV_8U -> CV_32S, so use float input instead.
        lap = le_imgproc.LaplaceSimple_f32()
        img = np.random.rand(64, 64).astype(np.float32)
        lap.process(img)
        result = lap.laplace()
        assert result is not None
        assert result.shape == (64, 64)

    def test_laplace_range(self) -> None:
        lap = le_imgproc.LaplaceSimple()
        r = lap.laplace_range()
        assert r.lower <= r.upper

    def test_results(self) -> None:
        lap = le_imgproc.LaplaceSimple_f32()
        img = np.random.rand(32, 32).astype(np.float32)
        lap.process(img)
        res = lap.results()
        assert isinstance(res, dict)

    def test_f32_preset(self) -> None:
        lap = le_imgproc.LaplaceSimple_f32()
        img = np.random.rand(32, 32).astype(np.float32)
        lap.process(img)
        result = lap.laplace()
        assert result.dtype == np.float32

    def test_f64_preset(self) -> None:
        lap = le_imgproc.LaplaceSimple_f64()
        img = np.random.rand(32, 32).astype(np.float64)
        lap.process(img)
        result = lap.laplace()
        assert result.dtype == np.float64


class TestLoG:
    """Test Laplacian of Gaussian binding."""

    def test_default_construction(self) -> None:
        log = le_imgproc.LoG()
        assert log.name() != ""

    def test_parametrized_construction(self) -> None:
        log = le_imgproc.LoG(kernel_size=7, kernel_spacing=1.5)
        assert log.kernel_size == 7
        assert log.kernel_spacing == pytest.approx(1.5)

    def test_process(self) -> None:
        # Default uchar/int preset: cv::filter2D does not support
        # CV_8U -> CV_32S.  Use float preset instead.
        log = le_imgproc.LoG_f32()
        img = np.random.rand(64, 64).astype(np.float32)
        log.process(img)
        result = log.laplace()
        assert result is not None
        assert result.shape == (64, 64)

    def test_kernel(self) -> None:
        log = le_imgproc.LoG(kernel_size=5)
        k = log.kernel()
        assert k is not None
        assert k.ndim == 2

    def test_even_alias(self) -> None:
        log = le_imgproc.LoG_f32()
        img = np.random.rand(32, 32).astype(np.float32)
        log.process(img)
        even = log.even()
        lap = log.laplace()
        np.testing.assert_array_equal(even, lap)

    def test_property_setters(self) -> None:
        log = le_imgproc.LoG()
        log.kernel_size = 9
        assert log.kernel_size == 9
        log.kernel_spacing = 2.0
        assert log.kernel_spacing == pytest.approx(2.0)
        log.kernel_scale = 0.5
        assert log.kernel_scale == pytest.approx(0.5)

    def test_f32_preset(self) -> None:
        log = le_imgproc.LoG_f32()
        img = np.random.rand(32, 32).astype(np.float32)
        log.process(img)
        assert log.laplace() is not None


class TestLaplaceCV:
    """Test OpenCV-based Laplacian binding."""

    def test_default_construction(self) -> None:
        lap = le_imgproc.LaplaceCV()
        assert lap.name() != ""

    def test_parametrized_construction(self) -> None:
        lap = le_imgproc.LaplaceCV(ksize=3)
        assert lap.kernel_size == 3

    def test_process(self) -> None:
        lap = le_imgproc.LaplaceCV()
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        lap.process(img)
        result = lap.laplace()
        assert result is not None
        assert result.shape == (64, 64)

    def test_kernel_size_property(self) -> None:
        lap = le_imgproc.LaplaceCV(ksize=3)
        assert lap.kernel_size == 3
        lap.kernel_size = 7
        assert lap.kernel_size == 7

    def test_f32_preset(self) -> None:
        lap = le_imgproc.LaplaceCV_f32()
        img = np.random.rand(32, 32).astype(np.float32)
        lap.process(img)
        assert lap.laplace() is not None


# ============================================================================
# SusanGradient wraps third-party code and is bound in le_imgproc_contrib;
# see test_le_imgproc_contrib.py.
# ============================================================================


class TestContribGradientsNotInCore:
    """SUSAN must not be registered by the MIT module."""

    def test_susan_absent(self) -> None:
        assert not hasattr(le_imgproc, "SusanGradient")


# ============================================================================
# Phase 2: Image operators
# ============================================================================


class TestImageOperatorBase:
    """Test ImageOperator base class and Python subclassing."""

    def test_python_subclass(self) -> None:
        class InvertOp(le_imgproc.ImageOperator):
            def __init__(self) -> None:
                super().__init__("invert")

            def apply(self, img: np.ndarray) -> None:
                img[:] = 255 - img

        op = InvertOp()
        assert op.name() == "invert"
        img = np.full((10, 10), 100, dtype=np.uint8)
        op.apply(img)
        assert img[0, 0] == 155


class TestNoOp:
    """Test NoOp operator."""

    def test_apply(self) -> None:
        op = le_imgproc.NoOp()
        img = np.ones((10, 10), dtype=np.uint8) * 42
        original = img.copy()
        op.apply(img)
        np.testing.assert_array_equal(img, original)


class TestResizeOperator:
    """Test ResizeOperator."""

    def test_resize(self) -> None:
        op = le_imgproc.ResizeOperator(32, 32)
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        op.apply(img)
        # Note: apply modifies in-place; we can also use apply_copy
        result = op.apply_copy(np.random.randint(0, 256, (64, 64), dtype=np.uint8))
        assert result.shape == (32, 32)


class TestBlurOperators:
    """Test blur operator variants."""

    def test_box_blur(self) -> None:
        op = le_imgproc.BlurOperator(3)
        img = np.random.randint(0, 256, (32, 32), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (32, 32)

    def test_gaussian_blur_sigma(self) -> None:
        op = le_imgproc.GaussianBlurOperator(sigma=1.5)
        img = np.random.randint(0, 256, (32, 32), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (32, 32)

    def test_gaussian_blur_ksize(self) -> None:
        op = le_imgproc.GaussianBlurOperator(kernel_size=5)
        img = np.random.randint(0, 256, (32, 32), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (32, 32)

    def test_median_blur(self) -> None:
        op = le_imgproc.MedianBlurOperator(3)
        img = np.random.randint(0, 256, (32, 32), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (32, 32)

    def test_bilateral(self) -> None:
        op = le_imgproc.BilateralOperator()
        img = np.random.randint(0, 256, (32, 32), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (32, 32)


class TestNoiseOperators:
    """Test noise generation operators."""

    def test_uniform_noise(self) -> None:
        op = le_imgproc.UniformNoiseOperator(0.0, 50.0)
        img = np.zeros((32, 32), dtype=np.uint8)
        # apply() internally re-allocates, so use apply_copy
        result = op.apply_copy(img)
        assert np.any(result > 0)

    def test_gaussian_noise(self) -> None:
        op = le_imgproc.GaussianNoiseOperator(sigma=25.0)
        img = np.full((100, 100), 128, dtype=np.uint8)
        result = op.apply_copy(img)
        assert not np.array_equal(result, img)


class TestPipelineOperator:
    """Test PipelineOperator for chaining."""

    def test_push_and_apply(self) -> None:
        pipeline = le_imgproc.PipelineOperator()
        pipeline.push(le_imgproc.BlurOperator(3))
        pipeline.push(le_imgproc.MedianBlurOperator(3))
        img = np.random.randint(0, 256, (32, 32), dtype=np.uint8)
        result = pipeline.apply_copy(img)
        assert result.shape == (32, 32)

    def test_clear(self) -> None:
        pipeline = le_imgproc.PipelineOperator()
        pipeline.push(le_imgproc.NoOp())
        pipeline.clear()
        # After clear, pipeline should be empty (apply = identity)
        img = np.ones((10, 10), dtype=np.uint8) * 42
        result = pipeline.apply_copy(img)
        np.testing.assert_array_equal(result, img)


class TestGeometricOperators:
    """Test geometric transform operators (float and double)."""

    def test_rotate(self) -> None:
        # float variants use no suffix; double uses _f64
        op = le_imgproc.RotateOperator(angle=0.1)
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (64, 64)

    def test_rotate_turns_the_image(self) -> None:
        # a quarter turn about the middle of a square moves a bright row to a column
        op = le_imgproc.RotateOperator(angle=np.pi / 2, pivot_x=4, pivot_y=4)
        img = np.zeros((9, 9), dtype=np.uint8)
        img[1, :] = 255
        result = op.apply_copy(img)
        assert result[:, 1].mean() > 200
        assert result[1, 4] < 50

    def test_rotate_f64(self) -> None:
        op = le_imgproc.RotateOperator_f64(angle=0.1)
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (64, 64)

    def test_scale(self) -> None:
        op = le_imgproc.ScaleOperator(scale=1.5)
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result is not None

    def test_translate(self) -> None:
        op = le_imgproc.TranslateOperator(dx=5.0, dy=3.0)
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (64, 64)

    def test_translate_f64(self) -> None:
        op = le_imgproc.TranslateOperator_f64(dx=5.0, dy=3.0)
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (64, 64)


class TestFastNlMeansOperator:
    """Test FastNlMeans denoising operator (requires OpenCV photo module)."""

    def test_construction_and_apply(self) -> None:
        if not hasattr(le_imgproc, "FastNlMeansOperator"):
            pytest.skip("FastNlMeansOperator not available (no photo module)")
        op = le_imgproc.FastNlMeansOperator()
        img = np.random.randint(0, 256, (32, 32), dtype=np.uint8)
        result = op.apply_copy(img)
        assert result.shape == (32, 32)


# =====================================================================
# Phase 3: Quadrature filter tests
# =====================================================================


def _quad_test_image_u8() -> np.ndarray:  # type: ignore[type-arg]
    """Create a 64x64 step-edge image (uint8)."""
    img = np.zeros((64, 64), dtype=np.uint8)
    img[:, 32:] = 255
    return img


def _quad_test_image_f32() -> np.ndarray:  # type: ignore[type-arg]
    """Create a 64x64 step-edge image (float32)."""
    img = np.zeros((64, 64), dtype=np.float32)
    img[:, 32:] = 1.0
    return img


def _quad_test_image_f64() -> np.ndarray:  # type: ignore[type-arg]
    """Create a 64x64 step-edge image (float64)."""
    img = np.zeros((64, 64), dtype=np.float64)
    img[:, 32:] = 1.0
    return img


class TestQuadratureG2:
    """Tests for QuadratureG2 (steerable G2/H2 quadrature filter)."""

    def test_construction_default(self) -> None:
        q = le_imgproc.QuadratureG2()
        assert q.kernel_size() == 9
        assert q.name() == "quadratureG2"

    def test_construction_custom(self) -> None:
        q = le_imgproc.QuadratureG2(kernel_size=13, kernel_spacing=1.0)
        assert q.kernel_size() == 13

    def test_kernel_size_getset(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.set_kernel_size(7)
        assert q.kernel_size() == 7

    def test_kernel_spacing_getset(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.set_kernel_spacing(1.0)
        assert abs(q.kernel_spacing() - 1.0) < 1e-5

    def test_kernel_returns_mat(self) -> None:
        q = le_imgproc.QuadratureG2()
        k = q.kernel()
        assert isinstance(k, np.ndarray)
        assert k.ndim == 2

    def test_process_and_outputs(self) -> None:
        q = le_imgproc.QuadratureG2()
        img = _quad_test_image_u8()
        q.process(img)
        h, w = img.shape
        assert q.even().shape == (h, w)
        assert q.odd().shape == (h, w)
        assert q.energy().shape == (h, w)
        assert q.phase().shape == (h, w)
        assert q.direction().shape == (h, w)

    def test_oddx_oddy(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.process(_quad_test_image_u8())
        ox = q.oddx()
        oy = q.oddy()
        assert ox.shape == oy.shape

    def test_odd_xy_tuple(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.process(_quad_test_image_u8())
        ox, oy = q.odd_xy()
        assert isinstance(ox, np.ndarray)
        assert isinstance(oy, np.ndarray)

    def test_ranges(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.process(_quad_test_image_u8())
        er = q.even_range()
        assert hasattr(er, "lower") and hasattr(er, "upper")
        assert q.odd_range().upper >= 0
        assert q.energy_range().upper >= 0
        pr = q.phase_range()
        assert pr.upper > pr.lower
        dr = q.direction_range()
        assert dr.upper > dr.lower

    def test_thresholds(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.process(_quad_test_image_u8())
        et = q.even_threshold(0.5)
        ot = q.odd_threshold(0.5)
        ent = q.energy_threshold(0.5)
        assert isinstance(et, float)
        assert isinstance(ot, float)
        assert isinstance(ent, float)

    def test_results_dict(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.process(_quad_test_image_u8())
        r = q.results()
        assert isinstance(r, dict)
        for key in ("even", "odd", "oddx", "oddy", "dir", "energy", "phase"):
            assert key in r

    def test_laplace_aliases(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.process(_quad_test_image_u8())
        lap = q.laplace()
        ev = q.even()
        np.testing.assert_array_equal(lap, ev)

    def test_intensity_range(self) -> None:
        q = le_imgproc.QuadratureG2()
        ir = q.intensity_range()
        assert ir.lower == 0
        assert ir.upper == 255

    def test_norm_type(self) -> None:
        q = le_imgproc.QuadratureG2()
        nt = q.norm_type()
        assert isinstance(nt, int)

    def test_energy_phase_helper(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.process(_quad_test_image_u8())
        en, ph = q.energy_phase()
        assert en.shape == (64, 64)
        assert ph.shape == (64, 64)

    def test_steer_with_theta(self) -> None:
        q = le_imgproc.QuadratureG2()
        img = _quad_test_image_u8()
        q.process(img)
        theta = q.direction()
        g2, h2 = q.steer(theta)
        assert g2.shape == img.shape
        assert h2.shape == img.shape

    def test_steer_xy_with_gradients(self) -> None:
        q = le_imgproc.QuadratureG2()
        img = _quad_test_image_u8()
        q.process(img)
        ox, oy = q.odd_xy()
        g2, h2 = q.steer_xy(ox, oy)
        assert g2.shape == img.shape
        assert h2.shape == img.shape

    def test_energy_nonzero_at_edge(self) -> None:
        q = le_imgproc.QuadratureG2()
        q.process(_quad_test_image_u8())
        energy = q.energy()
        assert np.max(energy[:, 30:34]) > 0

    def test_value_manager(self) -> None:
        q = le_imgproc.QuadratureG2()
        vals = q.values()
        assert "grad_kernel_size" in vals
        assert "grad_kernel_spacing" in vals

    def test_f32_preset(self) -> None:
        q = le_imgproc.QuadratureG2_f32(int_lower=0.0, int_upper=1.0)
        q.process(_quad_test_image_f32())
        assert q.energy().shape == (64, 64)

    def test_f64_preset(self) -> None:
        q = le_imgproc.QuadratureG2_f64(int_lower=0.0, int_upper=1.0)
        q.process(_quad_test_image_f64())
        assert q.energy().shape == (64, 64)


class TestQuadratureLGF:
    """Tests for QuadratureLGF (Log-Gabor quadrature, frequency domain)."""

    def test_construction_default(self) -> None:
        q = le_imgproc.QuadratureLGF()
        assert abs(q.wave_length() - 5.0) < 1e-5
        assert abs(q.sigma_onf() - 0.55) < 1e-5
        assert q.name() == "quadratureLGF"

    def test_construction_custom(self) -> None:
        q = le_imgproc.QuadratureLGF(wave_length=3.0, sigma_onf=0.4)
        assert abs(q.wave_length() - 3.0) < 1e-5
        assert abs(q.sigma_onf() - 0.4) < 1e-5

    def test_wave_length_getset(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.set_wave_length(8.0)
        assert abs(q.wave_length() - 8.0) < 1e-5

    def test_sigma_onf_getset(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.set_sigma_onf(0.3)
        assert abs(q.sigma_onf() - 0.3) < 1e-5

    def test_process_and_outputs(self) -> None:
        q = le_imgproc.QuadratureLGF()
        img = _quad_test_image_u8()
        q.process(img)
        h, w = img.shape
        assert q.even().shape == (h, w)
        assert q.odd().shape == (h, w)
        assert q.energy().shape == (h, w)
        assert q.phase().shape == (h, w)
        assert q.direction().shape == (h, w)

    def test_oddx_oddy(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        ox = q.oddx()
        oy = q.oddy()
        assert ox.shape == oy.shape == (64, 64)

    def test_odd_xy_tuple(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        ox, oy = q.odd_xy()
        assert isinstance(ox, np.ndarray)
        assert isinstance(oy, np.ndarray)
        assert ox.shape == oy.shape == (64, 64)

    def test_results_dict(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        r = q.results()
        assert isinstance(r, dict)
        for key in ("even", "odd", "oddx", "oddy", "dir", "energy", "phase"):
            assert key in r

    def test_ranges(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        er = q.even_range()
        assert hasattr(er, "lower") and hasattr(er, "upper")
        assert q.odd_range().upper >= 0
        assert q.energy_range().upper >= 0
        pr = q.phase_range()
        assert pr.upper > pr.lower
        dr = q.direction_range()
        assert dr.upper > dr.lower

    def test_odd_grad_range(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        ogr = q.odd_grad_range()
        assert hasattr(ogr, "lower") and hasattr(ogr, "upper")

    def test_thresholds(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        et = q.even_threshold(0.5)
        ot = q.odd_threshold(0.5)
        ent = q.energy_threshold(0.5)
        assert isinstance(et, float)
        assert isinstance(ot, float)
        assert isinstance(ent, float)

    def test_laplace_aliases(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        lap = q.laplace()
        ev = q.even()
        np.testing.assert_array_equal(lap, ev)

    def test_laplace_range(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        lr = q.laplace_range()
        er = q.even_range()
        assert abs(lr.lower - er.lower) < 1e-5
        assert abs(lr.upper - er.upper) < 1e-5

    def test_laplace_threshold(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        lt = q.laplace_threshold(0.5)
        et = q.even_threshold(0.5)
        assert abs(lt - et) < 1e-5

    def test_intensity_range(self) -> None:
        q = le_imgproc.QuadratureLGF()
        ir = q.intensity_range()
        assert ir.lower == 0
        assert ir.upper == 255

    def test_norm_type(self) -> None:
        q = le_imgproc.QuadratureLGF()
        nt = q.norm_type()
        assert isinstance(nt, int)

    def test_energy_nonzero_at_edge(self) -> None:
        q = le_imgproc.QuadratureLGF()
        q.process(_quad_test_image_u8())
        energy = q.energy()
        assert np.max(energy[:, 30:34]) > 0

    def test_value_manager(self) -> None:
        q = le_imgproc.QuadratureLGF()
        vals = q.values()
        assert "grad_waveLength" in vals
        assert "grad_sigmaOnf" in vals

    def test_f32_preset(self) -> None:
        q = le_imgproc.QuadratureLGF_f32(int_lower=0.0, int_upper=1.0)
        q.process(_quad_test_image_f32())
        assert q.energy().shape == (64, 64)

    def test_f64_preset(self) -> None:
        q = le_imgproc.QuadratureLGF_f64(int_lower=0.0, int_upper=1.0)
        q.process(_quad_test_image_f64())
        assert q.energy().shape == (64, 64)


class TestQuadratureS:
    """Tests for QuadratureS (spatial-domain Difference of Poisson)."""

    def test_construction_default(self) -> None:
        q = le_imgproc.QuadratureS()
        assert q.kernel_size() == 5
        assert q.name() == "quadratureS"

    def test_construction_custom(self) -> None:
        q = le_imgproc.QuadratureS(scale=2.0, muls=4.0, kernel_size=7)
        assert q.kernel_size() == 7

    def test_kernel_size_getset(self) -> None:
        q = le_imgproc.QuadratureS()
        q.set_kernel_size(9)
        assert q.kernel_size() == 9

    def test_kernel_spacing_getset(self) -> None:
        q = le_imgproc.QuadratureS()
        q.set_kernel_spacing(2.0)
        assert abs(q.kernel_spacing() - 2.0) < 1e-5

    def test_kernel_scale_getset(self) -> None:
        q = le_imgproc.QuadratureS()
        q.set_kernel_scale(2.0)
        assert abs(q.kernel_scale() - 2.0) < 1e-5

    def test_scale_getset(self) -> None:
        q = le_imgproc.QuadratureS()
        q.set_scale(3.0)
        assert abs(q.scale() - 3.0) < 1e-5

    def test_muls_getset(self) -> None:
        q = le_imgproc.QuadratureS()
        q.set_muls(5.0)
        assert abs(q.muls() - 5.0) < 1e-5

    def test_kernel_returns_mat(self) -> None:
        q = le_imgproc.QuadratureS()
        k = q.kernel()
        assert isinstance(k, np.ndarray)
        assert k.ndim == 2

    def test_process_and_outputs(self) -> None:
        q = le_imgproc.QuadratureS()
        img = _quad_test_image_u8()
        q.process(img)
        h, w = img.shape
        assert q.even().shape == (h, w)
        assert q.odd().shape == (h, w)
        assert q.energy().shape == (h, w)
        assert q.phase().shape == (h, w)
        assert q.direction().shape == (h, w)

    def test_oddx_oddy(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        ox = q.oddx()
        oy = q.oddy()
        assert ox.shape == oy.shape == (64, 64)

    def test_odd_xy_tuple(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        ox, oy = q.odd_xy()
        assert isinstance(ox, np.ndarray)
        assert isinstance(oy, np.ndarray)
        assert ox.shape == oy.shape == (64, 64)

    def test_results_dict(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        r = q.results()
        assert isinstance(r, dict)
        for key in ("even", "odd", "oddx", "oddy", "dir", "energy", "phase"):
            assert key in r

    def test_ranges(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        er = q.even_range()
        assert hasattr(er, "lower") and hasattr(er, "upper")
        assert q.odd_range().upper >= 0
        assert q.energy_range().upper >= 0
        pr = q.phase_range()
        assert pr.upper > pr.lower
        dr = q.direction_range()
        assert dr.upper > dr.lower

    def test_odd_grad_range(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        ogr = q.odd_grad_range()
        assert hasattr(ogr, "lower") and hasattr(ogr, "upper")

    def test_thresholds(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        et = q.even_threshold(0.5)
        ot = q.odd_threshold(0.5)
        ent = q.energy_threshold(0.5)
        assert isinstance(et, float)
        assert isinstance(ot, float)
        assert isinstance(ent, float)

    def test_laplace_aliases(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        lap = q.laplace()
        ev = q.even()
        np.testing.assert_array_equal(lap, ev)

    def test_laplace_range(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        lr = q.laplace_range()
        er = q.even_range()
        assert abs(lr.lower - er.lower) < 1e-5
        assert abs(lr.upper - er.upper) < 1e-5

    def test_laplace_threshold(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        lt = q.laplace_threshold(0.5)
        et = q.even_threshold(0.5)
        assert abs(lt - et) < 1e-5

    def test_intensity_range(self) -> None:
        q = le_imgproc.QuadratureS()
        ir = q.intensity_range()
        assert ir.lower == 0
        assert ir.upper == 255

    def test_norm_type(self) -> None:
        q = le_imgproc.QuadratureS()
        nt = q.norm_type()
        assert isinstance(nt, int)

    def test_energy_nonzero_at_edge(self) -> None:
        q = le_imgproc.QuadratureS()
        q.process(_quad_test_image_u8())
        energy = q.energy()
        assert np.max(energy[:, 30:34]) > 0

    def test_value_manager(self) -> None:
        q = le_imgproc.QuadratureS()
        vals = q.values()
        assert "grad_kernel_size" in vals
        assert "grad_scale" in vals
        assert "grad_muls" in vals

    def test_f32_preset(self) -> None:
        q = le_imgproc.QuadratureS_f32(int_lower=0.0, int_upper=1.0)
        q.process(_quad_test_image_f32())
        assert q.energy().shape == (64, 64)

    def test_f64_preset(self) -> None:
        q = le_imgproc.QuadratureS_f64(int_lower=0.0, int_upper=1.0)
        q.process(_quad_test_image_f64())
        assert q.energy().shape == (64, 64)


class TestQuadratureSF:
    """Tests for QuadratureSF (frequency-domain Difference of Poisson)."""

    def test_construction_default(self) -> None:
        q = le_imgproc.QuadratureSF()
        assert abs(q.scale() - 1.0) < 1e-5
        assert abs(q.muls() - 2.0) < 1e-5
        assert q.name() == "quadratureSF"

    def test_construction_custom(self) -> None:
        q = le_imgproc.QuadratureSF(scale=2.0, muls=3.0, kernel_spacing=0.5)
        assert abs(q.scale() - 2.0) < 1e-5
        assert abs(q.muls() - 3.0) < 1e-5

    def test_kernel_spacing_getset(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.set_kernel_spacing(2.0)
        assert abs(q.kernel_spacing() - 2.0) < 1e-5

    def test_scale_getset(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.set_scale(3.0)
        assert abs(q.scale() - 3.0) < 1e-5

    def test_muls_getset(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.set_muls(5.0)
        assert abs(q.muls() - 5.0) < 1e-5

    def test_process_and_outputs(self) -> None:
        q = le_imgproc.QuadratureSF()
        img = _quad_test_image_u8()
        q.process(img)
        h, w = img.shape
        assert q.even().shape == (h, w)
        assert q.odd().shape == (h, w)
        assert q.energy().shape == (h, w)
        assert q.phase().shape == (h, w)
        assert q.direction().shape == (h, w)

    def test_oddx_oddy(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        ox = q.oddx()
        oy = q.oddy()
        assert ox.shape == oy.shape == (64, 64)

    def test_odd_xy_tuple(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        ox, oy = q.odd_xy()
        assert isinstance(ox, np.ndarray)
        assert isinstance(oy, np.ndarray)
        assert ox.shape == oy.shape == (64, 64)

    def test_results_dict(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        r = q.results()
        assert isinstance(r, dict)
        for key in ("even", "odd", "oddx", "oddy", "dir", "energy", "phase"):
            assert key in r

    def test_ranges(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        er = q.even_range()
        assert hasattr(er, "lower") and hasattr(er, "upper")
        assert q.odd_range().upper >= 0
        assert q.energy_range().upper >= 0
        pr = q.phase_range()
        assert pr.upper > pr.lower
        dr = q.direction_range()
        assert dr.upper > dr.lower

    def test_odd_grad_range(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        ogr = q.odd_grad_range()
        assert hasattr(ogr, "lower") and hasattr(ogr, "upper")

    def test_thresholds(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        et = q.even_threshold(0.5)
        ot = q.odd_threshold(0.5)
        ent = q.energy_threshold(0.5)
        assert isinstance(et, float)
        assert isinstance(ot, float)
        assert isinstance(ent, float)

    def test_laplace_aliases(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        lap = q.laplace()
        ev = q.even()
        np.testing.assert_array_equal(lap, ev)

    def test_laplace_range(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        lr = q.laplace_range()
        er = q.even_range()
        assert abs(lr.lower - er.lower) < 1e-5
        assert abs(lr.upper - er.upper) < 1e-5

    def test_laplace_threshold(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        lt = q.laplace_threshold(0.5)
        et = q.even_threshold(0.5)
        assert abs(lt - et) < 1e-5

    def test_intensity_range(self) -> None:
        q = le_imgproc.QuadratureSF()
        ir = q.intensity_range()
        assert ir.lower == 0
        assert ir.upper == 255

    def test_norm_type(self) -> None:
        q = le_imgproc.QuadratureSF()
        nt = q.norm_type()
        assert isinstance(nt, int)

    def test_energy_nonzero_at_edge(self) -> None:
        q = le_imgproc.QuadratureSF()
        q.process(_quad_test_image_u8())
        energy = q.energy()
        assert np.max(energy[:, 30:34]) > 0

    def test_value_manager(self) -> None:
        q = le_imgproc.QuadratureSF()
        vals = q.values()
        assert "grad_kernel_spacing" in vals
        assert "grad_scale" in vals
        assert "grad_muls" in vals

    def test_f32_preset(self) -> None:
        q = le_imgproc.QuadratureSF_f32(int_lower=0.0, int_upper=1.0)
        q.process(_quad_test_image_f32())
        assert q.energy().shape == (64, 64)

    def test_f64_preset(self) -> None:
        q = le_imgproc.QuadratureSF_f64(int_lower=0.0, int_upper=1.0)
        q.process(_quad_test_image_f64())
        assert q.energy().shape == (64, 64)


# ============================================================================
# Display mapping
# ============================================================================


class TestToDisplay:
    """Test to_display, the mapping of an array to 8 bit."""

    @pytest.mark.parametrize(
        "dtype", ["uint8", "int8", "uint16", "int16", "int32", "float32", "float64"]
    )
    def test_lowest_becomes_0_and_highest_255(self, dtype: str) -> None:
        array = np.array([[10, 11, 15], [15, 10, 12]], dtype=dtype)
        image, lowest, highest = le_imgproc.to_display(array)
        assert image.dtype == np.uint8
        np.testing.assert_array_equal(image, [[0, 51, 255], [255, 0, 102]])
        assert (lowest, highest) == (10.0, 15.0)

    @pytest.mark.parametrize("rows", [15, 16, 17, 20, 33])
    def test_rows_of_every_block_are_mapped(self, rows: int) -> None:
        array = np.arange(rows * 3, dtype=np.float64).reshape(rows, 3)
        array[-1, 0] = np.nan
        array[-1, 1] = np.inf
        expected = np.rint(array * (255.0 / (rows * 3 - 1)))
        expected[-1, :2] = 0, 255
        image, _, highest = le_imgproc.to_display(array)
        assert highest == rows * 3 - 1
        np.testing.assert_allclose(image.astype(float), expected, atol=1)

    @pytest.mark.parametrize(
        ("dtype", "low", "high"), [("float32", -3e38, 3e38), ("float64", 0, 1e-40)]
    )
    def test_extreme_ranges(self, dtype: str, low: float, high: float) -> None:
        image, _, _ = le_imgproc.to_display(np.array([[low, high]], dtype=dtype))
        np.testing.assert_array_equal(image, [[0, 255]])

    def test_a_range_beyond_a_double(self) -> None:
        image, lowest, highest = le_imgproc.to_display(
            np.array([[-1.7e308, 0.0, 1.7e308]])
        )
        np.testing.assert_array_equal(image, [[0, 128, 255]])
        assert (lowest, highest) == (-1.7e308, 1.7e308)

    @pytest.mark.parametrize("dtype", ["int8", "int16", "int32", "float32", "float64"])
    def test_negative_values(self, dtype: str) -> None:
        image, lowest, highest = le_imgproc.to_display(
            np.array([[-128, -77, 127]], dtype=dtype)
        )
        np.testing.assert_array_equal(image, [[0, 51, 255]])
        assert (lowest, highest) == (-128.0, 127.0)

    @pytest.mark.parametrize(
        "dtype, offset", [("int32", 2**31 - 6), ("float32", 1e6), ("float64", 1e12)]
    )
    def test_small_range_on_a_large_offset(self, dtype: str, offset: float) -> None:
        array = np.array([[offset, offset + 1, offset + 5]], dtype=dtype)
        image, lowest, highest = le_imgproc.to_display(array)
        np.testing.assert_array_equal(image, [[0, 51, 255]])
        assert (lowest, highest) == (offset, offset + 5)

    @pytest.mark.parametrize("dtype", ["uint8", "int32", "float64"])
    def test_constant_array_becomes_0(self, dtype: str) -> None:
        image, lowest, highest = le_imgproc.to_display(np.full((3, 4), 7, dtype=dtype))
        np.testing.assert_array_equal(image, np.zeros((3, 4), np.uint8))
        assert (lowest, highest) == (7.0, 7.0)

    @pytest.mark.parametrize("dtype", ["float32", "float64"])
    def test_non_finite_values_stay_out_of_the_range(self, dtype: str) -> None:
        array = np.array([[np.nan, -np.inf, 0, 1], [5, np.inf, np.nan, 1]], dtype=dtype)
        image, lowest, highest = le_imgproc.to_display(array)
        np.testing.assert_array_equal(image, [[0, 0, 0, 51], [255, 255, 0, 51]])
        assert (lowest, highest) == (0.0, 5.0)

    @pytest.mark.parametrize("dtype", ["float32", "float64"])
    def test_no_finite_value(self, dtype: str) -> None:
        image, lowest, highest = le_imgproc.to_display(
            np.array([[np.nan, np.inf, -np.inf]], dtype=dtype)
        )
        np.testing.assert_array_equal(image, [[0, 255, 0]])
        assert (lowest, highest) == (0.0, 0.0)

    def test_result_is_an_array_of_its_own(self) -> None:
        array = np.array([[0, 255]], dtype=np.uint8)
        image, _, _ = le_imgproc.to_display(array)
        array[:] = 9
        np.testing.assert_array_equal(image, [[0, 255]])
        image[:] = 1
        np.testing.assert_array_equal(array, [[9, 9]])

    @pytest.mark.parametrize(
        "array",
        [
            np.zeros((2, 2, 3), np.uint8),
            np.zeros((0, 3), np.uint8),
            np.zeros(3, np.uint8),
            np.zeros((2, 2), np.int64),
        ],
        ids=["channels", "empty", "one dimension", "int64"],
    )
    def test_refused_arrays(self, array: np.ndarray) -> None:
        with pytest.raises(ValueError):
            le_imgproc.to_display(array)


class TestDirectionToDisplay:
    """Test direction_to_display, the gradient direction mapped to 8 bit."""

    def test_gives_what_to_display_gives_of_the_float64_direction(self) -> None:
        random = np.random.default_rng(1)
        gx = random.integers(-1020, 1021, (120, 160)).astype(np.int16)
        gy = random.integers(-1020, 1021, (120, 160)).astype(np.int16)
        expected = le_imgproc.to_display(np.arctan2(gy.astype(float), gx.astype(float)))

        image, lowest, highest = le_imgproc.direction_to_display(gx, gy)

        np.testing.assert_array_equal(image, expected[0])
        assert (lowest, highest) == pytest.approx(expected[1:], abs=1e-12)

    @pytest.mark.parametrize(
        "gx, gy",
        [
            (np.zeros((3, 4), np.float32), np.zeros((3, 4), np.int16)),
            (np.zeros((3, 4), np.int16), np.zeros((4, 3), np.int16)),
            (np.zeros((0, 4), np.int16), np.zeros((0, 4), np.int16)),
        ],
        ids=["type", "size", "empty"],
    )
    def test_refused_arrays(self, gx: np.ndarray, gy: np.ndarray) -> None:
        with pytest.raises(ValueError):
            le_imgproc.direction_to_display(gx, gy)


# ============================================================================
# Gradient arrows and the interpreter lock
# ============================================================================


def _step_image() -> np.ndarray:
    """A 20x20 image that is dark on the left and bright from column 10 on."""
    img = np.zeros((20, 20), dtype=np.uint8)
    img[:, 10:] = 200
    return img


class TestGradientArrows:
    """Test gradient_arrows."""

    def test_step_edge_has_horizontal_arrows_to_the_bright_side(self) -> None:
        grad = le_imgproc.SobelGradient()
        grad.process(_step_image())

        arrows = le_imgproc.gradient_arrows(
            grad.gx(), grad.gy(), grad.magnitude(), 1, 10, True
        )

        assert arrows.dtype == np.float32
        assert arrows.shape == (40, 4)  # columns 9 and 10, every row
        x1, y1, x2, y2 = arrows.T
        assert y1 == pytest.approx(y2)
        assert (x2 > x1).all()
        assert set(((x1 + x2) / 2).tolist()) == {9.0, 10.0}
        assert x2 - x1 == pytest.approx([1.0] * 40)

    @pytest.mark.parametrize("dtype", [np.int16, np.int32, np.float32, np.float64])
    def test_gradient_types(self, dtype: type) -> None:
        gx = np.full((4, 6), 3, dtype)
        gy = np.full((4, 6), 4, dtype)
        arrows = le_imgproc.gradient_arrows(
            gx, gy, np.full((4, 6), 5, np.float32), 2, 1.0, False
        )
        assert arrows.shape == (6, 4)
        assert arrows[0] == pytest.approx([-0.1, -0.3, 1.1, 1.3])

    def test_flat_image_has_no_arrow(self) -> None:
        grad = le_imgproc.SobelGradient()
        grad.process(np.full((20, 30), 90, np.uint8))
        arrows = le_imgproc.gradient_arrows(
            grad.gx(), grad.gy(), grad.magnitude(), 1, 10, True
        )
        assert arrows.dtype == np.float32
        assert arrows.shape == (0, 4)

    def test_images_that_do_not_fit_raise(self) -> None:
        a = np.zeros((4, 4), np.float32)
        for gx, gy, mag, cell in [
            (a, a, a, 0),
            (a, np.zeros((4, 5), np.float32), a, 1),
            (np.zeros((4, 4), np.uint8), a, a, 1),
        ]:
            with pytest.raises(ValueError, match="gradient_arrows"):
                le_imgproc.gradient_arrows(gx, gy, mag, cell, 10, True)

    def test_angle_arrows_run_along_the_weighted_angle(self) -> None:
        angle = np.full((2, 4), np.pi / 2, np.float32)
        weight = np.zeros((2, 4), np.float32)
        weight[:, :2] = 6.0

        arrows = le_imgproc.angle_arrows(angle, weight, 2, 1.0, True)

        assert arrows.dtype == np.float32
        assert arrows.shape == (1, 4)
        assert arrows[0] == pytest.approx([0.5, -0.5, 0.5, 1.5], abs=1e-6)

    def test_angle_arrows_refuse_images_that_do_not_fit(self) -> None:
        a = np.zeros((4, 4), np.float32)
        for angle, weight, cell in [
            (a, a, 0),
            (a, np.zeros((4, 5), np.float32), 1),
            (np.zeros((4, 4), np.int16), a, 1),
        ]:
            with pytest.raises(ValueError, match="angle_arrows"):
                le_imgproc.angle_arrows(angle, weight, cell, 10, True)

    def test_arrows_let_other_threads_run(self) -> None:
        gx = np.ones((3000, 4000), np.int16)
        mag = np.ones((3000, 4000), np.float32)

        ticks, seconds = _ticks_during(
            lambda: le_imgproc.gradient_arrows(gx, gx, mag, 1, 0, True)
        )

        assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of arrows"


def _ticks_during(call: Callable[[], object]) -> tuple[int, float]:
    """Count how often a second Python thread runs while call() does.

    :param call: The work to watch.
    :return: The ticks of the other thread during the call, and its duration.
    """
    ticks: list[float] = []
    running = threading.Event()
    stop = threading.Event()

    def tick() -> None:
        while not stop.is_set():
            ticks.append(time.perf_counter())
            running.set()
            time.sleep(0.001)

    thread = threading.Thread(target=tick)
    thread.start()
    try:
        assert running.wait(timeout=10)
        begin = time.perf_counter()
        call()
        end = time.perf_counter()
    finally:
        stop.set()
        thread.join()
    return sum(begin < t < end for t in ticks), end - begin


@pytest.mark.parametrize(
    ("suffix", "dtype"),
    [("", np.uint8), ("_16u", np.uint16), ("_f32", np.float32), ("_f64", np.float64)],
)
def test_color_sobel_finds_an_edge_of_equal_brightness(
    suffix: str, dtype: type[np.generic]
) -> None:
    # Two BGR colors of the same gray value on either side of a vertical edge.
    color = np.empty((8, 8, 3), dtype)
    color[:, :4] = (100, 100, 100)
    color[:, 4:] = (100, 60, 178)
    gray = np.rint(color @ np.array([0.114, 0.587, 0.299])).astype(dtype)

    sobel = getattr(le_imgproc, "SobelGradient" + suffix)()
    sobel.process(gray)
    color_sobel = getattr(le_imgproc, "ColorSobelGradient" + suffix)()
    color_sobel.process(color)

    assert not sobel.gx().any()
    # Green falls by 40, red rises by 78: the root mean square over three
    # channels, times the operator's weight of 4, with the sign of red.
    expected = 4 * np.sqrt((40**2 + 78**2) / 3)
    assert color_sobel.gx()[4, 3:5] == pytest.approx([expected, expected], abs=0.5)
    assert not color_sobel.gy().any()
    assert color_sobel.magnitude()[4, 4] == pytest.approx(expected, abs=1.0)
    assert color_sobel.name() == "derivative_color_sobel"

    # On one channel it is the Sobel gradient.
    color_sobel.process(color[:, :, 2].copy())
    sobel.process(color[:, :, 2].copy())
    np.testing.assert_array_equal(color_sobel.gx(), sobel.gx())


@pytest.mark.parametrize(
    "name", ["SobelGradient", "ScharrGradient", "PrewittGradient", "ColorSobelGradient"]
)
def test_gradient_process_lets_other_threads_run(name: str) -> None:
    grad = getattr(le_imgproc, name)()
    img = np.zeros((6000, 8000), np.uint8)

    ticks, seconds = _ticks_during(lambda: grad.process(img))

    # With the global lock held, the other thread gets at most a tick as the
    # call begins and one as it ends.
    assert ticks >= 5, f"{ticks} ticks during {seconds:.3f} s of process"


if __name__ == "__main__":
    import sys

    import pytest

    # Propagate pytest's exit status: py_test runs this file as a script and
    # passes only when the script exits 0.
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
