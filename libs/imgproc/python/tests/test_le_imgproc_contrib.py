"""Tests for the le_imgproc_contrib Python bindings.

le_imgproc_contrib holds the gradient operators that wrap third-party code
which is not MIT licensed: SusanGradient (SUSAN) and the RCMGradient classes
(RCMG). They derive from types that le_imgproc registers.
"""

import sys

import numpy as np
import pytest

import le_imgproc
import le_imgproc_contrib


class TestSusanGradient:
    """Test SUSAN gradient binding."""

    def test_default_construction(self) -> None:
        susan = le_imgproc_contrib.SusanGradient()
        assert susan.name() != ""

    def test_parametrized_construction(self) -> None:
        susan = le_imgproc_contrib.SusanGradient(brightness_th=30, small_kernel=True)
        assert susan is not None

    def test_process(self) -> None:
        susan = le_imgproc_contrib.SusanGradient()
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        susan.process(img)
        mag = susan.magnitude()
        assert mag is not None
        assert mag.shape == (64, 64)
        direction = susan.direction()
        assert direction is not None
        assert direction.shape == (64, 64)

    def test_gradient_components(self) -> None:
        susan = le_imgproc_contrib.SusanGradient()
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        susan.process(img)
        gx = susan.gx()
        gy = susan.gy()
        assert gx is not None
        assert gy is not None
        assert gx.shape == gy.shape

    def test_ranges(self) -> None:
        susan = le_imgproc_contrib.SusanGradient()
        assert susan.magnitude_range().lower <= susan.magnitude_range().upper
        assert susan.direction_range().lower <= susan.direction_range().upper
        assert susan.gradient_range().lower <= susan.gradient_range().upper

    def test_value_manager(self) -> None:
        susan = le_imgproc_contrib.SusanGradient()
        vals = susan.values()
        assert isinstance(vals, dict)


class TestRCMGradientColor:
    """Test RCMG 3-channel gradient binding."""

    def test_default_construction(self) -> None:
        rcmg = le_imgproc_contrib.RCMGradientColor()
        assert rcmg.name() != ""

    def test_process(self) -> None:
        rcmg = le_imgproc_contrib.RCMGradientColor()
        img = np.random.randint(0, 256, (64, 64, 3), dtype=np.uint8)
        rcmg.process(img)
        mag = rcmg.magnitude()
        assert mag is not None
        assert mag.shape[:2] == (64, 64)

    def test_gradient_components(self) -> None:
        rcmg = le_imgproc_contrib.RCMGradientColor()
        img = np.random.randint(0, 256, (32, 32, 3), dtype=np.uint8)
        rcmg.process(img)
        assert rcmg.gx() is not None
        assert rcmg.gy() is not None

    def test_value_manager(self) -> None:
        rcmg = le_imgproc_contrib.RCMGradientColor()
        vals = rcmg.values()
        assert isinstance(vals, dict)


class TestRCMGradientGray:
    """Test RCMG single-channel gradient binding."""

    def test_default_construction(self) -> None:
        rcmg = le_imgproc_contrib.RCMGradient()
        assert rcmg.name() != ""

    def test_process(self) -> None:
        rcmg = le_imgproc_contrib.RCMGradient()
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        rcmg.process(img)
        mag = rcmg.magnitude()
        assert mag is not None
        assert mag.shape == (64, 64)

    def test_f32_preset(self) -> None:
        rcmg = le_imgproc_contrib.RCMGradient_f32()
        img = np.random.rand(32, 32).astype(np.float32)
        rcmg.process(img)
        assert rcmg.magnitude() is not None

    def test_f64_preset(self) -> None:
        rcmg = le_imgproc_contrib.RCMGradient_f64()
        img = np.random.rand(32, 32).astype(np.float64)
        rcmg.process(img)
        assert rcmg.magnitude() is not None


def test_rcmg_f32_derives_from_le_imgproc_types() -> None:
    rcmg = le_imgproc_contrib.RCMGradient_f32()
    assert isinstance(rcmg, le_imgproc.ValueManager)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
