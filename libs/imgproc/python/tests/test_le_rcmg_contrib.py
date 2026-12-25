"""Tests for the le_rcmg_contrib Python bindings.

le_rcmg_contrib holds the RCMGradient classes, which wrap third-party code
(RCMG) that is not MIT licensed. They derive from types that le_imgproc
registers.
"""

import sys

import numpy as np
import pytest

import le_imgproc
import le_rcmg_contrib


class TestRCMGradientColor:
    """Test RCMG 3-channel gradient binding."""

    def test_default_construction(self) -> None:
        rcmg = le_rcmg_contrib.RCMGradientColor()
        assert rcmg.name() != ""

    def test_process(self) -> None:
        rcmg = le_rcmg_contrib.RCMGradientColor()
        img = np.random.randint(0, 256, (64, 64, 3), dtype=np.uint8)
        rcmg.process(img)
        mag = rcmg.magnitude()
        assert mag is not None
        assert mag.shape[:2] == (64, 64)

    def test_gradient_components(self) -> None:
        rcmg = le_rcmg_contrib.RCMGradientColor()
        img = np.random.randint(0, 256, (32, 32, 3), dtype=np.uint8)
        rcmg.process(img)
        assert rcmg.gx() is not None
        assert rcmg.gy() is not None

    def test_value_manager(self) -> None:
        rcmg = le_rcmg_contrib.RCMGradientColor()
        vals = rcmg.values()
        assert isinstance(vals, dict)


class TestRCMGradientGray:
    """Test RCMG single-channel gradient binding."""

    def test_default_construction(self) -> None:
        rcmg = le_rcmg_contrib.RCMGradient()
        assert rcmg.name() != ""

    def test_process(self) -> None:
        rcmg = le_rcmg_contrib.RCMGradient()
        img = np.random.randint(0, 256, (64, 64), dtype=np.uint8)
        rcmg.process(img)
        mag = rcmg.magnitude()
        assert mag is not None
        assert mag.shape == (64, 64)

    def test_f32_preset(self) -> None:
        rcmg = le_rcmg_contrib.RCMGradient_f32()
        img = np.random.rand(32, 32).astype(np.float32)
        rcmg.process(img)
        assert rcmg.magnitude() is not None

    def test_f64_preset(self) -> None:
        rcmg = le_rcmg_contrib.RCMGradient_f64()
        img = np.random.rand(32, 32).astype(np.float64)
        rcmg.process(img)
        assert rcmg.magnitude() is not None


def test_rcmg_f32_derives_from_le_imgproc_types() -> None:
    rcmg = le_rcmg_contrib.RCMGradient_f32()
    assert isinstance(rcmg, le_imgproc.ValueManager)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
