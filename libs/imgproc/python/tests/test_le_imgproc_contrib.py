"""Tests for the le_imgproc_contrib Python bindings.

le_imgproc_contrib holds SusanGradient, which wraps third-party code (SUSAN)
that is not MIT licensed.
"""

import sys

import numpy as np
import pytest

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


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
