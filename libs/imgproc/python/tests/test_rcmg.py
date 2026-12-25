"""Tests for the RCMGradient classes in the le_imgproc Python bindings."""

import sys
from typing import Any

import numpy as np
import pytest

import le_imgproc

# the values of cv::NORM_L1, cv::NORM_L2 and cv::NORM_L2SQR
NORM_L1 = 2
NORM_L2 = 4
NORM_L2SQR = 5


def _step(low: Any, high: Any, dtype: type = np.uint8) -> np.ndarray:
    """Return a 12x12 image with a vertical edge between columns 5 and 6."""
    img = np.zeros((12, 12, *np.shape(low)), dtype=dtype)
    img[:, :6] = low
    img[:, 6:] = high
    return img


def _edge(height: float) -> np.ndarray:
    """Return the magnitude a 3x3 window gives for that image."""
    mag = np.zeros((12, 12))
    mag[1:11, 5:7] = height
    return mag


@pytest.mark.parametrize(
    ("norm", "height"),
    [
        (NORM_L2SQR, 100**2 + 50**2),
        (NORM_L2, np.floor(np.hypot(100, 50))),
        (NORM_L1, 150),
    ],
    ids=["L2SQR", "L2", "L1"],
)
def test_color_magnitude(norm: int, height: float) -> None:
    rcmg = le_imgproc.RCMGradientColor(norm=norm)
    rcmg.process(_step((200, 60, 40), (100, 110, 40)))
    np.testing.assert_array_equal(rcmg.magnitude(), _edge(height))


@pytest.mark.parametrize(
    ("cls", "dtype"),
    [
        (le_imgproc.RCMGradient, np.uint8),
        (le_imgproc.RCMGradient_f32, np.float32),
        (le_imgproc.RCMGradient_f64, np.float64),
    ],
)
def test_gray_magnitude_and_direction(cls: Any, dtype: type) -> None:
    rcmg = cls(mask=3, s=1)
    rcmg.process(_step(10, 200, dtype))
    np.testing.assert_array_equal(rcmg.magnitude(), _edge(190))
    assert (rcmg.gx()[1:11, 5:7] > 0).all()
    assert (rcmg.gx()[:, :5] == 0).all()
    assert rcmg.direction().shape == (12, 12)


def test_rejection_removes_impulse() -> None:
    img = np.full((9, 9, 3), 50, dtype=np.uint8)
    img[4, 4] = (250, 0, 130)
    rcmg = le_imgproc.RCMGradientColor()
    rcmg.process(img)
    assert np.count_nonzero(rcmg.magnitude()) == 9
    rcmg.set_int("grad_rejection", 1)
    rcmg.process(img)
    assert np.count_nonzero(rcmg.magnitude()) == 0


def test_options() -> None:
    names = {"grad_mask_size", "grad_rejection"}
    assert set(le_imgproc.RCMGradientColor().values()) == names | {"grad_color_norm"}
    assert set(le_imgproc.RCMGradient().values()) == names | {"grad_norm_type"}


def test_results_and_ranges() -> None:
    rcmg = le_imgproc.RCMGradientColor()
    rcmg.process(_step((0, 0, 0), (255, 255, 255)))
    assert rcmg.name() == "rcmg"
    assert set(rcmg.results()) == {"gx", "gy", "mag", "dir"}
    assert rcmg.magnitude().max() == rcmg.magnitude_range().upper
    assert rcmg.gx().max() <= rcmg.gradient_range().upper


def test_base_classes() -> None:
    assert isinstance(le_imgproc.RCMGradientColor(), le_imgproc.ValueManager)
    assert isinstance(le_imgproc.RCMGradient(), le_imgproc.ValueManager)
    assert isinstance(le_imgproc.RCMGradient_f32(), le_imgproc.GradientI_f32)
    assert isinstance(le_imgproc.RCMGradient_f64(), le_imgproc.GradientI_f64)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
