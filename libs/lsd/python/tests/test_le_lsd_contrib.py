"""Integration tests for the le_lsd_contrib Python extension module.

le_lsd_contrib holds the detectors that wrap third-party code which is not
MIT licensed: LsdFGioi (AGPL-3.0 LSD) and LsdEDLZ (EDLines). Both derive from
le_lsd's LsdBase, which the module imports on load.
"""

from __future__ import annotations

import numpy as np
import pytest

import le_lsd
import le_lsd_contrib


@pytest.fixture
def square_image_u8() -> np.ndarray:
    """Create a simple 100x100 uint8 image with a white square on black."""
    img = np.zeros((100, 100), dtype=np.uint8)
    img[30:70, 30:70] = 255
    return img


CLASSES = ["LsdFGioi", "LsdEDLZ", "LsdFGioi_f64", "LsdEDLZ_f64"]


@pytest.mark.parametrize("cls_name", CLASSES)
def test_default_construction(cls_name: str) -> None:
    det = getattr(le_lsd_contrib, cls_name)()
    assert det is not None


@pytest.mark.parametrize(
    ("cls_name", "base_name"),
    [("LsdFGioi", "LsdBase"), ("LsdEDLZ", "LsdBase")],
)
def test_derives_from_le_lsd_base(cls_name: str, base_name: str) -> None:
    det = getattr(le_lsd_contrib, cls_name)()
    assert isinstance(det, getattr(le_lsd, base_name))


@pytest.mark.parametrize("cls_name", CLASSES)
def test_detect_outputs(cls_name: str, square_image_u8: np.ndarray) -> None:
    det = getattr(le_lsd_contrib, cls_name)()
    det.detect(square_image_u8)
    segments = det.line_segments()
    assert isinstance(segments, list)
    assert isinstance(det.end_points(), list)
    assert isinstance(det.lines(), list)
    assert len(det.end_points()) == len(segments)


@pytest.mark.parametrize("cls_name", ["LsdFGioi", "LsdEDLZ"])
def test_finds_segments(cls_name: str, square_image_u8: np.ndarray) -> None:
    det = getattr(le_lsd_contrib, cls_name)()
    det.detect(square_image_u8)
    assert len(det.line_segments()) > 0, f"{cls_name} should find the square"


def test_fgioi_set_value() -> None:
    det = le_lsd_contrib.LsdFGioi()
    det.set_double("angle_th", 30.0)
    assert det.get_double("angle_th") == pytest.approx(30.0)


def test_edlz_set_value() -> None:
    det = le_lsd_contrib.LsdEDLZ()
    det.set_int("min_len", 20)
    assert det.get_int("min_len") == 20


def test_edlz_image_data(square_image_u8: np.ndarray) -> None:
    det = le_lsd_contrib.LsdEDLZ()
    det.detect(square_image_u8)
    assert len(det.image_data_descriptor()) == len(det.image_data())


def test_fgioi_custom(square_image_u8: np.ndarray) -> None:
    det = le_lsd_contrib.LsdFGioi(
        quant=3.0, ang_th=30.0, log_eps=1.0, density_th=0.5, n_bins=512
    )
    det.detect(square_image_u8)
    assert isinstance(det.line_segments(), list)


def test_edlz_custom(square_image_u8: np.ndarray) -> None:
    det = le_lsd_contrib.LsdEDLZ(
        gradient_threshold=15.0, anchor_threshold=3.0, min_line_len=10
    )
    det.detect(square_image_u8)
    assert isinstance(det.line_segments(), list)


if __name__ == "__main__":
    import sys

    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
