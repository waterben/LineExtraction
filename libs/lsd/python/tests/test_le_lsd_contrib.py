"""Integration tests for the le_lsd_contrib Python extension module.

le_lsd_contrib holds the detectors that wrap third-party code which is not
MIT licensed: LsdFGioi (AGPL-3.0 LSD) and LsdEDLZ (EDLines). Both derive from
le_lsd's LsdBase, which the module imports on load.
"""

from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any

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


#: The constructor's name of each parameter with a range, where it has one.
CONSTRUCTOR_NAMES = {
    "LsdBurns": {"edge_min_pixels": "min_pix", "edge_partitions": "part_num"},
    "LsdCC": {
        "edge_min_pixels": "min_pix",
        "edge_max_gap": "max_gap",
        "split_error_distance": "err_dist",
    },
    "LsdCP": {
        "edge_min_pixels": "min_pix",
        "edge_max_gap": "max_gap",
        "split_error_distance": "err_dist",
    },
    "LsdEL": {"split_error_distance": "dist"},
    "LsdEP": {"split_error_distance": "dist", "edge_max_gap": "max_gap"},
    "LsdFBW": {"edge_min_pixels": "min_pix", "angle_th": "ang_th"},
    "LsdHoughP": {"hough_rho": "rho", "hough_theta": "theta"},
    "LsdFGioi": {
        "angle_th": "ang_th",
        "density_th": "density_th",
        "quant_error": "quant",
        "bins": "n_bins",
    },
    "LsdEDLZ": {"min_len": "min_line_len"},
}


def make(name: str, **arguments: float) -> Any:
    """Create a detector in double precision."""
    module = le_lsd if hasattr(le_lsd, name) else le_lsd_contrib
    return getattr(module, f"{name}_f64")(**arguments)


def set_value(detector: Any, parameter: str, value: float) -> None:
    """Set a parameter through the setter of the value's type."""
    if isinstance(value, int):
        detector.set_int(parameter, value)
    else:
        detector.set_float(parameter, value)


def documented_ranges() -> dict[tuple[str, str], tuple[str, str]]:
    """Read the README's table: lowest and highest value per detector and parameter."""
    text = (Path(__file__).parents[2] / "README.md").read_text(encoding="utf-8")
    section = text.split("### Accepted Parameter Values")[1].split("\n#")[0]
    ranges = {}
    for row in re.findall(r"^\| `.*\|$", section, re.MULTILINE):
        parameter, detectors, low, high = (c.strip() for c in row.split("|")[1:-1])
        for detector in re.findall(r"`(\w+)`", detectors):
            ranges[detector, parameter.strip("`")] = (low, high)
    return ranges


def number(text: str, kind: type) -> float:
    """Turn a bound of the table into a number of the parameter's type."""
    if text == "pi":
        return math.pi
    base, _, exponent = text.partition("^")
    return kind(int(base) ** int(exponent or 1))


def test_readme_ranges_are_those_of_setters_and_constructors() -> None:
    ranges = documented_ranges()
    # the detector of infinite lines has no binding
    ranges = {key: value for key, value in ranges.items() if key[0] != "LdHough"}
    assert {detector for detector, _ in ranges} == set(CONSTRUCTOR_NAMES)
    for (detector, parameter), (low, high) in ranges.items():
        kind = type(make(detector).values()[parameter].value)
        step = 1 if kind is int else 1e-6
        taken, refused = [], []
        if low.startswith("above "):
            bound = number(low.removeprefix("above "), kind)
            taken.append(bound + step)
            refused.append(bound)
        elif low:
            taken.append(number(low, kind))
            refused.append(number(low, kind) - step)
        if high:
            taken.append(number(high, kind))
            refused.append(number(high, kind) + step)
        argument = CONSTRUCTOR_NAMES[detector].get(parameter)
        for value in taken:
            set_value(make(detector), parameter, value)
            if argument:
                make(detector, **{argument: value})
        for value in refused:
            with pytest.raises(RuntimeError):
                set_value(make(detector), parameter, value)
                pytest.fail(f"{detector} takes {parameter} = {value}")
            if argument:
                with pytest.raises(RuntimeError):
                    make(detector, **{argument: value})
                    pytest.fail(f"{detector}({argument}={value}) is taken")


def test_readme_names_every_range() -> None:
    ranges = documented_ranges()
    hostile = {"int": (-(2**31), 2**31 - 1), "float": (-1e9, 1e9, math.nan)}
    for detector in CONSTRUCTOR_NAMES:
        for parameter, value in make(detector).values().items():
            for bad in hostile.get(value.type_name, ()):
                try:
                    set_value(make(detector), parameter, bad)
                except RuntimeError:
                    assert (detector, parameter) in ranges


if __name__ == "__main__":
    import sys

    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
