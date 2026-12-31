"""Integration tests for the le_lsd_susan Python extension module.

le_lsd_susan holds LsdEL with the SUSAN gradient, which wraps third-party code
that is not MIT licensed (research use only). It derives from le_lsd's LsdBase,
which the module imports on load.
"""

from __future__ import annotations

import os
import subprocess
import sys
from typing import Any

import numpy as np
import pytest

import le_lsd
import le_lsd_susan


@pytest.fixture
def square() -> np.ndarray:
    """Create a 128x128 uint8 image with a bright square."""
    img = np.full((128, 128), 40, dtype=np.uint8)
    img[32:96, 32:96] = 210
    return img


def test_derives_from_le_lsd_base() -> None:
    assert isinstance(le_lsd_susan.LsdELSusan_f64(), le_lsd.LsdBase_f64)


def test_finds_the_sides_of_a_square(square: np.ndarray) -> None:
    detector = le_lsd_susan.LsdELSusan_f64()
    detector.detect(square)
    lines = detector.line_segments_array()
    assert lines.shape[0] >= 4
    assert lines.shape[1] == 6


def test_detect_through_the_base_class(square: np.ndarray) -> None:
    detector = le_lsd_susan.LsdELSusan_f64()
    le_lsd.LsdBase_f64.detect(detector, square)
    assert len(detector.line_segments()) >= 4
    assert detector.segment_map().shape == square.shape


def test_parameters_of_the_gradient_are_listed_and_set() -> None:
    detector = le_lsd_susan.LsdELSusan_f64()
    names = set(detector.values())
    assert {"grad_brightness_th", "grad_small_kernel", "grad_max_no"} <= names
    detector.set_int("grad_brightness_th", 30)
    assert detector.values()["grad_brightness_th"].value == 30


@pytest.mark.parametrize(
    "image",
    [
        np.zeros((0, 0), dtype=np.uint8),
        np.zeros((32, 32), dtype=np.float32),
        np.zeros((32, 32), dtype=np.uint16),
        np.zeros((32, 32, 3), dtype=np.uint8),
    ],
    ids=["empty", "float32", "uint16", "color"],
)
def test_detect_refuses_another_image(image: np.ndarray) -> None:
    with pytest.raises(ValueError, match="uint8"):
        le_lsd_susan.LsdELSusan_f64().detect(image)


def test_segment_map_labels_the_edges(square: np.ndarray) -> None:
    detector: Any = le_lsd_susan.LsdELSusan_f64()
    assert detector.segment_map().size == 0
    detector.detect(square)
    labels = detector.segment_map()
    assert labels.shape == square.shape
    assert labels.dtype == np.int32
    assert labels.max() >= 0


#: Extreme values and tiny images, in a process of its own: a crash in the
#: third-party code would take the test runner with it.
_SWEEP = """
import numpy as np

import le_lsd_susan

extremes = {
    "int": [-(2**31), -100000, -1, 0, 1, 2, 3, 257, 32767, 32768, 2**31 - 1],
    "float": [-1e30, -1.0, 0.0, 1e-30, 0.5, 1.0, 100000.0, 1e30],
    "bool": [False, True],
}
image = np.random.default_rng(0).integers(0, 90, (64, 80), dtype=np.uint8)
image[16:48, 20:60] += 150

for small in (False, True):
    for side in (1, 2, 3, 6, 7, 8):
        detector = le_lsd_susan.LsdELSusan_f64()
        detector.set_bool("grad_small_kernel", small)
        print("size", small, side, flush=True)
        detector.detect(image[:side, :side].copy())
        detector.line_segments_array()

    for key, value in sorted(le_lsd_susan.LsdELSusan_f64().values().items()):
        for extreme in extremes[value.type_name]:
            detector = le_lsd_susan.LsdELSusan_f64()
            detector.set_bool("grad_small_kernel", small)
            print("value", small, key, extreme, flush=True)
            try:
                if value.type_name == "int":
                    detector.set_int(key, extreme)
                elif value.type_name == "bool":
                    detector.set_bool(key, extreme)
                else:
                    detector.set_float(key, extreme)
                detector.detect(image)
            except (RuntimeError, ValueError):
                continue
            detector.line_segments_array()
"""


def test_every_value_and_tiny_image_gives_an_answer() -> None:
    environment = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    run = subprocess.run(
        [sys.executable, "-c", _SWEEP],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
        timeout=120,
    )
    last = run.stdout.splitlines()[-1:]
    assert run.returncode == 0, f"after {last}: exit {run.returncode}\n{run.stderr}"


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v", "-p", "no:cacheprovider"]))
