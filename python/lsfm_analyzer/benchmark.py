"""Time a detection through the request interface against the bare one.

The bare time is ``detect`` of an ``le_lsd`` detector. The other is one
``detect`` request that answers with the lines and one layer, its header
written as JSON. Both run in turns on the same image of 2 megapixels, and the
medians are compared. The target is an answer that takes at most a fifth longer.

    bazel run --config=release //python/lsfm_analyzer:benchmark
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from collections.abc import Callable, Sequence

import numpy as np
from numpy.typing import NDArray
from PIL import Image, ImageDraw

import le_lsd
from lsfm_analyzer import DETECTORS, RequestHandler, Session

#: Width and height of the measured image, 2 megapixels.
SIZE = (1632, 1224)

#: The layer a request asks for, which every detector has.
LAYER = "mag"


def drawn_image() -> NDArray[np.uint8]:
    """Draw quadrilaterals of random gray values and add some noise.

    :return: A gray image of :data:`SIZE`, the same on every call.
    """
    width, height = SIZE
    random = np.random.default_rng(1)
    image = Image.new("L", SIZE, 96)
    draw = ImageDraw.Draw(image)
    for _ in range(300):
        center = random.uniform((0, 0), (width, height))
        corners = center + random.uniform(-90, 90, (4, 2))
        draw.polygon(
            [(float(x), float(y)) for x, y in corners],
            fill=int(random.integers(256)),
        )
    noisy = np.asarray(image) + random.normal(0.0, 2.0, (height, width))
    return np.clip(np.rint(noisy), 0, 255).astype(np.uint8)


def _milliseconds(run: Callable[[], object]) -> float:
    start = time.perf_counter()
    run()
    return (time.perf_counter() - start) * 1000.0


def measure(
    name: str, image: NDArray[np.uint8], repeats: int
) -> tuple[int, float, float]:
    """Time both ways of one detector.

    :param name: One of :data:`lsfm_analyzer.DETECTORS`.
    :param image: The gray image.
    :param repeats: How many times each way runs.
    :return: The number of lines, and the median milliseconds of the bare
        detection and of the request.
    :raises RuntimeError: If a request is not answered with ``ok``.
    """
    bare_detector = getattr(le_lsd, f"{name}_f64")()
    handler = RequestHandler(Session(name))
    header, _ = handler.handle(
        {
            "op": "load_image",
            "array": {"dtype": "uint8", "shape": list(image.shape)},
        },
        [memoryview(image)],
    )
    if header["status"] != "ok":
        raise RuntimeError(header["error"])
    count = 0

    def request() -> None:
        nonlocal count
        reply, _ = handler.handle({"op": "detect", "layers": [LAYER]})
        json.dumps(reply, allow_nan=False)
        if reply["status"] != "ok":
            raise RuntimeError(reply["error"])
        count = reply["lines"]

    def bare() -> None:
        bare_detector.detect(image)

    # the first run allocates the detectors' buffers
    bare()
    request()
    bare_times = []
    request_times = []
    for _ in range(repeats):
        bare_times.append(_milliseconds(bare))
        request_times.append(_milliseconds(request))
    return count, statistics.median(bare_times), statistics.median(request_times)


def main(argv: Sequence[str] | None = None) -> int:
    """Measure every detector and write a table.

    :param argv: The command line without the program, ``None`` for the
        process's own.
    :return: 0; the times are reported, not judged.
    """
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--repeats", type=int, default=21, help="runs of each way")
    args = parser.parse_args(argv)
    if args.repeats < 1:
        parser.error(f"--repeats is at least 1, not {args.repeats}")
    image = drawn_image()
    sys.stdout.write(
        f"{SIZE[0]} x {SIZE[1]} pixels, layer {LAYER}, median of {args.repeats}\n"
        f"{'detector':<10} {'lines':>6} {'bare ms':>8} {'request ms':>10} "
        f"{'ratio':>6}\n"
    )
    for name in DETECTORS:
        lines, bare, request = measure(name, image, args.repeats)
        sys.stdout.write(
            f"{name:<10} {lines:>6} {bare:>8.1f} {request:>10.1f} "
            f"{request / bare:>6.2f}\n"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
