"""Time a detection, the quality views, the analysis, the evaluation and the jobs.

All are timed through the request interface. The bare time is ``detect`` of an
``le_lsd`` detector. The other is one ``detect`` request that answers with the
lines and one layer, its header written as JSON. Both run in turns on the same
image of 2 megapixels, and the medians are compared, for every built-in
detector. The target is an answer that takes at most a fifth longer. A detector
that reads color gets the image with three equal channels.

The layer ``dir`` of the detectors that make it from their gradients is timed
with that display path and without it, where the float64 direction is computed
and mapped to 8 bit, and each of the two ways is timed alone too.

The quality views and the image analysis have no target: an ``arrows`` request
and a ``surface`` request with 41 and with 101 samples, of the longest line, are
timed too, each for the first time, which computes the Sobel gradient, and with
it kept, and a ``suggest_profile`` request.

An ``evaluate`` and a ``match_ground_truth`` request of 10,000 lines against
1,000 truth lines, their headers written as JSON, run in turns with the
``le_algorithm`` calls they are made of, on the same arrays. The target is a
request that takes at most a fifth longer.

A ``detect`` request is timed alone, while a comparison runs and while a
parameter search runs, both started by the same handler: a front end stays usable
while they do where the two later times stay near the first one. A ``line_graph``
request, the layer ``edge_segments``, a whole comparison of the detectors without
variants and a search of 100 configurations are timed too.

The layers ``th_dir`` and ``mag`` of ``LsdFBW`` are timed, each read after a new
detection, and the ``line_graph`` request on ``resources/windmill.jpg`` of a
checkout.

    bazel run --config=release //python/lsfm_analyzer:benchmark
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from collections.abc import Callable, Iterator, Sequence
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from PIL import Image, ImageDraw

import le_algorithm
import le_imgproc
import le_lsd
import lsfm_analyzer.session
from lsfm_analyzer import (
    DETECTORS,
    Lines,
    RequestHandler,
    Session,
    Tool,
    ToolView,
)

#: The photo of a checkout on which the line graph is timed.
WINDMILL = Path(__file__).resolve().parents[2] / "resources" / "windmill.jpg"

#: Width and height of the measured image, 2 megapixels.
SIZE = (1632, 1224)

#: The layer a request asks for, which every detector has.
LAYER = "mag"

#: The detectors whose direction layer is measured too.
DIRECTION_DETECTORS = ("LsdEL", "LsdEP", "LsdHoughP")

#: The lines and the truth lines an evaluation is timed with.
EVALUATED = (10_000, 1_000)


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


def _bare(name: str) -> le_lsd.LsdBase_f64:
    """Make the ``le_lsd`` detector behind a built-in detector's name.

    :param name: One of :data:`lsfm_analyzer.DETECTORS`, such as
        ``"LsdEL SQ Odd"`` for ``LsdELSqOdd_f64``.
    :return: A new detector.
    """
    first, *words = name.split()
    spelled = first + "".join(word.capitalize() for word in words)
    detector: le_lsd.LsdBase_f64 = getattr(le_lsd, f"{spelled}_f64")()
    return detector


def _milliseconds(run: Callable[[], object]) -> float:
    start = time.perf_counter()
    run()
    return (time.perf_counter() - start) * 1000.0


def measure(
    name: str, image: NDArray[np.uint8], repeats: int, layer: str = LAYER
) -> tuple[int, float, float]:
    """Time both ways of one detector.

    :param name: One of :data:`lsfm_analyzer.DETECTORS`.
    :param image: The gray image.
    :param repeats: How many times each way runs.
    :param layer: The layer the request asks for with the lines.
    :return: The number of lines, and the median milliseconds of the bare
        detection and of the request.
    :raises RuntimeError: If a request is not answered with ``ok``.
    """
    bare_detector = _bare(name)
    session = Session(name)
    if session.reads_color:
        image = np.dstack([image] * 3)
    handler = RequestHandler(session)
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
        reply, _ = handler.handle({"op": "detect", "layers": [layer]})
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


@contextmanager
def _float_direction() -> Iterator[None]:
    """Show the layer ``dir`` the way it was before its display path."""
    fast = lsfm_analyzer.session._GRADIENT_DIRECTION
    lsfm_analyzer.session._GRADIENT_DIRECTION = frozenset()
    try:
        yield
    finally:
        lsfm_analyzer.session._GRADIENT_DIRECTION = fast


def measure_direction_steps(
    image: NDArray[np.uint8], repeats: int
) -> list[tuple[str, float]]:
    """Time the two ways to an 8 bit image of the direction on their own.

    :param image: The gray image.
    :param repeats: How many times each step runs, each after a new detection.
    :return: Per step its name and its median milliseconds.
    """
    detector = _bare("LsdEL")
    computed, mapped, direct = [], [], []
    for _ in range(repeats):
        # a detection drops the direction the one before has computed
        detector.detect(image)
        gx, gy = (detector.image_data_by_name(name) for name in ("gx", "gy"))
        start = time.perf_counter()
        direction = detector.image_data_by_name("dir")
        computed.append((time.perf_counter() - start) * 1000.0)
        mapped.append(_milliseconds(lambda: le_imgproc.to_display(direction)))
        direct.append(_milliseconds(lambda: le_imgproc.direction_to_display(gx, gy)))
    return [
        ("compute the float64 direction", statistics.median(computed)),
        ("map it to 8 bit (to_display)", statistics.median(mapped)),
        ("direction_to_display of gx and gy", statistics.median(direct)),
    ]


def _answered(handler: RequestHandler, header: dict[str, object]) -> int:
    """Ask a request and write its header as JSON, as a host does.

    :param handler: The handler to ask.
    :param header: The request's header.
    :return: The bytes of the answer's buffers.
    :raises RuntimeError: If it is not answered with ``ok``.
    """
    reply, buffers = handler.handle(header)
    json.dumps(reply, allow_nan=False)
    if reply["status"] != "ok":
        raise RuntimeError(reply["error"])
    return sum(buffer.nbytes for buffer in buffers)


def measure_views(
    image: NDArray[np.uint8], repeats: int
) -> list[tuple[str, float, float, int]]:
    """Time the requests of the quality views and of the image analysis.

    :param image: The gray image.
    :param repeats: How many times each request runs with the gradient kept.
    :return: Per request its name, the milliseconds of the first one, which
        computes the gradient, the median of the further ones and the bytes of
        the answer.
    """
    session = Session()
    session.load_image(image)
    lines = session.detect()
    longest = int(np.hypot(*(lines[:, 2:4] - lines[:, :2]).T).argmax())
    length = float(np.hypot(*(lines[longest, 2:4] - lines[longest, :2])))
    surface: dict[str, object] = {"op": "surface", "line": longest}
    requests: list[tuple[str, dict[str, object]]] = [
        ("arrows", {"op": "arrows"}),
        (f"surface 41, line of {length:.0f} px", {**surface, "samples": 41}),
        (f"surface 101, line of {length:.0f} px", {**surface, "samples": 101}),
        ("suggest_profile", {"op": "suggest_profile"}),
    ]
    handler = RequestHandler(session)
    measured = []
    for name, header in requests:
        # another image drops the kept gradient
        session.load_image(image)
        session.detect()
        first = _milliseconds(lambda: _answered(handler, header))
        times = []
        for _ in range(repeats):
            times.append(_milliseconds(lambda: _answered(handler, header)))
        size = _answered(handler, header)
        measured.append((name, first, statistics.median(times), size))
    return measured


class _Scattered(Tool):
    """Put lines scattered over the image in place of the detected ones."""

    name = "Scattered lines"

    def run(self, view: ToolView) -> Lines:
        random = np.random.default_rng(2)
        count = EVALUATED[0]
        start = random.uniform((0, 0), SIZE, (count, 2))
        angle = random.uniform(0, 2 * np.pi, count)
        length = random.uniform(20, 200, count)
        across = np.column_stack([np.cos(angle), np.sin(angle)]) * length[:, None]
        return Lines(np.hstack([start, start + across]))


def evaluated_session(image: NDArray[np.uint8]) -> Session:
    """Open a session with :data:`EVALUATED` lines and truth lines.

    :param image: The gray image.
    :return: The session; each truth line lies half a pixel beside a line.
    """
    session = Session()
    session.load_image(image)
    session.detect()
    session.add_tool(_Scattered)
    session.run_tool(_Scattered.name)
    lines = session.lines
    assert lines is not None
    count, truth = EVALUATED
    near = lines[:: count // truth]
    rows = near[:, :4] + 0.5 * near[:, [4, 5, 4, 5]]
    text = "".join(",".join(map(repr, row)) + "\n" for row in rows.tolist())
    session.load_ground_truth(text)
    return session


def measure_evaluation(
    image: NDArray[np.uint8], repeats: int
) -> list[tuple[str, float, float]]:
    """Time the evaluation requests and the library calls they are made of.

    :param image: The gray image.
    :param repeats: How many times each way runs.
    :return: Per request its name and the median milliseconds of the bare
        library calls and of the request.
    """
    session = evaluated_session(image)
    lines, truth = session.lines, session.ground_truth
    assert lines is not None and truth is not None
    handler = RequestHandler(session)

    def scores() -> None:
        measure = le_algorithm.AccuracyMeasure_f64(5.0)
        measure.match_rows(lines, truth)
        measure.evaluate_rows(lines, truth)
        measure.structural_ap_rows(lines, truth)

    def matches() -> None:
        le_algorithm.match_ground_truth(truth, lines)

    measured = []
    for name, bare in (("evaluate", scores), ("match_ground_truth", matches)):
        header: dict[str, object] = {"op": name}
        bare_times = []
        request_times = []
        for _ in range(repeats):
            bare_times.append(_milliseconds(bare))
            request_times.append(_milliseconds(lambda: _answered(handler, header)))
        medians = statistics.median(bare_times), statistics.median(request_times)
        measured.append((name, *medians))
    return measured


def _ask(handler: RequestHandler, header: dict[str, object]) -> dict[str, object]:
    """Ask a request and give its answer's header.

    :raises RuntimeError: If it is not answered with ``ok``.
    """
    reply, _ = handler.handle(header)
    if reply["status"] != "ok":
        raise RuntimeError(reply["error"])
    return reply


def _finished(handler: RequestHandler, header: dict[str, object]) -> float:
    """Start a job and wait for its end.

    :return: The milliseconds from the request to the end.
    """
    start = time.perf_counter()
    _ask(handler, header)
    while _ask(handler, {"op": "job", "have": 10_000})["state"] == "running":
        time.sleep(0.005)
    return (time.perf_counter() - start) * 1000.0


def measure_layers(image: NDArray[np.uint8], repeats: int) -> list[tuple[str, float]]:
    """Time the layers of ``LsdFBW`` that the README compares.

    :param image: The gray image.
    :param repeats: How many times each layer is read, each after a new detection.
    :return: Per layer its name and its median milliseconds.
    """
    session = Session("LsdFBW")
    session.load_image(image)
    measured = []
    for layer in ("th_dir", "mag"):
        times = []
        for _ in range(repeats):
            # a detection drops the layers the one before has made
            session.detect()
            times.append(_milliseconds(lambda: session.layer_image(layer)))
        measured.append((f"LsdFBW, layer {layer}", statistics.median(times)))
    return measured


def measure_graph(path: Path, repeats: int) -> tuple[int, float]:
    """Time the ``line_graph`` request on a photo, with ``LsdEL``.

    :param path: The photo.
    :param repeats: How many times the request runs.
    :return: The number of lines and the median milliseconds.
    """
    session = Session("LsdEL")
    session.load_image(path.read_bytes())
    lines = session.detect()
    handler = RequestHandler(session)
    times = []
    for _ in range(repeats):
        # a detection drops the graph
        session.detect()
        times.append(_milliseconds(lambda: _answered(handler, {"op": "line_graph"})))
    return len(lines), statistics.median(times)


def measure_jobs(image: NDArray[np.uint8], repeats: int) -> list[tuple[str, float]]:
    """Time what the tab ``Compare`` of the front end asks for.

    :param image: The gray image.
    :param repeats: How many times a ``detect``, a ``line_graph`` and a layer run.
    :return: Per measured thing its name and its median milliseconds; the
        comparison and the search run once.
    """
    session = Session("LsdEL")
    session.load_image(image)
    lines = session.detect()
    long = lines[np.hypot(*(lines[:, 2:4] - lines[:, :2]).T) >= 20, :4]
    session.load_ground_truth(
        "".join(",".join(map(repr, row)) + "\n" for row in long.tolist())
    )
    handler = RequestHandler(session)
    names = [name for name in DETECTORS if " " not in name]
    candidates = [{"detector": name} for name in names]
    jobs: list[tuple[str, dict[str, object]]] = [
        ("", {}),
        (
            "a comparison",
            {"op": "start_comparison", "candidates": candidates, "repeats": 100},
        ),
        ("a search", {"op": "start_search", "samples": 100_000}),
    ]

    def median(header: dict[str, object]) -> float:
        return statistics.median(
            _milliseconds(lambda: _answered(handler, header)) for _ in range(repeats)
        )

    measured = []
    for running, start in jobs:
        if running:
            _ask(handler, start)
        took = median({"op": "detect"})
        if running:
            if _ask(handler, {"op": "job", "have": 10_000})["state"] != "running":
                raise RuntimeError(f"{running} ended while detect was timed")
            _ask(handler, {"op": "cancel_job"})
            while _ask(handler, {"op": "job", "have": 10_000})["state"] == "running":
                time.sleep(0.005)
        label = f"detect, while {running} runs" if running else "detect, alone"
        measured.append((label, took))
    nodes = len(session.line_graph().types)
    measured.append((f"line_graph, {nodes} nodes", median({"op": "line_graph"})))
    layer: dict[str, object] = {"op": "layer_image", "layer": "edge_segments"}
    measured.append(("layer_image of edge_segments", median(layer)))
    measured.append(
        (
            f"comparison of {len(names)} detectors",
            _finished(handler, {"op": "start_comparison", "candidates": candidates}),
        )
    )
    measured.append(
        (
            "search of 100 configurations",
            _finished(handler, {"op": "start_search", "samples": 100}),
        )
    )
    return measured


def main(argv: Sequence[str] | None = None) -> int:
    """Measure the detectors and the other requests and write their tables.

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
        f"{'detector':<17} {'lines':>6} {'bare ms':>8} {'request ms':>10} "
        f"{'ratio':>6}\n"
    )
    for name in DETECTORS:
        lines, bare, request = measure(name, image, args.repeats)
        sys.stdout.write(
            f"{name:<17} {lines:>6} {bare:>8.1f} {request:>10.1f} "
            f"{request / bare:>6.2f}\n"
        )
    sys.stdout.write(
        f"\n{'detector, layer dir':<20} {'bare ms':>8} {'before ms':>9} "
        f"{'ratio':>6} {'now ms':>7} {'ratio':>6} {'mag ms':>7} {'ratio':>6}\n"
    )
    for name in DIRECTION_DETECTORS:
        with _float_direction():
            _, bare_before, before = measure(name, image, args.repeats, "dir")
        _, bare_now, now = measure(name, image, args.repeats, "dir")
        _, bare_mag, mag = measure(name, image, args.repeats)
        sys.stdout.write(
            f"{name:<20} {bare_now:>8.1f} {before:>9.1f} "
            f"{before / bare_before:>6.2f} {now:>7.1f} {now / bare_now:>6.2f} "
            f"{mag:>7.1f} {mag / bare_mag:>6.2f}\n"
        )
    sys.stdout.write(f"\n{'direction alone':<34} {'ms':>7}\n")
    for name, took in measure_direction_steps(image, args.repeats):
        sys.stdout.write(f"{name:<34} {took:>7.1f}\n")
    sys.stdout.write(
        f"\n{'request':<30} {'first ms':>8} {'median ms':>9} {'bytes':>9}\n"
    )
    for name, first, median, size in measure_views(image, args.repeats):
        sys.stdout.write(f"{name:<30} {first:>8.1f} {median:>9.1f} {size:>9}\n")
    sys.stdout.write(
        f"\n{EVALUATED[0]} lines, {EVALUATED[1]} truth lines\n"
        f"{'request':<30} {'bare ms':>8} {'request ms':>10} {'ratio':>6}\n"
    )
    for name, bare, request in measure_evaluation(image, args.repeats):
        sys.stdout.write(
            f"{name:<30} {bare:>8.1f} {request:>10.1f} {request / bare:>6.2f}\n"
        )
    sys.stdout.write(f"\n{'comparison, search and graph':<42} {'ms':>9}\n")
    for name, took in measure_jobs(image, args.repeats):
        sys.stdout.write(f"{name:<42} {took:>9.1f}\n")
    sys.stdout.write(f"\n{'layer and photo':<42} {'ms':>9}\n")
    for name, took in measure_layers(image, args.repeats):
        sys.stdout.write(f"{name:<42} {took:>9.1f}\n")
    count, took = measure_graph(WINDMILL, args.repeats)
    sys.stdout.write(
        f"{f'line_graph of {WINDMILL.name}, {count} lines':<42} {took:>9.1f}\n"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
