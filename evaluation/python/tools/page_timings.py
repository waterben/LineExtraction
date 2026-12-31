#!/usr/bin/env python3
"""Time the Line Analyzer's page, from a person's action to the drawn answer.

Starts the analyzer's server and a headless Chromium on this machine. Each action
is done and timed by a script inside the page, from the event a person would cause
until the page states the answer and the next frame is painted, so the times hold
no round trips of Playwright.

Usage, from the repository's root::

    python3 -m tools.ci.targets run "BAZEL_FLAGS=--compilation_mode=opt" bindings-env
    PYTHONPATH=python uv run python -m evaluation.python.tools.page_timings

``--only`` picks parts: ``detect`` (the Detect button), ``click`` (a line of the
table to its profile and its surface), ``actions`` (a changed parameter,
"Optimize position" and an evaluation, on the full page and in the example web
app), ``tools`` (the largest results a tool can show, and panning with the most
marks) and ``pair`` (two pictures:
load, match, 3D lines; needs ``--scenes``, the folder that
``tools/scripts/setup_mdb_dataset.sh --resolution Q`` fills).

The numbers of ``python/lsfm_analyzer/README.md`` and of
``docs/results/stereo-lines.md`` come from this tool.
"""

from __future__ import annotations

import argparse
import base64
import importlib.util
import io
import statistics
import sys
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from lsfm_analyzer import Marks, Picture, Plot, Series, Session, Table, Tool, ToolView
from lsfm_analyzer.server import BackgroundServer
from PIL import Image
from playwright.sync_api import Browser, ElementHandle, Locator, Page, sync_playwright

_ROOT = Path(__file__).resolve().parents[3]

#: Parts that can be measured.
PARTS = ("detect", "click", "actions", "tools", "pair")

#: The scenes of the pair's table.
_SCENES = ("Motorcycle", "Piano", "Adirondack")

_TIMEOUT = 120_000


def _part(holder: Page | Locator, name: str) -> Locator:
    return holder.locator(f'[data-testid="{name}"]')


def _handle(locator: Locator) -> ElementHandle:
    return locator.element_handle()


#: Do something in the page and give the milliseconds until ``done`` holds and the
#: frame that shows it is painted. ``act`` and ``done`` are JavaScript functions of
#: their argument.
_TIMED = """async ([first, second]) => {
    const start = performance.now();
    (%s)(first);
    while (!(%s)(second)) await new Promise(r => setTimeout(r, 1));
    await new Promise(r => requestAnimationFrame(() => setTimeout(r, 0)));
    return performance.now() - start;
}"""


def _timed(page: Page, act: str, first: object, done: str, second: object) -> float:
    """Do an action inside the page and wait until the page answers it.

    :param act: A JavaScript function of ``first``.
    :param done: A JavaScript function of ``second`` that is true once the answer
        is drawn. It must not hold before the action.
    :return: The milliseconds.
    """
    return float(page.evaluate(_TIMED % (act, done), [first, second]))


#: Press a button, or a row of the table.
_CLICK = "element => element.click()"

#: Enter a value into a control, as a person who leaves it does.
_ENTER = """([field, value]) => {
    field.value = value;
    field.dispatchEvent(new Event('input', {bubbles: true}));
    field.dispatchEvent(new Event('change', {bubbles: true}));
}"""

#: Choose files in a file control, each given as a name, a type and base64.
_CHOOSE = """chosen => {
    for (const [field, name, type, data] of chosen) {
        const bytes = Uint8Array.from(atob(data), c => c.charCodeAt(0));
        const transfer = new DataTransfer();
        transfer.items.add(new File([bytes], name, {type}));
        field.files = transfer.files;
        field.dispatchEvent(new Event('change', {bubbles: true}));
    }
}"""


def _file(field: Locator, name: str, content: bytes) -> list[object]:
    kind = "text/csv" if name.endswith(".csv") else "image/png"
    return [_handle(field), name, kind, base64.b64encode(content).decode("ascii")]


#: True once the counted attribute has another value and nothing is awaited.
_REDRAWN = """([counter, name, before, holders]) => counter.getAttribute(name) !== before
    && holders.every(h => h.dataset.busy !== 'true')"""

#: True once nothing is awaited.
_IDLE = "holders => holders.every(h => h.dataset.busy !== 'true')"


@dataclass(frozen=True)
class _Lines:
    """What tells that a front end has drawn other lines.

    :param counter: The element and ``attribute`` that change with them: the
        status of the full page counts the drawings, the lines view of the parts
        only states how many lines it has.
    :param holders: The elements whose ``data-busy`` tells what is awaited.
    """

    counter: ElementHandle
    attribute: str
    holders: list[ElementHandle]

    def count(self) -> str:
        return str(self.counter.get_attribute("data-count"))


def _page_lines(page: Page) -> _Lines:
    status = _handle(_part(page, "status"))
    return _Lines(status, "data-generation", [status])


def _parts_lines(page: Page) -> _Lines:
    hosts = ("lines", "table", "detector", "tools", "evaluation")
    return _Lines(
        _handle(page.locator("lsfm-lines [data-testid='canvas']")),
        "data-count",
        [_handle(page.locator(f"lsfm-{name}")) for name in hosts],
    )


def _redraw(page: Page, lines: _Lines, act: str, argument: object) -> float:
    """Time an action that ends with another set of lines drawn."""
    before = lines.counter.get_attribute(lines.attribute)
    watched = [lines.counter, lines.attribute, before, lines.holders]
    return _timed(page, act, argument, _REDRAWN, watched)


def _press(page: Page, lines: _Lines, button: Locator) -> float:
    button.wait_for()
    return _redraw(page, lines, _CLICK, _handle(button))


def _enter(page: Page, lines: _Lines, field: Locator, value: str) -> float:
    return _redraw(page, lines, _ENTER, [_handle(field), value])


def _settled(page: Page, lines: _Lines) -> None:
    page.wait_for_function(_IDLE, arg=lines.holders, timeout=_TIMEOUT)


def _png(pixels: np.ndarray) -> bytes:
    stream = io.BytesIO()
    Image.fromarray(pixels).save(stream, format="PNG")
    return stream.getvalue()


def _windmill(tiles: int = 1) -> np.ndarray:
    pixels = np.asarray(Image.open(_ROOT / "resources" / "windmill.jpg").convert("L"))
    return np.tile(pixels, (tiles, tiles))


@contextmanager
def _page(browser: Browser, url: str) -> Iterator[Page]:
    context = browser.new_context(viewport={"width": 1300, "height": 950})
    page = context.new_page()
    page.set_default_timeout(_TIMEOUT)
    errors: list[str] = []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.goto(url)
    yield page
    context.close()
    if errors:
        raise RuntimeError("; ".join(errors))


def _load(page: Page, pixels: np.ndarray) -> _Lines:
    """Load an image into the page and wait for its lines."""
    lines = _page_lines(page)
    chosen = [_file(_part(page, "file"), "image.png", _png(pixels))]
    _redraw(page, lines, _CHOOSE, chosen)
    return lines


def _row(values: list[object]) -> str:
    return f"| {' | '.join(str(value) for value in values)} |"


def _ms(times: list[float]) -> str:
    return f"{statistics.median(times):.0f} ms"


def measure_detect(browser: Browser, url: str, repeats: int) -> None:
    """Time the Detect button with ``LsdEL`` and a blur of 0.6."""
    print("\n| Image | Lines | Detect to drawn |\n| --- | ---: | ---: |")
    for name, tiles in (("windmill", 1), ("windmill 4 x 4", 4)):
        with _page(browser, url) as page:
            lines = _load(page, _windmill(tiles))
            _part(page, "detector").select_option("LsdEL")
            _settled(page, lines)
            _enter(page, lines, _part(page, "blur"), "0.6")
            button = _part(page, "detect")
            times = [_press(page, lines, button) for _ in range(repeats)]
            print(_row([name, lines.count(), _ms(times)]))


def measure_click(browser: Browser, url: str, repeats: int) -> None:
    """Time a click on a line of the table to its profile and its surface."""
    print("\n| Image | Lines | Profile | Surface |\n| --- | ---: | ---: | ---: |")
    drawn = "([plot, line]) => plot.dataset.line === line"
    for name, tiles in (("windmill", 1), ("windmill 4 x 4", 4)):
        with _page(browser, url) as page:
            lines = _load(page, _windmill(tiles))
            found = []
            for view in ("profile", "surface"):
                _part(page, f"show-{view}").click()
                plot = _handle(_part(page, view))
                rows = page.locator('[data-testid="row"]')
                times = []
                # another line each time, or it would be drawn already
                for click in range(repeats):
                    row = rows.nth(click % 10)
                    line = row.get_attribute("data-line")
                    times.append(
                        _timed(page, _CLICK, _handle(row), drawn, [plot, line])
                    )
                found.append(_ms(times))
            print(_row([name, lines.count(), *found]))


def _truth(session: Session, count: int = 100) -> bytes:
    """The first ``count`` lines of a session, as a ground truth file."""
    lines = session.detect()[:count, :4] + 0.5
    text = "".join(",".join(map(repr, row)) + "\n" for row in lines.tolist())
    return text.encode("ascii")


@contextmanager
def _example_app() -> Iterator[tuple[Session, str]]:
    """Serve ``examples/web_app`` on a new session."""
    spec = importlib.util.spec_from_file_location(
        "lsfm_example_app", _ROOT / "examples" / "web_app" / "app.py"
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    session = Session()
    with module.serve(session) as url:
        yield session, url


def _actions(
    page: Page, pixels: np.ndarray, panels: bool, repeats: int
) -> tuple[str, list[str]]:
    """Time the three actions on the full page or in the example web app."""
    detector = page.locator("lsfm-detector") if panels else page
    tools = page.locator("lsfm-tools") if panels else page
    evaluation = page.locator("lsfm-evaluation") if panels else page
    if panels:
        lines = _parts_lines(page)
        file = page.locator("lsfm-lines [data-testid='file']")
    else:
        lines = _page_lines(page)
        file = _part(page, "file")
    chosen = [_file(file, "image.png", _png(pixels))]
    _redraw(page, lines, _CHOOSE, chosen)
    _settled(page, lines)
    count = lines.count()

    field = _part(detector, "param-edge_min_pixels")
    first = field.input_value()
    changed = [
        _enter(page, lines, field, "30" if turn % 2 == 0 else first)
        for turn in range(repeats)
    ]
    if field.input_value() != first:
        _enter(page, lines, field, first)

    session = Session()
    session.load_image(pixels)
    truth = _truth(session)

    if not panels:
        _part(page, "tab-lines").click()
    tool = tools.locator('[data-tool="Optimize position"]')
    if not panels:
        tool.locator("summary").click()
    # a step keeps the number of lines, so no count changes: it is drawn once
    # Undo can take it back and nothing is awaited
    stepped = (
        "([undo, all]) => !undo.disabled && all.every(h => h.dataset.busy !== 'true')"
    )
    undone = (
        "([undo, all]) => undo.disabled && all.every(h => h.dataset.busy !== 'true')"
    )
    optimized = []
    for _ in range(repeats):
        run = _handle(_part(tool, "run"))
        undo = _handle(_part(tools if panels else page, "undo"))
        state = [undo, lines.holders]
        optimized.append(_timed(page, _CLICK, run, stepped, state))
        _timed(page, _CLICK, undo, undone, state)

    if not panels:
        _part(page, "tab-evaluate").click()
    scored = []
    shown = "scores => !scores.hidden"
    scores = _handle(_part(evaluation, "scores"))
    clear = _part(evaluation, "truth-clear")
    for _ in range(repeats):
        chosen = [_file(_part(evaluation, "truth-file"), "truth.csv", truth)]
        page.evaluate(_CHOOSE, chosen)
        # the button is enabled once the lines of the file are loaded
        page.wait_for_function("button => !button.disabled", arg=_handle(clear))
        _settled(page, lines)
        button = _handle(_part(evaluation, "evaluate"))
        scored.append(_timed(page, _CLICK, button, shown, scores))
        clear.click()
        page.wait_for_function("scores => scores.hidden", arg=scores)
        page.wait_for_function("button => button.disabled", arg=_handle(clear))

    return count, [_ms(changed), _ms(optimized), _ms(scored)]


def measure_actions(browser: Browser, url: str, repeats: int) -> None:
    """Time a changed parameter, "Optimize position" and an evaluation."""
    names = (
        "A changed `edge_min_pixels`, detected again",
        "`Optimize position` on all lines",
        "**Evaluate** against 100 truth lines",
    )
    print("\n| Action | Lines | Full page | Panels |\n| --- | ---: | ---: | ---: |")
    for tiles in (1, 4):
        pixels = _windmill(tiles)
        with _page(browser, url) as page:
            count, full = _actions(page, pixels, False, repeats)
        with _example_app() as (_, app), _page(browser, app) as page:
            _, panels = _actions(page, pixels, True, repeats)
        for name, one, other in zip(names, full, panels):
            print(_row([name, count, one, other]))


class _Table(Tool):
    name = "Large table"

    def run(self, view: ToolView) -> list[Table]:
        values = np.arange(50_000, dtype=np.float64)
        return [Table({key: values for key in "abcd"})]


class _Plot(Tool):
    name = "Large plot"

    def run(self, view: ToolView) -> list[Plot]:
        x = np.arange(100_000, dtype=np.float64)
        return [Plot(Series(x, np.sin(x / 500)))]


class _Picture(Tool):
    name = "Large picture"

    def run(self, view: ToolView) -> list[Picture]:
        ramp = np.arange(4096, dtype=np.uint16) % 256
        return [Picture(np.tile(ramp.astype(np.uint8), (4096, 1)))]


class _Marks(Tool):
    name = "Many marks"

    def run(self, view: ToolView) -> list[Marks]:
        random = np.random.default_rng(1)
        height, width = view.image.shape[:2]
        start = random.uniform((0, 0), (width, height), (100_000, 2))
        segments = np.hstack([start, start + random.uniform(-5, 5, (100_000, 2))])
        return [Marks(segments=segments)]


#: Records when each frame is drawn, and when the marks are drawn anew.
_RECORD = """marks => {
  const seen = window.lsfmFrames = { frames: [], marks, run: true };
  const frame = () => {
    seen.frames.push([performance.now(), marks.style.transform === ""]);
    if (seen.run) requestAnimationFrame(frame);
  };
  requestAnimationFrame(frame);
}"""

#: Pointer moves of one drag.
_MOVES = 60


def measure_pan(page: Page) -> tuple[float, float]:
    """Drag the image with the marks that are shown, and let the view rest.

    :param page: A page that shows the marks of a tool.
    :return: The median milliseconds of a frame while dragging, and those of the
        frame that draws the marks anew once the view rests.
    """
    box = _part(page, "tool-marks").bounding_box()
    assert box is not None
    x, y = box["x"] + box["width"] / 2, box["y"] + box["height"] / 2
    page.mouse.move(x, y)
    page.mouse.down()
    page.evaluate(_RECORD, _handle(_part(page, "tool-marks")))
    for step in range(_MOVES):
        page.mouse.move(x + 2 * (step % 30), y + step % 30)
    dragged = page.evaluate("() => window.lsfmFrames.frames.length")
    page.mouse.up()
    # the marks are moved while the view changes, and drawn anew after its rest
    page.wait_for_function("() => window.lsfmFrames.marks.style.transform === ''")
    page.evaluate(
        "() => new Promise(done => requestAnimationFrame(() => "
        "requestAnimationFrame(done)))"
    )
    frames = page.evaluate(
        "() => { window.lsfmFrames.run = false; return window.lsfmFrames.frames; }"
    )
    steps = [later[0] - earlier[0] for earlier, later in zip(frames, frames[1:])]
    during = steps[: max(dragged - 1, 1)]
    redraw = next(i for i in range(max(dragged - 1, 0), len(steps)) if frames[i + 1][1])
    return statistics.median(during), max(steps[redraw : redraw + 2])


#: A tool, the element that shows its result and how the README names it.
_LARGEST = (
    (_Table, "result-table", "A table of 50,000 rows and 4 columns"),
    (_Plot, "result-plot", "A plot of one line series of 100,000 points"),
    (_Picture, "result-picture", "A picture of 4096 x 4096 gray values"),
    (_Marks, "result-marks", "Marks of 100,000 segments"),
)


def measure_tools(browser: Browser, repeats: int) -> None:
    """Time a tool from "Run" to the drawn result, at the largest it can show."""
    session = Session()
    for tool, _, _ in _LARGEST:
        session.add_tool(tool)
    print("\n| Result | Page |\n| --- | ---: |")
    pans: list[tuple[float, float]] = []
    with BackgroundServer(port=0, session=session) as server:
        for tool, element, label in _LARGEST:
            times = []
            for _ in range(repeats):
                with _page(browser, server.page_url) as page:
                    _load(page, _windmill())
                    _part(page, "tab-tools").click()
                    box = page.locator(f'[data-testid="tool"][data-tool="{tool.name}"]')
                    # a tool with many values is folded, and has a summary to open
                    if box.locator("summary").count():
                        if box.get_attribute("open") is None:
                            box.locator("summary").first.click()
                    shown = "([box, name]) => box.querySelector(name) !== null"
                    times.append(
                        _timed(
                            page,
                            _CLICK,
                            _handle(_part(box, "run")),
                            shown,
                            [_handle(box), f'[data-testid="{element}"]'],
                        )
                    )
                    if tool is _Marks:
                        pans.append(measure_pan(page))
            print(_row([label, _ms(times)]))
    frame, redraw = (statistics.median(part) for part in zip(*pans))
    print(
        f"\nPanning with the marks: {frame:.0f} ms a frame; "
        f"they are drawn anew in {redraw:.0f} ms once the view rests."
    )


def measure_pair(browser: Browser, url: str, scenes: Path, repeats: int) -> None:
    """Time choosing two pictures, "Match" with ``stereo`` and "Reconstruct"."""
    print(
        "\n| Scene | Lines of both | Matches | 3D lines | Load, s "
        "| Match, s | Reconstruct, s |\n"
        "| --- | --- | ---: | ---: | ---: | ---: | ---: |"
    )
    for scene in _SCENES:
        folder = scenes / scene
        times: list[tuple[float, float, float]] = []
        for _ in range(repeats):
            with _page(browser, url) as page:
                matches = page.locator("lsfm-matches")
                space = page.locator("lsfm-lines3d")
                pictures = _handle(_part(page, "pictures"))
                _part(page, "calib").set_input_files(folder / "calib.txt")

                chosen = [
                    _file(
                        _part(page, f"drop-{side}"),
                        f"{side}.png",
                        (folder / name).read_bytes(),
                    )
                    for side, name in (("left", "im0.png"), ("right", "im1.png"))
                ]
                button = _handle(_part(page, "match"))
                load = _timed(
                    page,
                    _CHOOSE,
                    chosen,
                    "([p, b]) => Boolean(p.dataset.lines) && !b.disabled",
                    [pictures, button],
                )
                _part(page, "matcher").select_option("stereo")
                busy = [_handle(matches), _handle(space)]
                settled = "els => els.every(e => e.dataset.busy === 'false')"
                page.wait_for_function(settled, arg=busy)
                match = _timed(
                    page,
                    _CLICK,
                    button,
                    "([p, els]) => p.dataset.links > 0"
                    " && els.every(e => e.dataset.busy === 'false')",
                    [pictures, busy],
                )
                plot = _handle(_part(page, "space"))
                reconstruct = _timed(
                    page,
                    _CLICK,
                    _handle(_part(page, "reconstruct")),
                    "([p, els]) => p.dataset.lines > 0"
                    " && els.every(e => e.dataset.busy === 'false')",
                    [plot, busy],
                )
                times.append((load, match, reconstruct))
                sides = str(_part(page, "pictures").get_attribute("data-lines"))
                links = _part(page, "pictures").get_attribute("data-links")
                lines3d = _part(page, "space").get_attribute("data-lines")
        medians = [f"{statistics.median(part) / 1000:.2f}" for part in zip(*times)]
        print(_row([scene, sides, links, lines3d, *medians]))


def main() -> int:
    """Parse the arguments and print a table per part."""
    parser = argparse.ArgumentParser(description=(__doc__ or "").splitlines()[0])
    parser.add_argument("--only", nargs="+", choices=PARTS, default=None)
    parser.add_argument("--repeats", type=int, default=3, help="runs of each action")
    parser.add_argument("--scenes", type=Path, help="Middlebury scene folders")
    args = parser.parse_args()
    parts = args.only or [p for p in PARTS if p != "pair" or args.scenes]
    if "pair" in parts and args.scenes is None:
        parser.error("the part 'pair' needs --scenes")
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(args=["--enable-unsafe-swiftshader"])
        with BackgroundServer(port=0) as server:
            if "detect" in parts:
                measure_detect(browser, server.page_url, args.repeats)
            if "click" in parts:
                measure_click(browser, server.page_url, max(args.repeats, 20))
            if "actions" in parts:
                measure_actions(browser, server.page_url, max(args.repeats, 10))
            if "pair" in parts:
                url = f"{server.url}pair#token={server.token}"
                measure_pair(browser, url, args.scenes, args.repeats)
        if "tools" in parts:
            measure_tools(browser, args.repeats)
        browser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
