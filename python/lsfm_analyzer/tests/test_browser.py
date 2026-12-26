"""Tests of the front end in a real browser, against the real server.

They need a Chromium that Playwright finds and the bindings, so they skip unless
``LSFM_BROWSER_TESTS=1``, which ``make test-browser`` sets; with it a missing
browser or binding is a failure.
"""

from __future__ import annotations

import io
import os
import shutil
import subprocess
import sys
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from numpy.typing import NDArray
from PIL import Image

if os.environ.get("LSFM_BROWSER_TESTS") != "1":
    pytest.skip("LSFM_BROWSER_TESTS=1 runs the browser tests", allow_module_level=True)

from lsfm_analyzer import AnalyzerError, Session, server
from playwright.sync_api import Browser, Page, expect, sync_playwright

_ROOT = Path(__file__).parents[3]
_STATIC = Path(__file__).parents[1] / "static"

#: The size of the drawn test image, width by height.
_WIDTH, _HEIGHT = 320, 240


def _pixels() -> NDArray[np.uint8]:
    """A gray image with a few rectangles, so that there are lines to find."""
    pixels = np.full((_HEIGHT, _WIDTH), 40, dtype=np.uint8)
    pixels[30:200, 40:180] = 200
    pixels[60:120, 210:290] = 130
    pixels[150:220, 220:300] = 235
    return pixels


def _textured() -> NDArray[np.uint8]:
    """The image with a patch of noise, where a pixel differs from its neighbors."""
    pixels = _pixels()
    noise = np.random.default_rng(1).integers(0, 256, size=(30, 60))
    pixels[206:236, 20:80] = noise.astype(np.uint8)
    return pixels


def _png(pixels: NDArray[np.uint8]) -> bytes:
    stream = io.BytesIO()
    Image.fromarray(pixels).save(stream, format="PNG")
    return stream.getvalue()


@pytest.fixture(scope="module")
def running() -> Iterator[server.BackgroundServer]:
    with server.BackgroundServer(port=0) as background:
        yield background


@pytest.fixture(scope="module")
def browser() -> Iterator[Browser]:
    with sync_playwright() as playwright:
        # WebGL in software, where the machine has no GPU
        launched = playwright.chromium.launch(args=["--enable-unsafe-swiftshader"])
        yield launched
        launched.close()


@pytest.fixture
def page(browser: Browser, running: server.BackgroundServer) -> Iterator[Page]:
    """The analyzer's page, which has to get through a test without an error."""
    context = browser.new_context(viewport={"width": 1200, "height": 800})
    opened = context.new_page()
    opened.set_default_timeout(15_000)
    errors: list[str] = []
    opened.on("pageerror", lambda error: errors.append(str(error)))
    opened.on(
        "console",
        lambda message: (
            errors.append(message.text) if message.type == "error" else None
        ),
    )
    opened.goto(running.page_url)
    yield opened
    context.close()
    assert errors == []


def _part(page: Page, name: str) -> Any:
    """An element of the front end, by its test id."""
    return page.locator(f'[data-testid="{name}"]')


def _sent_frames(page: Page) -> list[str]:
    """Load the page again and collect what it sends from now on."""
    sent: list[str] = []
    page.on(
        "websocket",
        lambda socket: socket.on("framesent", lambda frame: sent.append(str(frame))),
    )
    page.reload()
    return sent


def _asked(sent: list[str], op: str) -> int:
    return sum(f'"op":"{op}"' in frame for frame in sent)


def _hold(
    monkeypatch: pytest.MonkeyPatch, name: str, *, fail_first: str = ""
) -> threading.Event:
    """Let the session's method of this name wait until the event is set.

    :param monkeypatch: Restores the method.
    :param name: The method of :class:`Session`.
    :param fail_first: If given, the first call fails with this message.
    :return: The event that lets the calls through.
    """
    release = threading.Event()
    method = getattr(Session, name)
    calls: list[None] = []

    def held(*arguments: Any, **options: Any) -> Any:
        first = not calls
        calls.append(None)
        release.wait(10)
        if first and fail_first:
            raise AnalyzerError(fail_first)
        return method(*arguments, **options)

    monkeypatch.setattr(Session, name, held)
    return release


def _settled(page: Page) -> None:
    """Wait until no request that changes what is shown is unanswered."""
    expect(_part(page, "status")).to_have_attribute("data-busy", "false")


def _upload(page: Page, data: bytes, name: str = "image.png") -> None:
    _part(page, "file").set_input_files(
        {"name": name, "mimeType": "image/png", "buffer": data}
    )


def _load(page: Page, pixels: NDArray[np.uint8] | None = None) -> None:
    """Load an image and wait for its lines to be drawn."""
    before = _part(page, "status").get_attribute("data-generation")
    _upload(page, _png(_pixels() if pixels is None else pixels))
    expect(_part(page, "status")).not_to_have_attribute("data-generation", str(before))
    _settled(page)


def _count(page: Page, lines: int) -> None:
    """Wait until the page states this number of lines."""
    expect(_part(page, "status")).to_have_attribute("data-count", str(lines))


def _wait_for(page: Page, condition: Callable[[], bool]) -> None:
    """Wait for something the browser's events or the server bring about."""
    deadline = time.monotonic() + 10
    while not condition():
        assert time.monotonic() < deadline, "the condition did not come about"
        page.wait_for_timeout(20)


def _session(pixels: NDArray[np.uint8] | None = None) -> Session:
    """A session with the same image and settings as a freshly opened page."""
    session = Session()
    session.load_image(_png(_pixels() if pixels is None else pixels))
    return session


def _shot(page: Page, name: str) -> NDArray[np.int16]:
    """What an element shows, as RGB."""
    shot = _part(page, name).screenshot()
    return np.asarray(Image.open(io.BytesIO(shot)).convert("RGB"), dtype=np.int16)


def _canvas(page: Page) -> NDArray[np.int16]:
    return _shot(page, "canvas")


def _line_pixels(shown: NDArray[np.int16]) -> int:
    """Count the pixels in the color of a line."""
    red, green, blue = shown[..., 0], shown[..., 1], shown[..., 2]
    return int(((red > 200) & (green > 120) & (green < 220) & (blue < 90)).sum())


def _session_of(detector: str) -> Session:
    session = _session()
    session.set_detector(detector)
    return session


def _view(page: Page) -> tuple[float, float, float]:
    """The canvas's view: screen pixels per image pixel and the image's corner."""
    text = _part(page, "canvas").get_attribute("data-view")
    assert text is not None
    scale, left, top = (float(part) for part in text.split(","))
    return scale, left, top


class TestShow:
    def test_a_loaded_image_shows_its_lines(self, page: Page) -> None:
        expected = len(_session().detect())
        assert expected > 4

        _load(page)

        _count(page, expected)
        expect(_part(page, "status")).to_contain_text(f"{expected} lines")
        shown = _canvas(page)
        assert _line_pixels(shown) > 100
        # the image is behind the lines: the gray of its large rectangle
        assert int((np.abs(shown - 200) <= 2).all(axis=-1).sum()) > 1000

    def test_the_view_fits_zooms_about_the_pointer_and_pans(self, page: Page) -> None:
        _load(page)
        box = _part(page, "canvas").bounding_box()
        assert box is not None
        scale, left, top = _view(page)
        fit = min(box["width"] / _WIDTH, box["height"] / _HEIGHT)
        assert scale == pytest.approx(fit, rel=0.01)

        at = (box["width"] * 0.3, box["height"] * 0.6)
        page.mouse.move(box["x"] + at[0], box["y"] + at[1])
        unzoomed = str(_part(page, "canvas").get_attribute("data-view"))
        page.mouse.wheel(0, -400)
        expect(_part(page, "canvas")).not_to_have_attribute("data-view", unzoomed)
        zoomed, zoomed_left, zoomed_top = _view(page)
        assert zoomed > scale
        # the image position under the pointer stays, to the screen pixel that
        # an event's position is rounded to
        for pointer, before, after in (
            (at[0], left, zoomed_left),
            (at[1], top, zoomed_top),
        ):
            assert (pointer - after) / zoomed == pytest.approx(
                (pointer - before) / scale, abs=1 / scale
            )

        page.mouse.down()
        page.mouse.move(box["x"] + at[0] + 50, box["y"] + at[1] - 30, steps=3)
        page.mouse.up()
        panned = (zoomed, zoomed_left + 50, zoomed_top - 30)
        _wait_for(page, lambda: _view(page) == pytest.approx(panned))

        _load(page)

        assert _view(page) == pytest.approx((scale, left, top))

    def test_a_wheel_turn_during_a_drag_stays(self, page: Page) -> None:
        _load(page)
        box = _part(page, "canvas").bounding_box()
        assert box is not None
        x, y = box["x"] + box["width"] / 2, box["y"] + box["height"] / 2
        page.mouse.move(x, y)
        page.mouse.down()
        page.mouse.move(x + 20, y, steps=2)
        dragged = str(_part(page, "canvas").get_attribute("data-view"))
        page.mouse.wheel(0, -400)
        expect(_part(page, "canvas")).not_to_have_attribute("data-view", dragged)
        zoomed, left, top = _view(page)

        page.mouse.move(x + 50, y + 10, steps=3)
        page.mouse.up()

        panned = (zoomed, left + 30, top + 10)
        _wait_for(page, lambda: _view(page) == pytest.approx(panned))

    def test_an_image_can_be_dropped(self, page: Page) -> None:
        expected = len(_session().detect())

        _part(page, "canvas").evaluate(
            """(canvas, bytes) => {
                const data = new DataTransfer();
                data.items.add(new File([new Uint8Array(bytes)], "drop.png"));
                const options = { dataTransfer: data, bubbles: true, composed: true };
                canvas.dispatchEvent(new DragEvent("dragover", options));
                canvas.dispatchEvent(new DragEvent("drop", options));
            }""",
            list(_png(_pixels())),
        )

        _count(page, expected)

    def test_a_file_that_is_no_image_is_reported(self, page: Page) -> None:
        _upload(page, b"no image at all")

        expect(_part(page, "error")).to_contain_text("cannot be decoded")


def _set(page: Page, name: str, value: str) -> None:
    """Enter a value into a control, as a person does, and leave it."""
    _part(page, name).fill(value)
    _part(page, name).press("Enter")


class TestTune:
    def test_a_changed_parameter_and_a_preset_change_the_lines(
        self, page: Page
    ) -> None:
        session = _session()
        _load(page)
        for parameter in session.parameters():
            control = _part(page, f"param-{parameter.name}")
            expect(control).to_have_attribute("title", parameter.description)
            assert float(control.input_value()) == pytest.approx(parameter.value)

        whole = len(session.detect())
        _set(page, "param-edge_min_pixels", "150")
        session.set_parameters({"edge_min_pixels": 150})
        few = len(session.detect())
        assert few != whole
        _count(page, few)

        _part(page, "preset").select_option("accurate")
        session.apply_preset("accurate")
        more = len(session.detect())
        assert more != few
        _count(page, more)
        _settled(page)
        for parameter in session.parameters():
            shown = _part(page, f"param-{parameter.name}").input_value()
            assert float(shown) == pytest.approx(parameter.value)

    def test_another_detector_and_preprocessing(self, page: Page) -> None:
        session = _session()
        _load(page)
        fit = _view(page)[0]
        first = len(session.detect())

        _part(page, "detector").select_option("LsdHoughP")
        session.set_detector("LsdHoughP")
        second = len(session.detect())
        assert second != first
        _count(page, second)
        for parameter in session.parameters():
            expect(_part(page, f"param-{parameter.name}")).to_be_visible()

        _set(page, "scale", "2")
        session.set_preprocessing(scale=2)
        third = len(session.detect())
        assert third != second
        _count(page, third)
        _settled(page)
        # the larger image fills the canvas as the whole one did
        assert _view(page)[0] == pytest.approx(fit / 2)

    def test_the_detect_button_detects_again(self, page: Page) -> None:
        _load(page)
        status = _part(page, "status")
        before = int(str(status.get_attribute("data-generation")))

        _part(page, "detect").click()

        expect(status).to_have_attribute("data-generation", str(before + 1))

    def test_changes_during_a_detection_are_collected(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        _load(page)
        release = threading.Event()
        seen: list[object] = []
        detect = Session.detect

        def held(session: Session) -> NDArray[np.float64]:
            values = {p.name: p.value for p in session.parameters()}
            seen.append(values["edge_min_pixels"])
            release.wait(10)
            return detect(session)

        monkeypatch.setattr(Session, "detect", held)
        sent.clear()

        _part(page, "detect").click()
        for value in ("30", "60", "150"):
            _set(page, "param-edge_min_pixels", value)
        _wait_for(page, lambda: len(seen) == 1)
        assert _asked(sent, "detect") == 1
        release.set()
        _settled(page)

        assert _asked(sent, "detect") == 2
        assert seen == [10, 150]
        session = _session()
        first = len(session.detect())
        session.set_parameters({"edge_min_pixels": 150})
        last = len(session.detect())
        assert last != first
        _count(page, last)

    def test_a_refused_value_is_reported(self, page: Page) -> None:
        _load(page)
        status = _part(page, "status")
        generation = str(status.get_attribute("data-generation"))

        _set(page, "param-edge_min_pixels", "1")

        expect(_part(page, "error")).to_contain_text("edge_min_pixels is from 2")
        expect(_part(page, "param-edge_min_pixels")).to_have_value("10")

        _set(page, "scale", "100")

        expect(_part(page, "error")).to_contain_text("scale is a number from")
        expect(_part(page, "scale")).to_have_value("1")
        _settled(page)
        # nothing changed, so nothing was detected again
        expect(status).to_have_attribute("data-generation", generation)

    def test_typed_and_restored_text_gives_way_to_the_value_in_use(
        self, page: Page
    ) -> None:
        session = _session()
        session.apply_preset("accurate")
        preset = next(
            p.value for p in session.parameters() if p.name == "edge_min_pixels"
        )
        assert preset != 10
        _load(page)
        control = _part(page, "param-edge_min_pixels")
        control.press("End")
        control.press("5")
        control.press("Backspace")
        control.blur()

        _part(page, "preset").select_option("accurate")
        _count(page, len(session.detect()))
        _settled(page)

        expect(control).to_have_value(str(preset))

    def test_a_running_detection_is_shown_as_busy(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        _load(page)
        release = _hold(monkeypatch, "detect")

        _part(page, "detect").click()

        expect(_part(page, "status")).to_have_attribute("data-busy", "true")
        expect(_part(page, "detect")).to_have_text("Detecting...")
        release.set()
        _settled(page)
        expect(_part(page, "detect")).to_have_text("Detect")

    def test_a_failed_detection_is_told_apart(self, page: Page) -> None:
        session = _session()
        lines = session.detect()
        _load(page)
        page.mouse.click(*_middle(page, lines[3]))
        expect(_part(page, "profile")).to_have_attribute("data-line", "3")
        status = _part(page, "status")

        _set(page, "scale", "0.01")

        expect(_part(page, "error")).to_contain_text("a detection needs 3 pixels")
        _settled(page)
        expect(status).to_have_text("Detection failed.")
        assert status.get_attribute("data-count") is None
        expect(_part(page, "row")).to_have_count(0)
        expect(_part(page, "canvas")).to_have_attribute("data-shown", "image")
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "-1")
        assert _part(page, "profile").get_attribute("data-line") is None

        _set(page, "scale", "1")

        _count(page, len(lines))
        expect(_part(page, "error")).to_have_text("")

    def test_an_outdated_detection_error_is_cleared(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        _load(page)
        release = _hold(monkeypatch, "detect", fail_first="it broke")

        _part(page, "detect").click()
        # changed while the detection runs, so another one follows its failure
        _set(page, "param-edge_min_pixels", "150")
        release.set()
        _settled(page)

        session = _session()
        session.set_parameters({"edge_min_pixels": 150})
        _count(page, len(session.detect()))
        expect(_part(page, "error")).to_have_text("")

    def test_parameters_wait_for_a_new_detector(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        _load(page)
        release = _hold(monkeypatch, "set_detector")

        _part(page, "detector").select_option("LsdHoughP")

        expect(_part(page, "param-edge_min_pixels")).to_be_disabled()
        expect(_part(page, "preset")).to_be_disabled()
        release.set()
        _settled(page)
        for parameter in _session_of("LsdHoughP").parameters():
            expect(_part(page, f"param-{parameter.name}")).to_be_enabled()
        expect(_part(page, "preset")).to_be_enabled()

    def test_a_connection_closed_for_size_is_explained(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        _settled(page)
        monkeypatch.setattr(server, "_MAX_REQUEST", 100)

        _upload(page, _png(_pixels()))

        expect(_part(page, "error")).to_contain_text("too large")
        expect(_part(page, "error")).to_contain_text("reload the page")


_OFFSETS = list(range(-5, 6))


def _at(page: Page, x: float, y: float) -> tuple[float, float]:
    """Where the image position (x, y), in pixels, is in the browser's window."""
    box = _part(page, "canvas").bounding_box()
    assert box is not None
    scale, left, top = _view(page)
    return box["x"] + left + (x + 0.5) * scale, box["y"] + top + (y + 0.5) * scale


def _distinct(value: Callable[[int, int], int], y: int) -> tuple[int, int]:
    """A pixel of row ``y`` whose value none of its four neighbors has."""
    for x in range(21, 79):
        around = [value(x - 1, y), value(x + 1, y), value(x, y - 1), value(x, y + 1)]
        if value(x, y) not in around:
            return x, y
    raise AssertionError(f"row {y} has no pixel that differs from its neighbors")


def _middle(page: Page, line: NDArray[np.float64]) -> tuple[float, float]:
    return _at(page, (line[0] + line[2]) / 2, (line[1] + line[3]) / 2)


def _row(page: Page, line: int) -> Any:
    return page.locator(f'[data-testid="row"][data-line="{line}"]')


def _expect_selected(page: Page, line: int, session: Session, layer: str) -> None:
    """The line is marked in image and table, and its profile is drawn."""
    expect(_part(page, "canvas")).to_have_attribute("data-selected", str(line))
    expect(_row(page, line)).to_have_attribute("aria-selected", "true")
    expect(_row(page, line)).to_be_in_viewport()
    profile = _part(page, "profile")
    expect(profile).to_have_attribute("data-line", str(line))
    expect(profile).to_have_attribute("data-layer", layer)
    mean, _ = session.profile(line, _OFFSETS, layer=None if layer == "image" else layer)
    drawn = [float(v) for v in str(profile.get_attribute("data-mean")).split(",")]
    assert drawn == pytest.approx(mean.tolist())
    assert len(np.unique(_shot(page, "profile").reshape(-1, 3), axis=0)) > 2


class TestInspect:
    def test_a_layer_is_shown_and_read_under_the_pointer(self, page: Page) -> None:
        pixels = _textured()
        session = _session(pixels)
        session.detect()
        _load(page, pixels)
        offered = ["image", *(layer.name for layer in session.layers())]
        assert _part(page, "layer").locator("option").all_inner_texts() == offered
        pointer = _part(page, "pointer")
        gray = session.prepared_image
        x, y = _distinct(lambda x, y: int(gray[y, x]), 218)

        page.mouse.move(*_at(page, x, y))
        expect(pointer).to_have_text(f"x {x}  y {y}  image {gray[y, x]}")

        _part(page, "layer").select_option("mag")
        expect(_part(page, "canvas")).to_have_attribute("data-shown", "mag")
        x, y = _distinct(lambda x, y: int(session.layer_value("mag", x, y)), 218)
        page.mouse.move(*_at(page, x, y))
        exact = int(session.layer_value("mag", x, y))
        expect(pointer).to_have_text(f"x {x}  y {y}  mag {exact}")
        # where the magnitude is 0, the colormap is a dark blue
        shown = _canvas(page)
        blue = (np.abs(shown - np.array([0, 0, 128])) <= 2).all(axis=-1)
        assert int(blue.sum()) > 10_000
        assert _line_pixels(shown) > 100

    def test_a_layer_being_fetched_counts_as_busy(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        _load(page)
        release = _hold(monkeypatch, "layer_image")

        _part(page, "layer").select_option("mag")

        expect(_part(page, "status")).to_have_attribute("data-busy", "true")
        expect(_part(page, "canvas")).to_have_attribute("data-shown", "image")
        release.set()
        _settled(page)
        expect(_part(page, "canvas")).to_have_attribute("data-shown", "mag")

    def test_a_layer_stays_while_a_setting_changes(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session()
        before = len(session.detect())
        _load(page)
        _part(page, "layer").select_option("mag")
        _settled(page)
        old = session.layer_value("mag", 39, 29)
        sent.clear()

        _set(page, "blur", "5")

        session.set_preprocessing(blur=5)
        after = len(session.detect())
        assert after != before
        _count(page, after)
        _settled(page)
        expect(_part(page, "canvas")).to_have_attribute("data-shown", "mag")
        expect(_part(page, "layer")).to_have_value("mag")
        new = session.layer_value("mag", 39, 29)
        assert new != old
        page.mouse.move(*_at(page, 39, 29))
        expect(_part(page, "pointer")).to_have_text(f"x 39  y 29  mag {int(new)}")
        # the detection brought the layer, and the image was not looked at
        assert _asked(sent, "layer_image") == 0
        assert _asked(sent, "prepared_image") == 0

    def test_a_layer_the_detector_lacks_gives_way_to_the_image(
        self, page: Page
    ) -> None:
        _load(page)
        _part(page, "layer").select_option("segment_map")
        _settled(page)
        other = _session_of("LsdHoughP")
        count = len(other.detect())
        assert count != len(_session().detect())

        _part(page, "detector").select_option("LsdHoughP")

        _count(page, count)
        expect(_part(page, "layer")).to_have_value("image")
        expect(_part(page, "canvas")).to_have_attribute("data-shown", "image")
        expect(_part(page, "error")).to_have_text("")

    def test_one_pixel_value_is_asked_for_at_a_time(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        session = _session()
        session.detect()
        _load(page)
        _part(page, "layer").select_option("mag")
        expect(_part(page, "canvas")).to_have_attribute("data-shown", "mag")
        _settled(page)
        release = _hold(monkeypatch, "layer_value")

        for x in (10, 20, 30, 40):
            page.mouse.move(*_at(page, x, 100))
        _wait_for(page, lambda: _asked(sent, "layer_value") == 1)
        page.wait_for_timeout(100)
        assert _asked(sent, "layer_value") == 1
        release.set()

        last = int(session.layer_value("mag", 40, 100))
        expect(_part(page, "pointer")).to_have_text(f"x 40  y 100  mag {last}")
        assert _asked(sent, "layer_value") == 2

    def test_a_failed_profile_leaves_none(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        lines = _session().detect()
        _load(page)
        page.mouse.click(*_middle(page, lines[3]))
        profile = _part(page, "profile")
        expect(profile).to_have_attribute("data-line", "3")
        _hold(monkeypatch, "profile", fail_first="no profile today").set()

        _row(page, 7).click()

        expect(_part(page, "error")).to_contain_text("no profile today")
        assert profile.get_attribute("data-line") is None
        assert len(np.unique(_shot(page, "profile").reshape(-1, 3), axis=0)) == 1

    def test_a_line_is_selected_in_either_place(self, page: Page) -> None:
        session = _session()
        lines = session.detect()
        _load(page)

        page.mouse.click(*_middle(page, lines[3]))

        _expect_selected(page, 3, session, "image")
        length = float(np.hypot(*(lines[3, 2:4] - lines[3, :2])))
        expect(_row(page, 3)).to_contain_text(f"{length:.1f}")

        _part(page, "layer").select_option("mag")
        _expect_selected(page, 3, session, "mag")

        _row(page, 7).click()

        _expect_selected(page, 7, session, "mag")
        expect(_row(page, 3)).to_have_attribute("aria-selected", "false")
        shown = _canvas(page)
        box = _part(page, "canvas").bounding_box()
        assert box is not None
        x, y = _middle(page, lines[7])
        near = shown[int(y - box["y"]) - 2 : int(y - box["y"]) + 3]
        near = near[:, int(x - box["x"]) - 2 : int(x - box["x"]) + 3]
        # the selected line has a color of its own
        assert (np.abs(near - np.array([255, 0, 255])) <= 40).all(axis=-1).any()

        page.mouse.click(*_at(page, 5, 5))

        expect(_part(page, "canvas")).to_have_attribute("data-selected", "-1")

    def test_ten_thousand_lines_keep_the_table_small(self, page: Page) -> None:
        pixels = np.full((1100, 1200), 40, dtype=np.uint8)
        for y in range(4, 1100 - 22, 22):
            for x in range(4, 1200 - 22, 22):
                pixels[y : y + 14, x : x + 14] = 200
        count = len(_session(pixels).detect())
        assert count > 10_000

        _load(page, pixels)

        _count(page, count)
        rows = _part(page, "row")
        assert 0 < rows.count() < 100
        _part(page, "table").evaluate("table => table.scrollTo(0, table.scrollHeight)")
        expect(_row(page, count - 1)).to_be_in_viewport()
        assert rows.count() < 100


class TestCompiled:
    def test_an_edited_output_fails_the_check(self, tmp_path: Path) -> None:
        static = tmp_path / "static"
        shutil.copytree(_STATIC, static)

        def check() -> subprocess.CompletedProcess[str]:
            return subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "tools.ci.targets",
                    "run",
                    f"STATIC={static}",
                    "web-check",
                ],
                cwd=_ROOT,
                check=False,
                capture_output=True,
                text=True,
            )

        unchanged = check()
        assert unchanged.returncode == 0, unchanged.stderr
        with (static / "viewer.js").open("a", encoding="utf-8") as script:
            script.write("// edited by hand\n")

        edited = check()

        assert edited.returncode != 0
        assert f"{static}/viewer.js" in edited.stderr


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
