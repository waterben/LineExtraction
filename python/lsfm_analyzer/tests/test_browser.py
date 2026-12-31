"""Tests of the front end in a real browser, against the real server.

They need a Chromium that Playwright finds and the bindings, so they skip unless
``LSFM_BROWSER_TESTS=1``, which ``make test-browser`` sets; with it a missing
browser or binding is a failure.
"""

from __future__ import annotations

import base64
import importlib.util
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

import le_lsd
import numpy as np
import pytest
from numpy.typing import NDArray
from PIL import Image, ImageDraw

if os.environ.get("LSFM_BROWSER_TESTS") != "1":
    pytest.skip("LSFM_BROWSER_TESTS=1 runs the browser tests", allow_module_level=True)

from lsfm_analyzer import (
    AnalyzerError,
    Choice,
    Flag,
    Integer,
    Lines,
    Marks,
    Matches,
    Number,
    Picture,
    Plot,
    Series,
    Pair,
    Session,
    Table,
    Tool,
    ToolResult,
    ToolView,
    compare,
    server,
)
from lsfm_analyzer.views import (
    EvaluationView,
    LineTable,
    LineView,
    MatchesView,
    ProfileView,
    ToolPanel,
)
from lsfm_analyzer.widget import AnalyzerWidget, SessionWidget
from playwright.sync_api import (
    Browser,
    FloatRect,
    Locator,
    Page,
    Playwright,
    expect,
    sync_playwright,
)

#: For what only Chromium has, as its switches to stand for a public address.
_CHROMIUM_ONLY = pytest.mark.skipif(
    os.environ.get("LSFM_BROWSER", "chromium") != "chromium",
    reason="Chromium alone asks before a page reaches this computer",
)

_ROOT = Path(__file__).parents[3]
_STATIC = Path(__file__).parents[1] / "static"

#: What holds a front end: its page, or the element of one view on a page.
_Holder = Page | Locator

#: The script of the example web app.
_EXAMPLE_APP = Path(__file__).parents[3] / "examples" / "web_app" / "app.py"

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
def driver() -> Iterator[Playwright]:
    with sync_playwright() as playwright:
        yield playwright


@pytest.fixture(scope="module")
def browser(
    driver: Playwright, launch: Callable[[Playwright], Browser]
) -> Iterator[Browser]:
    launched = launch(driver)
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


def _part(page: _Holder, name: str) -> Any:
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


def _settled(page: _Holder) -> None:
    """Wait until no request that changes what is shown is unanswered."""
    expect(_part(page, "status")).to_have_attribute("data-busy", "false")


def _upload(page: _Holder, data: bytes, name: str = "image.png") -> None:
    _part(page, "file").set_input_files(
        {"name": name, "mimeType": "image/png", "buffer": data}
    )


def _load(page: Page, pixels: NDArray[np.uint8] | None = None) -> None:
    """Load an image and wait for its lines to be drawn."""
    before = _part(page, "status").get_attribute("data-generation")
    _upload(page, _png(_pixels() if pixels is None else pixels))
    expect(_part(page, "status")).not_to_have_attribute("data-generation", str(before))
    _settled(page)


def _count(page: _Holder, lines: int) -> None:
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


def _shot(page: _Holder, name: str) -> NDArray[np.int16]:
    """What an element shows, as RGB."""
    shot = _part(page, name).screenshot()
    return np.asarray(Image.open(io.BytesIO(shot)).convert("RGB"), dtype=np.int16)


def _canvas(page: _Holder) -> NDArray[np.int16]:
    return _shot(page, "canvas")


def _line_pixels(shown: NDArray[np.int16]) -> int:
    """Count the pixels in the color of a line."""
    red, green, blue = shown[..., 0], shown[..., 1], shown[..., 2]
    return int(((red > 200) & (green > 120) & (green < 220) & (blue < 90)).sum())


#: Whether a canvas has given its graphics context back.
_LOST = "canvas => canvas.getContext('webgl2').isContextLost()"


def _session_of(detector: str) -> Session:
    session = _session()
    session.set_detector(detector)
    return session


def _view(page: _Holder) -> tuple[float, float, float]:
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


def _set(page: _Holder, name: str, value: str) -> None:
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

        expect(_part(page, "error")).to_have_text(
            "LsdCC: edge_min_pixels must be at least 2, not 1"
        )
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
        session = _session_of("LsdHoughP")
        theta = next(p.value for p in session.parameters() if p.name == "hough_theta")
        lines = session.detect()
        _load(page)
        _part(page, "detector").select_option("LsdHoughP")
        _count(page, len(lines))
        _settled(page)
        page.mouse.click(*_middle(page, lines[1]))
        expect(_part(page, "profile")).to_have_attribute("data-line", "1")
        status = _part(page, "status")

        # an angle resolution too fine for the image makes the detector fail
        _set(page, "param-hough_theta", "1e-7")

        expect(_part(page, "error")).to_contain_text("too fine")
        _settled(page)
        expect(status).to_have_text("Detection failed.")
        assert status.get_attribute("data-count") is None
        expect(_part(page, "row")).to_have_count(0)
        expect(_part(page, "canvas")).to_have_attribute("data-shown", "image")
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "-1")
        assert _part(page, "profile").get_attribute("data-line") is None

        _set(page, "param-hough_theta", str(theta))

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


def _colored() -> NDArray[np.uint8]:
    """The image with rectangles that differ in color."""
    pixels = _pixels()
    return np.stack([pixels, pixels // 2, 255 - pixels], axis=-1)


def _choose(page: Page, detector: str, session: Session) -> int:
    """Choose a detector on the page and wait for the lines the session has.

    :return: Their number.
    """
    session.set_detector(detector)
    count = len(session.detect())
    _part(page, "detector").select_option(detector)
    _count(page, count)
    _settled(page)
    return count


class TestDetectors:
    def test_every_detector_of_the_session_is_offered(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        def add(session: Session) -> None:
            session.add_detector("My detector", le_lsd.LsdCP_f64)

        monkeypatch.setattr(server, "_add_installed_detectors", add)
        page.reload()
        session = _session()
        add(session)
        _load(page)

        offered = _part(page, "detector").locator("option").all_inner_texts()

        assert offered == session.detectors
        _choose(page, "My detector", session)

    def test_presets_are_offered_only_where_there_are_some(self, page: Page) -> None:
        session = _session()
        _load(page)
        preset = _part(page, "preset")
        offered = preset.locator("option")

        _choose(page, "LsdHough", session)

        expect(preset).to_be_disabled()
        expect(offered).to_have_count(1)

        _choose(page, "LsdEL QFSt Odd", session)

        expect(preset).to_be_enabled()
        expect(offered).to_have_text(["choose a preset", *session.presets])
        preset.select_option("accurate")
        session.apply_preset("accurate")
        _count(page, len(session.detect()))

    def test_a_color_detector_asks_for_a_color_image(self, page: Page) -> None:
        _load(page)

        _part(page, "detector").select_option("LsdEL RCMG")

        expect(_part(page, "error")).to_contain_text("needs a color image")
        _settled(page)
        expect(_part(page, "status")).to_have_text("Detection failed.")

        _load(page, _colored())

        session = _session(_colored())
        session.set_detector("LsdEL RCMG")
        count = len(session.detect())
        assert count > 4
        _count(page, count)
        expect(_part(page, "error")).to_have_text("")


#: The values of a profile, as the page starts with them.
_PROFILE_VALUES = {
    "detail": 50.0,
    "gap_tolerance": 50.0,
    "min_length": 50.0,
    "precision": 50.0,
    "contrast_factor": 1.0,
    "noise_factor": 1.0,
}

#: The properties of an image that the page states.
_PROPERTIES = ("contrast", "noise_level", "edge_density", "dynamic_range")


def _sliders(page: _Holder) -> dict[str, float]:
    """The values the profile's sliders are at."""
    return {
        name: float(_part(page, f"tune-{name}").input_value())
        for name in _PROFILE_VALUES
    }


def _expect_properties(page: _Holder, session: Session) -> None:
    """Wait until the page states the properties of the session's image."""
    found = session.suggest_profile()
    for name in _PROPERTIES:
        expect(_part(page, f"property-{name}")).to_have_text(
            f"{getattr(found, name):.3f}"
        )


def _expect_parameters(page: _Holder, session: Session) -> None:
    for parameter in session.parameters():
        control = _part(page, f"param-{parameter.name}")
        if parameter.type in ("int", "float"):
            expect(control).to_have_value(re.compile(r".+"))
            assert float(control.input_value()) == pytest.approx(parameter.value)


class TestProfile:
    def test_a_closed_section_asks_for_nothing(self, page: Page) -> None:
        sent = _sent_frames(page)
        _load(page)
        _set(page, "blur", "2")
        _settled(page)

        expect(_part(page, "tune-detail")).to_be_hidden()
        assert _asked(sent, "suggest_profile") == 0

    def test_an_open_section_states_the_image_once(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session(_textured())
        _part(page, "tune-summary").click()
        _settled(page)
        assert _asked(sent, "suggest_profile") == 0  # there is no image yet

        _load(page, _textured())

        _expect_properties(page, session)
        assert _asked(sent, "suggest_profile") == 1
        # a parameter leaves the image as it is, a blur does not
        _set(page, "param-edge_min_pixels", "30")
        _settled(page)
        assert _asked(sent, "suggest_profile") == 1
        _set(page, "blur", "5")
        session.set_preprocessing(blur=5)
        _expect_properties(page, session)
        assert _asked(sent, "suggest_profile") == 2

    def test_auto_from_image_sets_the_sliders_alone(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session(_textured())
        found = session.suggest_profile()
        suggested = {name: getattr(found, name) for name in _PROFILE_VALUES}
        assert suggested != pytest.approx(_PROFILE_VALUES)
        _load(page, _textured())
        _part(page, "tune-summary").click()
        _expect_properties(page, session)
        assert _sliders(page) == _PROFILE_VALUES
        sent.clear()

        _part(page, "tune-auto").click()

        assert _sliders(page) == pytest.approx(suggested)
        page.wait_for_timeout(100)
        assert sent == []

        _part(page, "tune-apply").click()

        _settled(page)
        assert _requests(sent, "apply_profile")[0]["detail"] == suggested["detail"]
        session.apply_profile(**suggested)
        _count(page, len(session.detect()))
        _expect_parameters(page, session)

    def test_a_profile_is_applied_on_request(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session(_textured())
        first = len(session.detect())
        _load(page, _textured())
        _part(page, "tune-summary").click()
        _expect_properties(page, session)
        _settled(page)
        sent.clear()

        _part(page, "tune-detail").fill("95")
        _part(page, "tune-min_length").fill("5")
        _part(page, "tune-contrast_factor").fill("0.5")

        expect(_part(page, "tune-detail-value")).to_have_text("95")
        expect(_part(page, "tune-contrast_factor-value")).to_have_text("0.5")
        page.wait_for_timeout(100)
        assert sent == []

        _part(page, "tune-apply").click()

        session.apply_profile(detail=95, min_length=5, contrast_factor=0.5)
        count = len(session.detect())
        assert count != first
        _count(page, count)
        _settled(page)
        _expect_parameters(page, session)

    def test_reset_puts_the_sliders_back(self, page: Page) -> None:
        sent = _sent_frames(page)
        _load(page)
        _part(page, "tune-summary").click()
        _expect_properties(page, _session())
        _part(page, "tune-precision").fill("5")
        _part(page, "tune-noise_factor").fill("2")
        _settled(page)
        sent.clear()

        _part(page, "tune-reset").click()

        assert _sliders(page) == _PROFILE_VALUES
        page.wait_for_timeout(100)
        assert sent == []

    def test_a_detector_without_a_profile_disables_it(self, page: Page) -> None:
        session = _session()
        _load(page)
        _part(page, "tune-summary").click()
        controls = ("tune-detail", "tune-noise_factor", "tune-apply", "tune-reset")

        _choose(page, "LsdHough", session)

        for name in (*controls, "tune-auto"):
            expect(_part(page, name)).to_be_disabled()

        _choose(page, "LsdEL", session)

        for name in (*controls, "tune-auto"):
            expect(_part(page, name)).to_be_enabled()

    def test_a_failed_analysis_is_not_asked_for_again(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        session = _session()
        _load(page)
        _hold(monkeypatch, "suggest_profile", fail_first="no analysis today").set()

        _part(page, "tune-summary").click()

        expect(_part(page, "error")).to_contain_text("no analysis today")
        _set(page, "param-edge_min_pixels", "30")
        _settled(page)
        assert _asked(sent, "suggest_profile") == 1
        expect(_part(page, "tune-auto")).to_be_disabled()

        _set(page, "blur", "2")

        session.set_preprocessing(blur=2)
        _expect_properties(page, session)
        expect(_part(page, "tune-auto")).to_be_enabled()
        assert _asked(sent, "suggest_profile") == 2

    def test_a_late_analysis_is_not_kept(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = _session(_textured())
        _load(page, _textured())
        release = _hold(monkeypatch, "suggest_profile")
        _part(page, "tune-summary").click()
        expect(_part(page, "status")).to_have_attribute("data-busy", "true")

        _set(page, "blur", "8")
        release.set()
        _settled(page)

        session.set_preprocessing(blur=8)
        _expect_properties(page, session)


def _colored_like(shot: NDArray[np.int16], color: tuple[int, int, int]) -> int:
    """Count the pixels of a screenshot near a color."""
    return int((np.abs(shot - np.array(color)) <= 60).all(axis=-1).sum())


def _inked(
    page: _Holder,
    shot: NDArray[np.int16],
    x: float,
    y: float,
    color: tuple[int, int, int] = (255, 176, 0),
) -> bool:
    """Whether a screenshot of the canvas has a color at a place in the window."""
    box = _part(page, "canvas").bounding_box()
    assert box is not None
    column, row = int(x - box["x"]), int(y - box["y"])
    return bool((np.abs(shot[row, column] - np.array(color)) <= 70).all())


def _offset(
    page: _Holder, at: tuple[float, float], along: float, across: float, way: Any
) -> tuple[float, float]:
    """A place beside a place in the window: screen pixels along and across a way."""
    ux, uy = way / np.hypot(*way)
    return at[0] + along * ux - across * uy, at[1] + along * uy + across * ux


def _zoomed(page: Page, x: float = 250, y: float = 90, times: int = 2) -> None:
    """Turn the wheel over a place of the image, by default its small rectangle."""
    for _ in range(times):
        before = str(_part(page, "canvas").get_attribute("data-view"))
        page.mouse.move(*_at(page, x, y))
        page.mouse.wheel(0, -300)
        expect(_part(page, "canvas")).not_to_have_attribute("data-view", before)


def _open_display(page: _Holder) -> None:
    _part(page, "display-summary").click()


class TestDisplay:
    def test_the_page_starts_with_lines_alone(self, page: Page) -> None:
        expect(_part(page, "show-lines")).to_be_hidden()

        _open_display(page)

        expect(_part(page, "show-lines")).to_be_checked()
        expect(_part(page, "show-normals")).not_to_be_checked()
        expect(_part(page, "show-marks")).not_to_be_checked()
        expect(_part(page, "line-color")).to_have_value("#ffb000")
        expect(_part(page, "normal-length")).to_have_value("10")

    def test_hidden_lines_are_neither_drawn_nor_picked(self, page: Page) -> None:
        sent = _sent_frames(page)
        lines = _session().detect()
        _load(page)
        _open_display(page)
        page.mouse.click(*_middle(page, lines[3]))
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "3")
        _settled(page)

        _part(page, "show-lines").uncheck()

        shown = _canvas(page)
        assert _line_pixels(shown) == 0
        # neither the selected line nor its handles
        assert _colored_like(shown, (255, 0, 255)) == 0
        page.mouse.click(*_middle(page, lines[3]))
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "-1")
        page.mouse.click(*_middle(page, lines[5]))
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "-1")

        _part(page, "show-lines").check()

        assert _line_pixels(_canvas(page)) > 100
        page.mouse.click(*_middle(page, lines[5]))
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "5")
        assert _asked(sent, "detect") == 1

    def test_a_hidden_line_is_not_dragged(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        line = _lines_of(session)[3]
        _open_display(page)
        _part(page, "show-lines").uncheck()
        _settled(page)
        view = _view(page)

        _drag(page, _at(page, line[0], line[1]), (40, 30))

        # the press pans the view instead
        _wait_for(page, lambda: _view(page)[1] == pytest.approx(view[1] + 40))
        assert _preview(page) == []
        assert _asked(sent, "set_line") == 0

    def test_the_lines_take_the_chosen_color(self, page: Page) -> None:
        sent = _sent_frames(page)
        _load(page)
        _open_display(page)
        green = (0, 255, 0)
        assert _colored_like(_canvas(page), green) == 0
        _settled(page)
        sent.clear()

        _part(page, "line-color").fill("#00ff00")

        shown = _canvas(page)
        assert _colored_like(shown, green) > 100
        assert _line_pixels(shown) == 0
        assert sent == []

    def test_normals_and_marks_are_drawn_at_every_line(self, page: Page) -> None:
        sent = _sent_frames(page)
        lines = _session().detect()
        _load(page)
        _zoomed(page)
        scale = _view(page)[0]
        # the left side of the small rectangle
        middles = (lines[:, :2] + lines[:, 2:4]) / 2
        line = lines[int(np.argmin(np.hypot(*(middles - (210, 90)).T)))]
        start, end, normal = line[:2], line[2:4], line[4:6]
        way = end - start
        middle = (start + end) / 2
        normal_at = _at(page, *(middle + 7 * normal))
        # half a pixel off the place, its pixel is still clear of the line and
        # inside the square of 3, wherever the canvas sits
        square_at = _offset(page, _at(page, *start), 2, 2, way)
        head_at = _offset(page, _at(page, *end), -6, 2, way)
        places = (normal_at, square_at, head_at)
        _open_display(page)
        _settled(page)
        sent.clear()
        plain = _canvas(page)
        assert [_inked(page, plain, *place) for place in places] == [False] * 3

        _part(page, "show-normals").check()
        _part(page, "show-marks").check()

        shown = _canvas(page)
        assert [_inked(page, shown, *place) for place in places] == [True] * 3
        # the normal ends where its length says, and a longer one goes on
        beyond = _at(page, *(middle + 14 * normal))
        assert not _inked(page, shown, *beyond)
        _set(page, "normal-length", "20")
        assert _inked(page, _canvas(page), *beyond)
        assert sent == []
        assert scale > 4  # the places are far enough apart to tell

    def test_a_length_outside_its_range_is_set_to_the_nearest(self, page: Page) -> None:
        _open_display(page)

        _set(page, "normal-length", "500")
        expect(_part(page, "normal-length")).to_have_value("99")
        _set(page, "normal-length", "0")
        expect(_part(page, "normal-length")).to_have_value("1")

    def test_the_normal_follows_a_line_being_moved(self, page: Page) -> None:
        session = _edit(page)
        moved = session.moved_line(3, shift=2, rotate=4)
        middle = (moved[:2] + moved[2:4]) / 2
        _open_display(page)
        _part(page, "show-normals").check()

        _part(page, "move-shift").fill("2")
        _part(page, "move-rotate").fill("4")
        _settled(page)

        place = _at(page, *(middle + 7 * moved[4:6]))
        assert _inked(page, _canvas(page), *place)

    def test_the_choices_stay_for_new_lines(self, page: Page) -> None:
        _load(page)
        _open_display(page)
        _part(page, "show-lines").uncheck()

        _set(page, "param-edge_min_pixels", "30")
        _settled(page)

        assert _line_pixels(_canvas(page)) == 0

    def test_many_lines_are_drawn_with_normals_and_marks(self, page: Page) -> None:
        pixels = np.full((1100, 1200), 40, dtype=np.uint8)
        for y in range(4, 1100 - 22, 22):
            for x in range(4, 1200 - 22, 22):
                pixels[y : y + 14, x : x + 14] = 200
        _load(page, pixels)
        _open_display(page)

        _part(page, "show-normals").check()
        _part(page, "show-marks").check()

        assert _line_pixels(_canvas(page)) > 1000


def _grid_step(page: _Holder) -> int:
    """The least 1, 2 or 5 times a power of ten that is 50 screen pixels wide."""
    scale = _view(page)[0]
    steps = [digit * int(10**power) for power in range(6) for digit in (1, 2, 5)]
    return next(step for step in steps if step * scale >= 50)


def _grid_colored(page: _Holder, shot: NDArray[np.int16], x: float, y: float) -> bool:
    """Whether the canvas is bluer than the gray image at an image position."""
    box = _part(page, "canvas").bounding_box()
    assert box is not None
    at_x, at_y = _at(page, x, y)
    column, row = int(at_x - box["x"]), int(at_y - box["y"])
    around = shot[row - 1 : row + 2, column - 1 : column + 2]
    return bool((around[..., 2] - around[..., 0] > 40).any())


class TestGrid:
    def test_the_grid_is_off_at_first_and_drawn_on_request(self, page: Page) -> None:
        sent = _sent_frames(page)
        _load(page)
        _open_display(page)
        expect(_part(page, "show-grid")).not_to_be_checked()
        canvas = _part(page, "canvas")
        assert canvas.get_attribute("data-grid") is None
        plain = _canvas(page)
        step = _grid_step(page)
        assert step == 50
        # places on a grid line, away from any line of the image
        on = [(100, 10), (100, 225), (10, 100), (250, 50)]
        off = [(75, 10), (125, 225), (10, 75), (275, 25)]
        assert not any(_grid_colored(page, plain, *place) for place in on)
        _settled(page)
        sent.clear()

        _part(page, "show-grid").check()

        expect(canvas).to_have_attribute("data-grid", str(step))
        shown = _canvas(page)
        assert all(_grid_colored(page, shown, *place) for place in on)
        assert not any(_grid_colored(page, shown, *place) for place in off)
        assert sent == []

        _part(page, "show-grid").uncheck()

        expect(canvas).not_to_have_attribute("data-grid", re.compile(""))
        assert not _grid_colored(page, _canvas(page), *on[0])

    def test_the_grid_follows_the_zoom(self, page: Page) -> None:
        _load(page)
        _open_display(page)
        _part(page, "show-grid").check()
        canvas = _part(page, "canvas")
        expect(canvas).to_have_attribute("data-grid", "50")

        # about the middle of the image, which stays where it is
        _zoomed(page, 160, 120, times=4)

        step = _grid_step(page)
        assert step < 50
        expect(canvas).to_have_attribute("data-grid", str(step))
        shown = _canvas(page)
        x, y = step * round(160 / step), step * round(120 / step)
        aside = 1.5 * step
        assert _grid_colored(page, shown, x, y + aside)
        assert _grid_colored(page, shown, x + aside, y)
        assert not _grid_colored(page, shown, x + aside, y + aside)

    def test_the_grid_behind_reaches_past_the_image(self, page: Page) -> None:
        _load(page)
        _open_display(page)
        _part(page, "show-grid").check()
        canvas = _part(page, "canvas")
        expect(canvas).to_have_attribute("data-grid", "50")
        # a line of the grid left of the image, which a grid over it lacks
        x, y = -20, 100
        over = _canvas(page)
        assert not _grid_colored(page, over, x, y)

        _part(page, "show-behind").check()

        _wait_for(page, lambda: (_canvas(page) != over).any())
        shown = _canvas(page)
        assert _grid_colored(page, shown, x, y)
        # the image covers it: the gray pixel there stays gray
        assert not _grid_colored(page, shown, 100, 75)
        _part(page, "show-image").uncheck()
        _wait_for(page, lambda: _grid_colored(page, _canvas(page), 100, 75))

    def test_the_lines_and_arrows_lie_over_the_grid(self, page: Page) -> None:
        lines = _session().detect()
        _load(page)
        _open_display(page)
        _part(page, "show-grid").check()
        expect(_part(page, "canvas")).to_have_attribute("data-grid", "50")
        # the top of the large rectangle, where a line of the grid crosses it
        middles = (lines[:, :2] + lines[:, 2:4]) / 2
        top = lines[int(np.argmin(np.hypot(*(middles - (110, 30)).T)))]

        shown = _canvas(page)

        assert _inked(page, shown, *_at(page, 100, float(top[1])))

    def test_the_grid_stays_over_the_image(self, page: Page) -> None:
        _load(page)
        _open_display(page)
        _part(page, "show-grid").check()
        expect(_part(page, "canvas")).to_have_attribute("data-grid", "50")
        box = _part(page, "canvas").bounding_box()
        assert box is not None
        scale, left, top = _view(page)
        shown = _canvas(page)

        beside = shown[:, : int(left) - 1]
        below = shown[int(top + _HEIGHT * scale) + 2 :]

        assert beside.size + below.size > 0
        for outside in (beside, below):
            assert not (outside[..., 2] - outside[..., 0] > 40).any()


_OFFSETS = list(range(-5, 6))


def _at(page: _Holder, x: float, y: float) -> tuple[float, float]:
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


def _middle(page: _Holder, line: NDArray[np.float64]) -> tuple[float, float]:
    return _at(page, (line[0] + line[2]) / 2, (line[1] + line[3]) / 2)


def _row(page: _Holder, line: int) -> Any:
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


def _reds(shown: NDArray[np.int16]) -> int:
    """Count the pixels that are red, as the colored image's blocks are."""
    return int((np.abs(shown - (220, 30, 30)) <= 20).all(axis=-1).sum())


def _red_block() -> NDArray[np.uint8]:
    """The image with its large rectangle red."""
    pixels = np.dstack([_pixels()] * 3)
    pixels[30:200, 40:180] = (220, 30, 30)
    return pixels


def _grays(shown: NDArray[np.int16], value: int) -> int:
    """Count the pixels of one gray value."""
    return int((np.abs(shown - value) <= 2).all(axis=-1).sum())


class TestImageDisplay:
    def test_the_image_is_shown_in_color_on_request(self, page: Page) -> None:
        sent = _sent_frames(page)
        _load(page, _red_block())
        _open_display(page)
        expect(_part(page, "show-colors")).not_to_be_checked()
        assert _reds(_canvas(page)) == 0
        assert _asked(sent, "color_image") == 0

        _part(page, "show-colors").check()

        expect(_part(page, "canvas")).to_have_attribute("data-colored", "true")
        _wait_for(page, lambda: _reds(_canvas(page)) > 1000)
        assert _asked(sent, "color_image") == 1

        _part(page, "show-colors").uncheck()

        _wait_for(page, lambda: _reds(_canvas(page)) == 0)
        _part(page, "show-colors").check()
        _wait_for(page, lambda: _reds(_canvas(page)) > 1000)
        assert _asked(sent, "color_image") == 1

        _set(page, "blur", "1")

        _wait_for(page, lambda: _asked(sent, "color_image") == 2)
        _settled(page)
        _wait_for(page, lambda: _reds(_canvas(page)) > 1000)

    def test_a_gray_image_has_no_colors_to_choose(self, page: Page) -> None:
        _load(page)
        _open_display(page)

        expect(_part(page, "show-colors")).to_be_disabled()

        _load(page, _red_block())
        expect(_part(page, "show-colors")).to_be_enabled()

    def test_a_color_image_loaded_under_a_layer_can_be_shown(self, page: Page) -> None:
        _load(page)
        _open_display(page)
        _part(page, "layer").select_option("mag")
        _settled(page)
        _load(page, _red_block())

        _part(page, "layer").select_option("image")

        expect(_part(page, "show-colors")).to_be_enabled()
        _part(page, "show-colors").check()
        _wait_for(page, lambda: _reds(_canvas(page)) > 1000)

    def test_a_script_replaces_the_colors_of_the_same_grays(self, live: _Live) -> None:
        green = _red_block()
        green[(green == (220, 30, 30)).all(axis=-1)] = (30, 127, 30)
        live.session.load_image(_png(_red_block()))
        grays = live.session.prepared_image.copy()
        page, _ = live.open()
        _open_display(page)
        _part(page, "show-colors").check()
        _wait_for(page, lambda: _reds(_canvas(page)) > 1000)

        live.session.load_image(_png(green))

        assert np.array_equal(live.session.prepared_image, grays)
        _wait_for(page, lambda: _reds(_canvas(page)) == 0)

    def test_a_color_map_draws_the_image_and_a_layer(self, page: Page) -> None:
        sent = _sent_frames(page)
        _load(page)
        _open_display(page)
        _settled(page)
        assert _grays(_canvas(page), 200) > 1000
        sent.clear()

        _part(page, "color-map").select_option("jet")

        assert _grays(_canvas(page), 200) == 0
        assert sent == []
        _part(page, "color-map").select_option("auto")
        assert _grays(_canvas(page), 200) > 1000

        _part(page, "layer").select_option("mag")
        _settled(page)
        jet = _canvas(page)
        _part(page, "color-map").select_option("gray")

        gray = _canvas(page)
        assert not np.array_equal(jet, gray)
        # in gray, red, green and blue of the layer are one value
        assert int((jet[..., 2] - jet[..., 0] > 100).sum()) > 1000
        assert int((gray[..., 2] - gray[..., 0] > 100).sum()) == 0

    def test_the_image_is_hidden_and_the_lines_stay(self, page: Page) -> None:
        _load(page)
        _open_display(page)

        _part(page, "show-image").uncheck()

        shown = _canvas(page)
        assert _grays(shown, 200) == 0
        assert _line_pixels(shown) > 100

    def test_the_image_is_smoothed_on_request(self, page: Page) -> None:
        _load(page)
        _open_display(page)
        _part(page, "show-lines").uncheck()
        _zoomed(page, 40, 100, times=4)

        def between(shown: NDArray[np.int16]) -> int:
            """Pixels between the two gray values of the edge."""
            red, blue = shown[..., 0], shown[..., 2]
            return int(((red > 70) & (red < 170) & (np.abs(red - blue) <= 2)).sum())

        assert between(_canvas(page)) == 0

        _part(page, "show-smooth").check()

        assert between(_canvas(page)) > 1000

    def test_the_view_fits_and_zooms_to_the_selected_line(self, page: Page) -> None:
        lines = _session().detect()
        _load(page)
        _open_display(page)
        fitted = _view(page)
        expect(_part(page, "zoom-line")).to_be_disabled()
        page.mouse.click(*_middle(page, lines[3]))
        _settled(page)

        _part(page, "zoom-line").click()

        _wait_for(page, lambda: _view(page)[0] > 1.5 * fitted[0])
        box = _part(page, "canvas").bounding_box()
        assert box is not None
        at = _middle(page, lines[3])
        assert at == pytest.approx(
            (box["x"] + box["width"] / 2, box["y"] + box["height"] / 2), abs=1
        )
        for x, y in (lines[3][:2], lines[3][2:4]):
            column, row = _at(page, x, y)
            assert box["x"] <= column <= box["x"] + box["width"]
            assert box["y"] <= row <= box["y"] + box["height"]

        _part(page, "fit-image").click()

        _wait_for(page, lambda: _view(page) == pytest.approx(fitted))

    def test_the_arrows_take_the_chosen_color(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session()
        _load(page)
        _part(page, "arrows").check()
        _arrows_drawn(page, session)
        sent.clear()
        red = (255, 0, 0)
        assert _colored_like(_canvas(page), red) == 0

        _part(page, "arrow-color").fill("#ff0000")

        shown = _canvas(page)
        assert _colored_like(shown, red) > 100
        assert _arrow_pixels(shown) == 0
        assert sent == []


class TestImages:
    def test_an_example_is_loaded_with_its_ground_truth(self, page: Page) -> None:
        sent = _sent_frames(page)
        example = _part(page, "example")
        expect(example).to_be_visible()
        expect(example.locator("option")).to_contain_text(["choose an example"])
        session = Session()
        session.load_example("easy")

        example.select_option("easy")

        expect(_part(page, "status")).to_have_attribute("data-count", "6")
        _settled(page)
        assert _asked(sent, "load_example") == 1
        expect(example).to_have_value("")
        _part(page, "tab-evaluate").click()
        _part(page, "evaluate").click()
        expect(_part(page, "panel-evaluate")).to_contain_text("1.000")

    def test_an_example_without_ground_truth_is_loaded(self, page: Page) -> None:
        _part(page, "example").select_option("windmill")

        _wait_for(
            page, lambda: _part(page, "status").get_attribute("data-count") != "0"
        )
        _settled(page)
        _part(page, "tab-evaluate").click()
        expect(_part(page, "evaluate")).to_be_disabled()

    def test_another_scaling_detects_on_another_image(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session()
        _load(page)
        _set(page, "scale", "1.5")
        _settled(page)
        session.set_preprocessing(scale=1.5)
        linear = len(session.detect())
        session.set_preprocessing(interpolation="nearest")
        nearest = len(session.detect())
        _count(page, linear)
        expect(_part(page, "interpolation")).to_have_value("linear")

        _part(page, "interpolation").select_option("nearest")

        # Both scalings can find the same number of lines, so the count alone
        # does not say that the request is out.
        _wait_for(
            page,
            lambda: (
                _requests(sent, "set_preprocessing")[-1].get("interpolation")
                == "nearest"
            ),
        )
        _count(page, nearest)


class TestParameterReset:
    def test_the_parameters_go_back(self, page: Page) -> None:
        _load(page)
        parameter = _part(page, "param-edge_min_pixels")
        first = parameter.input_value()
        _set(page, "param-edge_min_pixels", "30")
        _settled(page)

        _part(page, "reset-parameters").click()

        expect(parameter).to_have_value(first)


class TestColumns:
    def test_the_table_states_the_geometry_on_request(self, page: Page) -> None:
        lines = _session().detect()
        _edit(page)
        head = _part(page, "table-head")
        expect(head).to_contain_text("angle")

        _part(page, "columns").select_option("geometry")

        expect(head).to_contain_text("distance")
        x1, y1, x2, y2, nx, ny = lines[0]
        cells = _row(page, 0).locator("span")
        expect(cells.nth(1)).to_have_text(f"{nx * x1 + ny * y1:.1f}")
        expect(cells.nth(2)).to_have_text(f"{nx:.3f}")
        expect(cells.nth(4)).to_have_text(f"{(x1 + x2) / 2:.1f}")

        _part(page, "columns").select_option("ends")

        expect(cells.nth(1)).to_have_text(f"{x1:.1f}")


def _box(page: _Holder, name: str) -> dict[str, float]:
    """Where an element of the front end stands."""
    box: dict[str, float] | None = _part(page, name).bounding_box()
    assert box is not None
    return box


class TestWorkspace:
    @staticmethod
    def bounds(page: Page) -> list[FloatRect | None]:
        return [
            page.locator(selector).bounding_box()
            for selector in (
                ".stage",
                ".controls",
                ".controls-shared",
                ".controls > .tabs",
                ".view",
                ".results",
                ".figure-head",
            )
        ]

    @pytest.mark.parametrize("width", [1200, 640])
    def test_tabs_keep_workspace_bounds(self, page: Page, width: int) -> None:
        page.set_viewport_size({"width": width, "height": 640})
        _settled(page)
        before = self.bounds(page)

        for tab in ("lines", "tools", "evaluate", "compare", "detect"):
            _part(page, f"tab-{tab}").click()
            expect(_part(page, f"panel-{tab}")).to_be_visible()
            assert self.bounds(page) == before

        _part(page, "full").check()
        assert self.bounds(page) == before
        _part(page, "show-surface").click()
        assert self.bounds(page) == before
        _part(page, "show-profile").click()
        expect(_part(page, "full")).to_be_checked()
        assert self.bounds(page) == before

    @pytest.mark.parametrize("width", [1200, 1400])
    def test_the_plot_fits_its_pane(self, page: Page, width: int) -> None:
        page.set_viewport_size({"width": width, "height": 900})
        _load(page)
        _row(page, 0).click()
        expect(_part(page, "profile")).to_have_attribute("data-line", "0")
        _settled(page)

        pane = page.locator("#view-profile")
        assert pane.evaluate("pane => pane.scrollHeight - pane.clientHeight") == 0

    def test_splitters_use_the_same_limits_and_keep_state(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        _offer(monkeypatch, Trim)
        page.reload()
        _load(page)
        _row(page, 0).click()
        _part(page, "tab-tools").click()
        shift = _part(_tool(page, "Trim lines"), "value-shift")
        shift.fill("2")
        _part(page, "full").check()
        _settled(page)

        for name, axis, key in (
            ("split-controls", "width", "ArrowLeft"),
            ("split-results", "height", "ArrowUp"),
        ):
            handle = _part(page, name)
            other = "height" if axis == "width" else "width"
            handle.press("Home")
            minimum = int(handle.get_attribute("aria-valuemin"))
            expect(handle).to_have_attribute("aria-valuenow", str(minimum))
            before = _box(page, "canvas")
            handle.press(key)
            expect(handle).to_have_attribute("aria-valuenow", str(minimum + 16))
            assert _box(page, "canvas")[axis] == before[axis] - 16
            assert _box(page, "canvas")[other] == before[other]

            box = _box(page, name)
            x, y = box["x"] + box["width"] / 2, box["y"] + box["height"] / 2
            page.mouse.move(x, y)
            page.mouse.down()
            page.mouse.move(0 if axis == "width" else x, 0 if axis == "height" else y)
            page.mouse.up()
            maximum = handle.get_attribute("aria-valuemax")
            expect(handle).to_have_attribute("aria-valuenow", maximum)
            handle.press("Home")
            handle.press("End")
            expect(handle).to_have_attribute("aria-valuenow", maximum)
            assert _box(page, "canvas")[other] == before[other]

        _part(page, "split-controls").press("Home")
        page.set_viewport_size({"width": 408, "height": 480})
        expect(_part(page, "split-controls")).to_have_attribute("aria-valuemax", "224")
        _part(page, "split-results").press("Home")
        expect(_part(page, "tab-tools")).to_have_attribute("aria-selected", "true")
        expect(shift).to_have_value("2")
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "0")
        expect(_row(page, 0)).to_have_attribute("aria-selected", "true")
        canvas = _part(page, "canvas")
        expect(canvas).to_have_js_property("width", 176)
        along = _part(page, "along")
        expect(along).to_have_attribute("data-line", "0")
        _part(page, "position").focus()
        expect(_part(page, "position")).to_be_in_viewport()
        expect(_part(page, "show-profile")).to_be_in_viewport()

        _part(page, "show-surface").click()
        expect(_part(page, "surface")).to_have_attribute("data-line", "0")
        _part(page, "surface-reset").focus()
        expect(_part(page, "surface-reset")).to_be_in_viewport()
        expect(_part(page, "show-surface")).to_be_in_viewport()

        table = _part(page, "table")
        table.evaluate("table => table.scrollLeft = table.scrollWidth")
        assert table.evaluate("table => table.scrollLeft") > 0
        assert _box(page, "table-head")["x"] == _row(page, 0).bounding_box()["x"]


class TestGuides:
    def test_help_is_closed_until_asked_for(self, page: Page) -> None:
        entry = _part(page, "help-arrows")
        expect(entry).to_be_hidden()

        _part(page, "help-summary").click()

        expect(entry).to_be_visible()

    def test_every_guide_opens_with_its_title_and_no_marks_left(
        self, page: Page
    ) -> None:
        _part(page, "help-summary").click()
        entries = page.locator('[data-testid^="help-"].guide-link')
        panel = _part(page, "guide-panel")
        written = sorted((_STATIC.parent / "web" / "guides").glob("*.md"))
        assert entries.count() == len(written)
        for entry in entries.all():
            entry.click()

            expect(panel.locator("h2")).to_have_text(entry.inner_text())
            # the drawings in fenced blocks may hold any of these
            shown = panel.evaluate("""panel => {
                    const text = panel.querySelector(".guide-text").cloneNode(true);
                    text.querySelectorAll("pre").forEach(block => block.remove());
                    return text.textContent;
                }""")
            for mark in ("**", "](", "| ", "## ", "```", "`", "<!--"):
                assert mark not in shown, (entry.inner_text(), mark)

    def test_it_stands_beside_its_part_until_closed(self, page: Page) -> None:
        panel = _part(page, "guide-panel")

        _part(page, "guide-detector").click()

        expect(panel.locator("h2")).to_have_text("Detector and parameters")
        box = _box(page, "guide-panel")
        assert box["x"] + box["width"] <= _box(page, "detector")["x"]
        _part(page, "detector").select_option("LsdCC")  # the controls stay usable
        expect(panel).to_be_visible()

        page.keyboard.press("Escape")

        expect(panel).to_have_count(0)

    def test_it_makes_way_for_controls_that_are_resized(self, page: Page) -> None:
        _part(page, "guide-detector").click()

        before = _box(page, "guide-panel")["x"]
        _part(page, "split-controls").press("ArrowLeft")

        _wait_for(
            page,
            lambda: (
                _box(page, "guide-panel")["x"] < before
                and _box(page, "guide-panel")["x"] + _box(page, "guide-panel")["width"]
                <= _box(page, "panel-detect")["x"]
            ),
        )

    def test_its_button_closes_it_again(self, page: Page) -> None:
        _part(page, "guide-arrows").click()
        expect(_part(page, "guide-panel")).to_be_visible()

        _part(page, "guide-arrows").click()

        expect(_part(page, "guide-panel")).to_have_count(0)

    def test_a_link_leads_to_another_guide(self, page: Page) -> None:
        _part(page, "guide-detector").click()
        panel = _part(page, "guide-panel")

        panel.get_by_role("button", name="Profile").click()

        expect(panel.locator("h2")).to_have_text("Profile sliders")
        _part(page, "guide-close").click()
        expect(panel).to_have_count(0)

    def test_each_part_has_its_guide(self, page: Page) -> None:
        def title(button: str) -> str:
            _part(page, button).click()
            return str(_part(page, "guide-panel").locator("h2").inner_text())

        assert title("guide-line-profile") == "Line profile"
        _part(page, "show-surface").click()
        assert title("guide-quality-surface") == "Quality surface"
        _part(page, "tab-lines").click()
        assert title("guide-lines") == "Editing lines"
        for name, guide in (
            ("Optimize position", "optimize-position"),
            ("Join broken lines", "join-lines"),
            ("Filter by significance", "significance"),
        ):
            _line_tool(page, name).locator("summary").click()
            assert title(f"guide-{guide}") == name
        _part(page, "tab-compare").click()
        _part(page, "guide-compare").first.click()  # one in each of its two boxes
        expect(_part(page, "guide-panel").locator("h2")).to_have_text(
            "Comparing and searching"
        )
        _part(page, "tab-evaluate").click()
        assert title("guide-scores") == "Scores against ground truth"
        assert title("guide-inspector") == "Ground truth inspector"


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

    def test_the_columns_of_a_narrow_table_stay_apart(self, page: Page) -> None:
        # as wide as a notebook's output
        page.set_viewport_size({"width": 960, "height": 800})
        shape = Image.new("L", (_WIDTH, _HEIGHT), 40)
        # sides that run at angles of three digits, both ways
        ImageDraw.Draw(shape).polygon([(60, 40), (280, 90), (150, 210)], fill=200)
        _load(page, np.asarray(shape))
        expect(_part(page, "row")).not_to_have_count(0)
        assert any(
            len(text) == 6 and text.startswith("-1")
            for text in _part(page, "row").locator("span").all_inner_texts()
        )

        nearest = page.evaluate(
            """() => {
                const root = document.getElementById("analyzer").shadowRoot;
                const gaps = [...root.querySelectorAll(".head, .row")].flatMap((row) => {
                    const texts = [...row.children].map((cell) => {
                        const range = document.createRange();
                        range.selectNodeContents(cell);
                        return range.getBoundingClientRect();
                    });
                    return texts.slice(1).map((next, at) => next.left - texts[at].right);
                });
                return Math.min(...gaps);
            }"""
        )

        assert nearest >= 4

    def test_ten_thousand_lines_keep_the_table_small(self, page: Page) -> None:
        page.set_viewport_size({"width": 640, "height": 520})
        _part(page, "split-results").press("Home")
        before = TestWorkspace.bounds(page)
        pixels = np.full((1100, 1200), 40, dtype=np.uint8)
        for y in range(4, 1100 - 22, 22):
            for x in range(4, 1200 - 22, 22):
                pixels[y : y + 14, x : x + 14] = 200
        count = len(_session(pixels).detect())
        assert count > 10_000

        _load(page, pixels)

        _count(page, count)
        assert TestWorkspace.bounds(page) == before
        rows = _part(page, "row")
        assert 0 < rows.count() < 100
        _part(page, "table").evaluate("table => table.scrollTo(0, table.scrollHeight)")
        expect(_row(page, count - 1)).to_be_in_viewport()
        assert rows.count() < 100
        assert _box(page, "table-head")["y"] == _box(page, "table")["y"]
        _row(page, count - 1).click()
        expect(_part(page, "canvas")).to_have_attribute("data-selected", str(count - 1))


def _lines_of(held: Session | AnalyzerWidget) -> NDArray[np.float64]:
    """The lines of a session or a widget, which has to hold some."""
    lines = held.lines
    assert lines is not None
    return lines


def _ends(page: _Holder, line: int) -> list[float]:
    """The end points a row of the table shows."""
    cells = _row(page, line).locator("span").all_inner_texts()
    return [float(text) for text in cells[1:5]]


def _expect_ends(page: Page, line: int, row: NDArray[np.float64]) -> None:
    """Wait until the table's row shows the end points of this line."""
    ends = row[:4].tolist()
    _wait_for(page, lambda: _ends(page, line) == pytest.approx(ends, abs=0.051))


def _preview(page: _Holder) -> list[float]:
    """Where the canvas draws the selected line instead of where it is."""
    text = _part(page, "canvas").get_attribute("data-moved")
    return [] if text is None else [float(v) for v in text.split(",")]


def _edit(page: Page, line: int = 3) -> Session:
    """Load the image and select a line on the Lines tab.

    :return: A session with the page's lines.
    """
    session = _session()
    session.detect()
    _load(page)
    _part(page, "tab-lines").click()
    _row(page, line).click()
    return session


def _drag(
    page: Page, start: tuple[float, float], by: tuple[float, float]
) -> tuple[float, float]:
    """Drag from a place in the window by a number of screen pixels.

    :return: The same distance in image pixels.
    """
    scale = _view(page)[0]
    page.mouse.move(*start)
    page.mouse.down()
    page.mouse.move(start[0] + by[0], start[1] + by[1], steps=4)
    page.mouse.up()
    return by[0] / scale, by[1] / scale


def _requests(sent: list[str], op: str) -> list[dict[str, Any]]:
    """The requests of one operation among the frames a page has sent."""
    headers = [json.loads(frame)["header"] for frame in sent if '"header"' in frame]
    return [header for header in headers if header["op"] == op]


class TestEdit:
    def test_the_tabs_work_by_click_and_by_keys(self, page: Page) -> None:
        detect, lines = _part(page, "tab-detect"), _part(page, "tab-lines")
        expect(detect).to_have_role("tab")
        expect(detect).to_have_attribute("aria-selected", "true")
        expect(_part(page, "panel-lines")).to_be_hidden()

        detect.focus()
        page.keyboard.press("ArrowRight")

        expect(lines).to_be_focused()
        expect(lines).to_have_attribute("aria-selected", "true")
        expect(detect).to_have_attribute("aria-selected", "false")
        expect(_part(page, "panel-lines")).to_be_visible()
        expect(_part(page, "panel-detect")).to_be_hidden()
        # what is read from the image stays above the tabs
        for name in ("file", "status", "layer"):
            expect(_part(page, name)).to_be_visible()
        page.keyboard.press("Home")
        expect(detect).to_be_focused()
        _part(page, "tab-tools").click()
        expect(_part(page, "tab-tools")).to_have_attribute("aria-selected", "true")
        expect(_part(page, "panel-lines")).to_be_hidden()

    def test_the_controls_wait_for_a_selected_line(self, page: Page) -> None:
        _load(page)
        _part(page, "tab-lines").click()

        expect(_part(page, "lines-hint")).to_be_visible()
        for name in ("move-shift", "move-rotate-value", "keep", "reset"):
            expect(_part(page, name)).to_be_disabled()

        _row(page, 3).click()

        expect(_part(page, "lines-hint")).to_be_hidden()
        expect(_part(page, "move-shift")).to_be_enabled()
        expect(_part(page, "move-end-value")).to_be_enabled()
        expect(_part(page, "keep")).to_be_disabled()

    def test_a_line_is_shifted_by_the_slider_and_kept(self, page: Page) -> None:
        session = _edit(page)
        moved = session.moved_line(3, shift=2)

        _part(page, "move-shift").fill("2")

        _settled(page)
        assert _preview(page) == pytest.approx(moved[:4].tolist())
        expect(_part(page, "move-shift-value")).to_have_value("2")
        _expect_ends(page, 3, _lines_of(session)[3])
        mean, _ = session.profile(3, _OFFSETS, move={"shift": 2.0})
        drawn = str(_part(page, "profile").get_attribute("data-mean")).split(",")
        assert [float(v) for v in drawn] == pytest.approx(mean.tolist())

        _part(page, "keep").click()

        _settled(page)
        _expect_ends(page, 3, moved)
        assert _preview(page) == []
        expect(_part(page, "move-shift")).to_have_value("0")
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "3")
        expect(_part(page, "profile")).to_have_attribute("data-line", "3")

    def test_the_numbers_take_more_than_the_sliders(self, page: Page) -> None:
        session = _edit(page)

        _part(page, "move-shift-value").fill("8")
        _part(page, "move-rotate-value").fill("-20")
        _part(page, "move-start-value").fill("-30")
        _part(page, "move-end-value").fill("25")

        _settled(page)
        moved = session.moved_line(3, shift=8, rotate=-20, start=-30, end=25)
        assert _preview(page) == pytest.approx(moved[:4].tolist())
        expect(_part(page, "move-shift")).to_have_value("2")
        expect(_part(page, "move-end")).to_have_value("10")
        _part(page, "keep").click()
        _expect_ends(page, 3, moved)

    def test_a_reset_move_leaves_the_line(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        _part(page, "move-rotate").fill("4")
        _settled(page)

        _part(page, "reset").click()

        _settled(page)
        assert _preview(page) == []
        expect(_part(page, "move-rotate")).to_have_value("0")
        expect(_part(page, "move-rotate-value")).to_have_value("0")
        expect(_part(page, "keep")).to_be_disabled()
        _expect_ends(page, 3, _lines_of(session)[3])
        assert _asked(sent, "move_line") == 0

    def test_selecting_another_line_keeps_the_move(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        _part(page, "move-end").fill("-10")
        _settled(page)

        # the same line again keeps nothing
        _row(page, 3).click()
        assert _asked(sent, "move_line") == 0
        _row(page, 5).click()

        _settled(page)
        session.move_line(3, end=-10)
        _expect_ends(page, 3, _lines_of(session)[3])
        assert _asked(sent, "move_line") == 1
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "5")
        expect(_part(page, "move-end")).to_have_value("0")

    def test_a_detection_and_a_setting_drop_the_move(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        _part(page, "move-shift").fill("1")
        _settled(page)

        _part(page, "tab-detect").click()
        _part(page, "detect").click()

        _settled(page)
        assert _preview(page) == []
        _part(page, "tab-lines").click()
        expect(_part(page, "move-shift")).to_have_value("0")
        _expect_ends(page, 3, _lines_of(session)[3])

        _row(page, 3).click()
        _part(page, "move-shift").fill("1")
        _settled(page)
        _part(page, "tab-detect").click()
        _set(page, "param-edge_min_pixels", "30")

        _settled(page)
        assert _preview(page) == []
        assert _asked(sent, "move_line") == 0

    def test_a_refused_move_is_reported(self, page: Page) -> None:
        session = _edit(page)

        _part(page, "move-start-value").fill("5000")

        expect(_part(page, "error")).to_contain_text("no line of a finite length")
        _settled(page)
        assert _preview(page) == []
        _part(page, "keep").click()
        _settled(page)
        _expect_ends(page, 3, _lines_of(session)[3])
        # the message of a refused preview goes with the next one that works
        _part(page, "move-start-value").fill("5000")
        expect(_part(page, "error")).to_contain_text("no line of a finite length")

        _part(page, "move-start-value").fill("2")

        expect(_part(page, "error")).to_have_text("")

    def test_one_preview_is_asked_for_at_a_time(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        release = _hold(monkeypatch, "moved_line")

        for value in ("0.5", "1", "1.5", "2"):
            _part(page, "move-shift").fill(value)
        _wait_for(page, lambda: _asked(sent, "preview_line") == 1)
        page.wait_for_timeout(100)
        assert _asked(sent, "preview_line") == 1
        release.set()
        _settled(page)

        assert _asked(sent, "preview_line") == 2
        assert _requests(sent, "preview_line")[-1]["shift"] == 2
        assert _preview(page) == pytest.approx(
            session.moved_line(3, shift=2)[:4].tolist()
        )

    def test_the_selected_line_has_handles(self, page: Page) -> None:
        session = _edit(page)
        line = _lines_of(session)[3]
        _settled(page)
        box = _part(page, "canvas").bounding_box()
        assert box is not None
        shown = _canvas(page)

        def marked(x: float, y: float) -> bool:
            column, row = int(x - box["x"]), int(y - box["y"])
            return bool((np.abs(shown[row, column] - [255, 0, 255]) <= 60).all())

        # beside an end the handle reaches further than the line is wide
        end_x, end_y = _at(page, line[0], line[1])
        middle_x, middle_y = _middle(page, line)
        assert marked(end_x, end_y + 4)
        assert not marked(middle_x, middle_y + 4)

    @pytest.mark.parametrize("first", [True, False])
    def test_an_end_is_dragged(self, page: Page, first: bool) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        line = _lines_of(session)[3]
        x, y = _at(page, *(line[:2] if first else line[2:4]))

        dx, dy = _drag(page, (x + 3, y + 2), (40, 24))

        _settled(page)
        points = line[:4].copy()
        points[:2] += (dx, dy) if first else (0, 0)
        points[2:] += (0, 0) if first else (dx, dy)
        (request,) = _requests(sent, "set_line")
        assert request["line"] == 3
        assert request["endpoints"] == pytest.approx(points.tolist())
        # the other end stays, bit for bit
        other = slice(2, 4) if first else slice(0, 2)
        assert request["endpoints"][other] == line[other].tolist()
        session.set_line(3, *points)
        _expect_ends(page, 3, _lines_of(session)[3])
        assert _preview(page) == []
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "3")

    def test_the_whole_line_is_dragged(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        line = _lines_of(session)[3]
        view = _view(page)

        dx, dy = _drag(page, _middle(page, line), (10, -30))

        _settled(page)
        points = line[:4] + [dx, dy, dx, dy]
        (request,) = _requests(sent, "set_line")
        assert request["endpoints"] == pytest.approx(points.tolist())
        _expect_ends(page, 3, points)
        assert _view(page) == view

    def test_a_press_without_movement_changes_nothing(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        line = _lines_of(session)[3]
        _part(page, "move-shift").fill("0")
        x, y = _at(page, line[0], line[1])

        for at in ((x, y), _middle(page, line), (x + 7, y)):
            page.mouse.click(*at)

        _settled(page)
        assert _asked(sent, "set_line") == 0
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "3")

    def test_a_press_elsewhere_still_pans_and_selects(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        scale, left, top = _view(page)

        _drag(page, _at(page, 100, 100), (30, 20))

        panned = (scale, left + 30, top + 20)
        _wait_for(page, lambda: _view(page) == pytest.approx(panned))
        page.mouse.click(*_middle(page, _lines_of(session)[5]))
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "5")
        assert _asked(sent, "set_line") == 0

    def test_a_drag_ends_where_the_selection_changes(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        x, y = _middle(page, _lines_of(session)[3])
        page.mouse.move(x, y)
        page.mouse.down()
        page.mouse.move(x, y - 30, steps=3)
        assert _preview(page) != []

        _part(page, "file").evaluate(
            """input => input.getRootNode().querySelector('[data-line="5"]').click()"""
        )
        page.mouse.up()

        _settled(page)
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "5")
        assert _preview(page) == []
        assert _asked(sent, "set_line") == 0

    def test_a_drag_keeps_the_pending_move_first(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        _part(page, "move-shift").fill("2")
        _settled(page)
        moved = session.moved_line(3, shift=2)
        release = _hold(monkeypatch, "move_line")

        dx, dy = _drag(page, _middle(page, moved), (0, -30))
        release.set()

        _settled(page)
        ops = [op for op in _ops(sent) if op in ("move_line", "set_line")]
        assert ops == ["move_line", "set_line"]
        points = moved[:4] + [dx, dy, dx, dy]
        assert _requests(sent, "set_line")[0]["endpoints"] == pytest.approx(
            points.tolist()
        )
        _expect_ends(page, 3, points)


def _ops(sent: list[str]) -> list[str]:
    """The operations of the frames a page has sent, in their order."""
    return [json.loads(f)["header"]["op"] for f in sent if '"header"' in f]


def _steps(page: _Holder) -> Any:
    return _part(page, "steps").locator("li")


def _csv(page: Page) -> tuple[str, list[str], NDArray[np.float64]]:
    """Save the lines and read the file: its name, header and numbers."""
    with page.expect_download() as download:
        _part(page, "csv").click()
    header, *rows = download.value.path().read_text(encoding="utf-8").splitlines()
    numbers = [[float(text) for text in row.split(",")] for row in rows]
    return (
        download.value.suggested_filename,
        header.split(","),
        np.array(numbers, dtype=np.float64),
    )


class TestSteps:
    @pytest.mark.parametrize(
        ("button", "tool"),
        [("flip-normals", "Flip normals"), ("flip-direction", "Flip direction")],
    )
    def test_a_flip_is_a_step_that_undo_takes_back(
        self, page: Page, button: str, tool: str
    ) -> None:
        session = _edit(page)
        before = _lines_of(session)
        expect(_part(page, "undo")).to_be_disabled()
        session.run_tool(tool)

        _part(page, button).click()

        expect(_steps(page)).to_have_text([tool])
        _settled(page)
        _expect_ends(page, 3, _lines_of(session)[3])
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "3")

        _part(page, "undo").click()

        expect(_steps(page)).to_have_count(0)
        _settled(page)
        _expect_ends(page, 3, before[3])
        expect(_part(page, "undo")).to_be_disabled()
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "3")

    def test_every_change_is_listed_until_a_new_detection(self, page: Page) -> None:
        _edit(page)
        _part(page, "move-shift").fill("1")
        _part(page, "keep").click()
        _part(page, "flip-normals").click()

        expect(_steps(page)).to_have_text(["Move line 3", "Flip normals"])
        expect(_part(page, "panel-lines")).to_contain_text(
            "A new detection discards the steps."
        )

        _part(page, "tab-detect").click()
        _part(page, "detect").click()

        _part(page, "tab-lines").click()
        expect(_steps(page)).to_have_count(0)
        expect(_part(page, "undo")).to_be_disabled()

    def test_undo_takes_back_the_pending_move(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        _part(page, "move-shift").fill("2")
        _settled(page)
        expect(_part(page, "undo")).to_be_enabled()

        _part(page, "undo").click()

        _settled(page)
        assert [op for op in _ops(sent) if op in ("move_line", "undo")] == []
        assert _preview(page) == []
        expect(_part(page, "move-shift")).to_have_value("0")
        _expect_ends(page, 3, _lines_of(session)[3])

    def test_undo_with_a_refused_move_keeps_the_steps(self, page: Page) -> None:
        session = _edit(page)
        _part(page, "flip-normals").click()
        session.run_tool("Flip normals")
        expect(_steps(page)).to_have_count(1)
        _settled(page)
        _part(page, "move-start-value").fill("5000")
        expect(_part(page, "error")).to_contain_text("no line of a finite length")

        _part(page, "undo").click()

        _settled(page)
        expect(_part(page, "move-start-value")).to_have_value("0")
        expect(_steps(page)).to_have_text(["Flip normals"])
        _expect_ends(page, 3, _lines_of(session)[3])

    def test_the_lines_are_saved_as_csv(self, page: Page) -> None:
        session = _edit(page)
        _part(page, "move-rotate").fill("3")
        _part(page, "keep").click()
        _settled(page)
        session.move_line(3, rotate=3)

        name, header, numbers = _csv(page)

        assert name == "lines.csv"
        assert header == ["x1", "y1", "x2", "y2", "normal_x", "normal_y"]
        # every digit is there
        np.testing.assert_array_equal(numbers, _lines_of(session))

    def test_the_lines_wait_to_be_saved_for_an_unanswered_edit(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = _edit(page)
        _part(page, "move-shift").fill("2")
        _settled(page)
        release = _hold(monkeypatch, "move_line")

        _part(page, "keep").click()

        expect(_part(page, "csv")).to_be_disabled()
        release.set()
        _settled(page)
        session.move_line(3, shift=2)
        expect(_part(page, "csv")).to_be_enabled()
        np.testing.assert_array_equal(_csv(page)[2], _lines_of(session))

    def test_the_script_is_shown_and_copied(
        self, page: Page, browser_name: str
    ) -> None:
        readable = browser_name == "chromium"  # the others grant no such thing
        if readable:
            page.context.grant_permissions(["clipboard-read", "clipboard-write"])
        session = _edit(page)
        _part(page, "flip-normals").click()
        session.run_tool("Flip normals")
        expect(_part(page, "script-text")).to_be_hidden()

        _part(page, "script").click()

        text = _part(page, "script-text")
        expect(text).to_have_value(session.script())
        expect(text).not_to_be_editable()
        _part(page, "copy").click()
        expect(_part(page, "copy")).to_have_text("Copied")
        if readable:
            assert page.evaluate("navigator.clipboard.readText()") == session.script()

        # a script of lines that are not these is not left standing
        _part(page, "undo").click()
        expect(text).to_be_hidden()

    def test_the_script_is_selected_where_there_is_no_clipboard(
        self, page: Page
    ) -> None:
        session = _edit(page)
        page.evaluate("Object.defineProperty(navigator, 'clipboard', {value: null})")
        _part(page, "script").click()
        expect(_part(page, "script-text")).to_have_value(session.script())

        _part(page, "copy").click()

        expect(_part(page, "copy")).to_contain_text("Selected")
        selected = _part(page, "script-text").evaluate(
            "text => text.value.slice(text.selectionStart, text.selectionEnd)"
        )
        assert selected == session.script()


class Trim(Tool):
    """Keep the first lines and shift the selected one."""

    name = "Trim lines"
    keep = Integer(100, "How many lines to keep.", minimum=1, maximum=200)
    shift = Number(0.0, "The shift of the selected line.", minimum=-5.0, maximum=5.0)
    swap = Flag(False, "Swap the end points.")
    side = Choice("right", ["left", "right"], "The side.")

    def run(self, view: ToolView) -> Lines:
        lines = view.lines
        if view.selected is not None:
            across = -self.shift if self.side == "left" else self.shift
            lines[view.selected, :4] += across * np.tile(lines[view.selected, 4:], 2)
        if self.swap:
            lines = lines[:, [2, 3, 0, 1, 4, 5]]
        return Lines(lines[: self.keep])


class Broken(Tool):
    """Fail."""

    name = "Broken"

    def run(self, view: ToolView) -> None:
        raise RuntimeError("out of order")


def _tool(page: _Holder, name: str) -> Locator:
    return page.locator(f'[data-testid="tool"][data-tool="{name}"]')


class TestTools:
    @pytest.mark.parametrize(
        ("button", "method"), [("flip-normals", "run_tool"), ("undo", "undo")]
    )
    def test_nothing_changes_lines_that_are_being_replaced(
        self, page: Page, monkeypatch: pytest.MonkeyPatch, button: str, method: str
    ) -> None:
        create = Session.__init__

        def with_tool(session: Session, *arguments: Any) -> None:
            create(session, *arguments)
            session.add_tool(Trim)

        monkeypatch.setattr(Session, "__init__", with_tool)
        sent = _sent_frames(page)
        session = _edit(page)
        line = _lines_of(session)[3]
        _part(page, "flip-direction").click()
        expect(_steps(page)).to_have_count(1)
        _settled(page)
        release = _hold(monkeypatch, method)

        _part(page, button).click()

        for name in ("move-shift", "move-end-value", "keep", "undo"):
            expect(_part(page, name)).to_be_disabled()
        for name in ("flip-normals", "flip-direction"):
            expect(_part(page, name)).to_be_disabled()
        expect(_part(_tool(page, "Trim lines"), "run")).to_be_disabled()
        _drag(page, _middle(page, line), (0, -30))
        release.set()
        _settled(page)
        assert _asked(sent, "set_line") == 0
        expect(_part(page, "move-shift")).to_be_enabled()
        expect(_part(_tool(page, "Trim lines"), "run")).to_be_enabled()

    def test_a_page_without_tools_says_how_to_add_one(self, page: Page) -> None:
        _load(page)

        _part(page, "tab-tools").click()

        expect(_part(page, "no-tools")).to_contain_text("widget.session.add_tool")
        expect(_part(page, "no-tools")).to_contain_text("installed package")
        expect(_part(page, "tool")).to_have_count(0)

    def test_an_added_tool_has_controls_and_runs(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        widget.session.add_tool(Trim)
        view = _Notebook(page, widget).show()
        session = _session()
        session.detect()
        session.add_tool(Trim)
        _row(view, 3).click()
        _part(view, "tab-tools").click()
        tool = _tool(view, "Trim lines")
        expect(tool).to_contain_text("Keep the first lines and shift the selected one.")
        expect(_part(view, "no-tools")).to_be_hidden()
        keep, shift = _part(tool, "value-keep"), _part(tool, "value-shift")
        expect(keep).to_have_value("100")
        expect(keep).to_have_attribute("min", "1")
        expect(keep).to_have_attribute("max", "200")
        expect(keep).to_have_attribute("step", "1")
        expect(shift).to_have_attribute("min", "-5")
        expect(shift).to_have_attribute("title", "The shift of the selected line.")

        shift.fill("2")
        _part(tool, "value-swap").check()
        _part(tool, "value-side").select_option("left")
        _part(tool, "run").click()

        values = {"keep": 100, "shift": 2.0, "swap": True, "side": "left"}
        session.run_tool("Trim lines", values, selected=3)
        _part(view, "tab-lines").click()
        expect(_steps(view)).to_have_text(["Trim lines"])
        _settled(view)
        _expect_ends(page, 3, _lines_of(session)[3])
        np.testing.assert_array_equal(_lines_of(widget), _lines_of(session))
        expect(_part(view, "canvas")).to_have_attribute("data-selected", "3")
        assert widget.selected == 3

    def test_a_tool_that_leaves_other_lines_drops_the_selection(
        self, page: Page
    ) -> None:
        widget = AnalyzerWidget(_pixels())
        widget.session.add_tool(Trim)
        notebook = _Notebook(page, widget)
        first, second = notebook.show("a"), notebook.show("b")
        _row(first, 3).click()
        _wait_for(page, lambda: widget.selected == 3)
        _part(first, "tab-tools").click()

        _part(_tool(first, "Trim lines"), "value-keep").fill("5")
        _part(_tool(first, "Trim lines"), "run").click()

        for view in (first, second):
            _count(view, 5)
            _settled(view)
            expect(_part(view, "canvas")).to_have_attribute("data-selected", "-1")
        assert widget.selected == -1

    def test_a_refused_value_and_a_failing_tool_are_reported(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        widget.session.add_tool(Trim)
        widget.session.add_tool(Broken)
        view = _Notebook(page, widget).show()
        lines = _lines_of(widget)
        _part(view, "tab-tools").click()

        before = TestWorkspace.bounds(page)
        _part(_tool(view, "Trim lines"), "value-shift").fill("9")
        _part(_tool(view, "Trim lines"), "run").click()

        expect(_part(view, "error")).to_contain_text("shift is at most 5")
        _part(_tool(view, "Broken"), "run").click()
        expect(_part(view, "error")).to_contain_text("out of order")
        _settled(view)
        assert TestWorkspace.bounds(page) == before
        _count(view, len(lines))
        np.testing.assert_array_equal(_lines_of(widget), lines)
        assert widget.session.steps == []

    def test_typed_values_stay_when_the_tools_are_read_again(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        widget.session.add_tool(Trim)
        notebook = _Notebook(page, widget)
        view = notebook.show()
        _part(view, "tab-tools").click()
        _part(_tool(view, "Trim lines"), "value-shift").fill("2")

        widget.session.add_tool(Broken)
        widget.refresh()
        notebook.flush()

        expect(_part(view, "tool")).to_have_count(2)
        _settled(view)
        expect(_part(_tool(view, "Trim lines"), "value-shift")).to_have_value("2")
        expect(_part(_tool(view, "Trim lines"), "value-keep")).to_have_value("100")


_BEST = "Filter by significance"


class Report(Tool):
    """Show one result of each kind."""

    name = "Report"

    def run(self, view: ToolView) -> tuple[ToolResult, ...]:
        count = len(view.lines)
        across = view.lines[:, 2:4] - view.lines[:, :2]
        lengths = np.linalg.norm(across, axis=1)
        ramp = np.tile(np.arange(64, dtype=np.uint8) * 4, (32, 1))
        return (
            Table(
                {"line": np.arange(count), "length": lengths, "kind": ["edge"] * count},
                title="Lengths",
            ),
            Plot(
                Series(np.arange(count), lengths, style="bars", name="length"),
                x_label="line",
                y_label="pixels",
            ),
            Picture(ramp, title="Ramp"),
            Marks(
                points=[[100, 100]],
                segments=[[10, 20, 120, 20]],
                labels=[(100, 100, "here")],
                color="#00ff00",
            ),
        )


class Crowd(Tool):
    """Draw more marks than are drawn anew with every frame."""

    name = "Crowd"

    def run(self, view: ToolView) -> Marks:
        return Marks(segments=[[60, 45, 120, 45]] * 6_000, color="#00ff00")


class Shorten(Tool):
    """Drop the last line and count the rest."""

    name = "Shorten"

    def run(self, view: ToolView) -> tuple[Lines, Table]:
        lines = view.lines[:-1]
        return Lines(lines), Table({"lines": [len(lines)]})


class Once(Tool):
    """Drop the last line, the first time only."""

    name = "Once"
    runs: list[None] = []

    def run(self, view: ToolView) -> Lines:
        self.runs.append(None)
        if len(self.runs) > 1:
            raise RuntimeError("only once")
        return Lines(view.lines[:-1])


class Chosen(Tool):
    """State the selected line."""

    name = "Chosen line"
    follows = True

    def run(self, view: ToolView) -> tuple[ToolResult, ...]:
        if view.selected is None:
            raise ValueError("no line is selected")
        line = view.lines[view.selected]
        return (
            Table({"x1": [line[0]], "y1": [line[1]]}, title=f"Line {view.selected}"),
            Marks(segments=[line[:4]]),
        )


def _offer(monkeypatch: pytest.MonkeyPatch, *tools: type[Tool]) -> None:
    """Give every session of the server these tools."""
    create = Session.__init__

    def with_tools(session: Session, *arguments: Any) -> None:
        create(session, *arguments)
        for tool in tools:
            session.add_tool(tool)

    monkeypatch.setattr(Session, "__init__", with_tools)


class Inherited(Tool):
    """Show nothing, under a name every object of a script knows."""

    name = "constructor"

    def run(self, view: ToolView) -> None:
        return None


def _run_on_page(page: Page, monkeypatch: pytest.MonkeyPatch, name: str) -> Locator:
    """Open the page with both tools, detect and run the one of this name."""
    _offer(monkeypatch, Report, Chosen)
    page.reload()
    _load(page)
    _part(page, "tab-tools").click()
    tool = _tool(page, name)
    _part(tool, "run").click()
    _settled(page)
    return tool


class TestToolWithoutGuide:
    def test_any_name_gets_a_form_without_a_guide(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        _offer(monkeypatch, Inherited)
        page.reload()
        _load(page)

        _part(page, "tab-tools").click()

        tool = _tool(page, "constructor")
        expect(_part(tool, "run")).to_be_enabled()
        expect(tool.locator("button.guide")).to_have_count(0)


class TestResults:
    def test_table_plot_picture_and_marks_are_shown(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        tool = _run_on_page(page, monkeypatch, "Report")
        session = _session()
        lines = session.detect()

        expect(_part(tool, "result")).to_have_count(4)
        table = _part(tool, "result-table")
        expect(table).to_have_attribute("data-rows", str(len(lines)))
        first = table.locator(".result-body .result-row").first.locator("span")
        length = np.linalg.norm(lines[0, 2:4] - lines[0, :2])
        expect(first).to_have_text(["0", f"{length:.6g}", "edge"])
        expect(_part(tool, "result-plot")).to_have_attribute(
            "data-series", str(len(lines))
        )
        expect(_part(tool, "result-picture")).to_have_js_property("width", 64)
        expect(_part(tool, "result-marks")).to_have_text(
            "1 point, 1 segment, 1 label on the image"
        )
        expect(_part(page, "tool-marks")).to_have_attribute("data-marks", "1,1,1")
        _wait_for(page, lambda: _colored_like(_canvas(page), (0, 255, 0)) > 100)
        # the table and the plot take what the tab gives them
        for name in ("result-table", "result-plot"):
            box = _part(tool, name).bounding_box()
            assert box is not None
            assert 100 < box["width"] < 420

    def test_many_marks_follow_the_image(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        _offer(monkeypatch, Crowd)
        page.reload()
        _load(page)
        _part(page, "tab-tools").click()
        _part(_tool(page, "Crowd"), "run").click()
        _settled(page)

        _zoomed(page, 90, 45)

        # moved with the image at first, then drawn anew at its place
        overlay = _part(page, "tool-marks")
        _wait_for(page, lambda: overlay.evaluate("one => one.style.transform") == "")
        green = (0, 255, 0)
        _wait_for(
            page,
            lambda: _inked(page, _canvas(page), *_at(page, 90, 45), green),
        )

    def test_new_lines_take_the_results_along(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        tool = _run_on_page(page, monkeypatch, "Report")
        _row(page, 3).click()
        _settled(page)
        expect(_part(tool, "result")).to_have_count(4)

        _part(page, "tab-lines").click()
        _part(page, "flip-normals").click()

        expect(_part(tool, "result")).to_have_count(0)
        expect(_part(page, "tool-marks")).to_have_attribute("data-marks", "0,0,0")
        _wait_for(page, lambda: _colored_like(_canvas(page), (0, 255, 0)) == 0)

    def test_a_following_tool_follows_the_selection_and_the_lines(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        tool = _run_on_page(page, monkeypatch, "Chosen line")
        caption = tool.locator("figcaption")
        expect(tool.locator(".error")).to_contain_text("no line is selected")

        _row(page, 3).click()
        expect(caption).to_have_text("Line 3")
        expect(tool.locator(".error")).to_have_count(0)
        expect(_part(page, "tool-marks")).to_have_attribute("data-marks", "0,1,0")
        _row(page, 5).click()
        expect(caption).to_have_text("Line 5")

        # a detection drops the selection, so there is nothing to state
        _part(page, "tab-detect").click()
        _part(page, "detect").click()
        _part(page, "tab-tools").click()
        _settled(page)
        _row(page, 2).click()
        expect(caption).to_have_text("Line 2")
        # it made no step
        _part(page, "tab-lines").click()
        expect(_steps(page)).to_have_count(0)

        _part(page, "tab-tools").click()
        _part(tool, "stop").click()
        expect(_part(tool, "result")).to_have_count(0)
        expect(_part(page, "tool-marks")).to_have_attribute("data-marks", "0,0,0")
        _row(page, 4).click()
        _settled(page)
        expect(_part(tool, "result")).to_have_count(0)

    def test_a_repetition_that_fails_partway_keeps_what_ran(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        monkeypatch.setattr(Once, "runs", [])
        _offer(monkeypatch, Shorten, Once)
        page.reload()
        _load(page)
        _part(page, "tab-tools").click()
        tool = _tool(page, "Shorten")
        for name in ("Shorten", "Once"):
            _part(_tool(page, name), "run").click()
            _settled(page)
        _part(page, "tab-detect").click()
        _part(page, "detect").click()
        _settled(page)
        expect(_part(tool, "result")).to_have_count(0)

        _part(page, "tab-lines").click()
        _part(page, "repeat").click()

        expect(_part(page, "error")).to_contain_text("only once")
        _settled(page)
        expect(_part(tool, "result")).to_have_count(1)

    def test_results_from_python_reach_an_open_view(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        widget.session.add_tool(Report)
        notebook = _Notebook(page, widget)
        view = notebook.show()
        _part(view, "tab-tools").click()
        tool = _tool(view, "Report")

        widget.session.run_tool("Report")
        notebook.flush()

        expect(_part(tool, "result")).to_have_count(4)
        expect(_part(view, "tool-marks")).to_have_attribute("data-marks", "1,1,1")


class Fragile(Tool):
    """Drop the last line, or fail where a test says so."""

    name = "Fragile"
    broken = False

    def run(self, view: ToolView) -> Lines:
        if self.broken:
            raise RuntimeError("out of order")
        return Lines(view.lines[:-1])


def _line_tool(page: _Holder, name: str) -> Locator:
    """The form of a tool in the tab of the lines."""
    return page.locator(f'[data-testid="line-tool"][data-tool="{name}"]')


def _run_best(page: _Holder, count: int = 5) -> None:
    """Keep the most significant lines with the page's form."""
    tool = _line_tool(page, _BEST)
    if tool.get_attribute("open") is None:
        tool.locator("summary").click()
    _part(tool, "value-mode").select_option("best")
    _part(tool, "value-count").fill(str(count))
    _part(tool, "run").click()


def _before_colored(shown: NDArray[np.int16]) -> NDArray[np.bool_]:
    """Where an image has the color of the lines before the last step."""
    red, green, blue = shown[..., 0], shown[..., 1], shown[..., 2]
    return (red < 90) & (green > 150) & (blue > 200)


def _drawn_before(page: _Holder, line: NDArray[np.float64]) -> bool:
    """Whether the middle of a line has the color of the lines before."""
    box = _part(page, "canvas").bounding_box()
    assert box is not None
    x, y = _middle(page, line)
    column, row = int(x - box["x"]), int(y - box["y"])
    near = _canvas(page)[row - 2 : row + 3, column - 2 : column + 3]
    return bool(_before_colored(near).any())


class TestOptimize:
    def test_the_built_in_tools_are_beside_the_lines(self, page: Page) -> None:
        _load(page)
        _part(page, "tab-lines").click()

        forms = _part(_part(page, "panel-lines"), "line-tool")

        names = ["Optimize position", "Join broken lines", _BEST]
        expect(forms.locator("summary")).to_have_text(names)
        expect(_part(_part(page, "panel-tools"), "line-tool")).to_have_count(0)
        # closed until a person asks for one, so that the tab stays short
        for name in names:
            expect(_part(_line_tool(page, name), "run")).to_be_hidden()
        tool = _line_tool(page, "Join broken lines")
        tool.locator("summary").click()
        expect(_part(tool, "value-max_dist")).to_have_value("20")
        expect(_part(tool, "run")).to_be_enabled()

    def test_a_filter_runs_and_holds_the_other_controls(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        release = _hold(monkeypatch, "run_tool")

        _run_best(page)

        for name in ("Optimize position", "Join broken lines", _BEST):
            expect(_part(_line_tool(page, name), "run")).to_be_disabled()
        expect(_part(page, "flip-normals")).to_be_disabled()
        release.set()
        _settled(page)
        session.run_tool(_BEST, {"mode": "best", "count": 5})
        _count(page, 5)
        _expect_ends(page, 0, _lines_of(session)[0])
        expect(_steps(page)).to_have_text([_BEST])
        (request,) = _requests(sent, "run_tool")
        assert request["values"]["count"] == 5
        assert request["selected"] == 3

    def test_the_lines_before_a_step_are_drawn_on_request(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _edit(page)
        lines = _lines_of(session)
        session.run_tool(_BEST, {"mode": "best", "count": 5})
        kept = _lines_of(session)
        removed = next(row for row in lines if not (kept == row).all(axis=1).any())
        _run_best(page)
        _count(page, 5)
        _settled(page)
        canvas = _part(page, "canvas")
        # nothing is asked for while nobody looks
        assert _asked(sent, "before") == 0
        assert canvas.get_attribute("data-before") is None
        assert not _drawn_before(page, removed)

        _part(page, "show-before").check()

        expect(canvas).to_have_attribute("data-before", str(len(lines)))
        _settled(page)
        assert _drawn_before(page, removed)
        assert not _drawn_before(page, kept[0])

        _part(page, "flip-normals").click()
        expect(canvas).to_have_attribute("data-before", "5")
        _settled(page)
        _part(page, "undo").click()
        expect(canvas).to_have_attribute("data-before", str(len(lines)))
        _settled(page)
        _part(page, "undo").click()
        _count(page, len(lines))
        _settled(page)
        assert canvas.get_attribute("data-before") is None
        assert not _before_colored(_canvas(page)).any()

        _run_best(page)
        expect(canvas).to_have_attribute("data-before", str(len(lines)))
        _settled(page)
        _part(page, "tab-detect").click()
        _part(page, "detect").click()
        _count(page, len(lines))
        _settled(page)
        assert canvas.get_attribute("data-before") is None
        assert not _before_colored(_canvas(page)).any()

    def test_the_lines_before_go_when_no_longer_asked_for(self, page: Page) -> None:
        _edit(page)
        _part(page, "show-before").check()
        _run_best(page)
        canvas = _part(page, "canvas")
        expect(canvas).to_have_attribute("data-before", re.compile(r"^\d+$"))
        _settled(page)

        _part(page, "show-before").uncheck()

        _settled(page)
        assert canvas.get_attribute("data-before") is None
        assert not _before_colored(_canvas(page)).any()

    def test_the_tool_steps_are_repeated_on_a_new_detection(self, page: Page) -> None:
        session = _edit(page)
        repeat = _part(page, "repeat")
        _run_best(page)
        session.run_tool(_BEST, {"mode": "best", "count": 5})
        _count(page, 5)
        _part(page, "flip-normals").click()
        session.run_tool("Flip normals")
        expect(_steps(page)).to_have_count(2)
        _settled(page)
        # there is nothing to repeat before the steps are dropped
        expect(repeat).to_be_hidden()

        _part(page, "tab-detect").click()
        _set(page, "param-edge_min_pixels", "30")
        session.set_parameters({"edge_min_pixels": 30})
        _count(page, len(session.detect()))
        _settled(page)
        _part(page, "tab-lines").click()
        expect(repeat).to_have_text("Repeat 2 steps")
        expect(repeat).to_have_attribute("title", f"{_BEST}, Flip normals")

        repeat.click()

        session.repeat_steps()
        expect(_steps(page)).to_have_text([_BEST, "Flip normals"])
        _count(page, len(_lines_of(session)))
        _settled(page)
        _expect_ends(page, 0, _lines_of(session)[0])
        # not twice, until what it has done is undone
        expect(repeat).to_be_hidden()
        for left in (1, 0):
            _part(page, "undo").click()
            expect(_steps(page)).to_have_count(left)
            _settled(page)
        expect(repeat).to_have_text("Repeat 2 steps")
        _load(page)
        expect(repeat).to_be_hidden()

    def test_a_repetition_that_fails_shows_what_it_has_done(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        create = Session.__init__

        def with_tool(session: Session, *arguments: Any) -> None:
            create(session, *arguments)
            session.add_tool(Fragile)

        monkeypatch.setattr(Session, "__init__", with_tool)
        page.reload()  # a session that has the tool
        session = _edit(page)
        lines = _lines_of(session)
        _part(page, "flip-direction").click()
        expect(_steps(page)).to_have_count(1)
        _part(page, "tab-tools").click()
        _part(_tool(page, "Fragile"), "run").click()
        _count(page, len(lines) - 1)
        _part(page, "tab-detect").click()
        _part(page, "detect").click()
        _count(page, len(lines))
        _settled(page)
        monkeypatch.setattr(Fragile, "broken", True)
        _part(page, "tab-lines").click()

        _part(page, "repeat").click()

        expect(_part(page, "error")).to_contain_text("out of order")
        _settled(page)
        expect(_steps(page)).to_have_text(["Flip direction"])
        session.run_tool("Flip direction")
        _expect_ends(page, 3, _lines_of(session)[3])
        expect(_part(page, "repeat")).to_be_hidden()

    def test_a_view_offers_what_python_can_repeat(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        widget.session.run_tool("Flip normals")
        widget.session.detect()

        view = _Notebook(page, widget).show()

        _part(view, "tab-lines").click()
        expect(_part(view, "repeat")).to_have_text("Repeat 1 step")


# What a notebook's front end gives the widget's script: the model that all
# views of one widget share. Its messages go to the real widget in Python.
_NOTEBOOK = """
async ({ source, selected, more }) => {
  const url = URL.createObjectURL(new Blob([source], { type: "text/javascript" }));
  const widget = (await import(url)).default;
  const state = { selected, ...more };
  const changed = new Set();
  const listeners = new Map();
  const of = (name) => listeners.get(name) ?? listeners.set(name, new Set()).get(name);
  const emit = (name, ...values) => [...of(name)].forEach((call) => call(...values));
  const change = (name, value) => {
    if (state[name] !== value) {
      state[name] = value;
      emit(`change:${name}`);
    }
  };
  const text = (buffer) => btoa(Array.from(new Uint8Array(buffer),
    (byte) => String.fromCharCode(byte)).join(""));
  // as in ipywidgets: until the kernel has echoed what was saved, its older
  // value of that attribute is not taken
  const unechoed = new Map();
  const count = (name, by) => unechoed.set(name, (unechoed.get(name) ?? 0) + by);
  const binary = (encoded) =>
    new DataView(Uint8Array.from(atob(encoded), (c) => c.charCodeAt(0)).buffer);
  let held = null;
  const deliver = (messages) => {
    for (const { data, buffers } of messages) {
      if (data.method === "custom") {
        emit("msg:custom", data.content, buffers.map(binary));
      } else if (data.method === "echo_update") {
        Object.keys(data.state).forEach((name) => count(name, -1));
      } else {
        Object.entries(data.state)
          .filter(([name]) => !(unechoed.get(name) > 0))
          .forEach(([name, value]) => change(name, value));
      }
    }
  };
  window.fromKernel = (messages) =>
    held === null ? deliver(messages) : held.push(...messages);
  window.hold = () => (held = []);
  window.release = () => {
    const messages = held;
    held = null;
    deliver(messages);
  };
  const toKernel = async (data, buffers) =>
    window.fromKernel(await window.kernel(data, buffers.map(text)));
  const model = {
    get: (name) => state[name],
    set: (name, value) => {
      if (state[name] !== value) {
        changed.add(name);
        change(name, value);
      }
    },
    save_changes: () => {
      if (changed.size > 0) {
        const values = Object.fromEntries([...changed].map((n) => [n, state[n]]));
        changed.forEach((name) => count(name, 1));
        changed.clear();
        void toKernel({ method: "update", state: values, buffer_paths: [] }, []);
      }
    },
    send: (content, callbacks, buffers = []) =>
      void toKernel({ method: "custom", content }, buffers),
    on: (name, call) => of(name).add(call),
    off: (name, call) => of(name).delete(call),
  };
  const removals = {};
  window.show = (id) => {
    const element = document.getElementById(id);
    removals[id] = widget.render({ model, el: element });
  };
  window.remove = (id) => removals[id]();
  window.listening = () =>
    [...listeners.values()].reduce((sum, calls) => sum + calls.size, 0);
}
"""


def _arrow_pixels(shown: NDArray[np.int16]) -> int:
    """Count the pixels in the color of an arrow."""
    red, green, blue = shown[..., 0], shown[..., 1], shown[..., 2]
    return int(((green - red > 60) & (green - blue > 40)).sum())


#: The block the page's arrows start with; a session's own default is 1.
_CELL = 8


def _arrows_drawn(page: _Holder, session: Session, **values: Any) -> None:
    """Wait until the page draws as many arrows as the session makes."""
    count = len(session.gradient_arrows(**{"cell": _CELL, **values}))
    assert count > 0
    expect(_part(page, "canvas")).to_have_attribute("data-arrows", str(count))
    _settled(page)


class TestArrows:
    def test_they_are_switched_on_and_off(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session()
        _load(page)
        switch = _part(page, "arrows")
        expect(switch).not_to_be_checked()
        expect(_part(page, "arrow-values")).to_be_hidden()
        assert _asked(sent, "arrows") == 0
        assert _arrow_pixels(_canvas(page)) == 0

        switch.check()

        _arrows_drawn(page, session)
        assert _asked(sent, "arrows") == 1
        # readable with the image fitted
        assert _arrow_pixels(_canvas(page)) > 100
        for name, value in (("arrow-cell", "8"), ("arrow-threshold", "10")):
            expect(_part(page, name)).to_have_value(value)
        expect(_part(page, "arrow-scaled")).to_be_checked()

        _set(page, "arrow-cell", "10")

        _arrows_drawn(page, session, cell=10)
        assert _arrow_pixels(_canvas(page)) > 100

        switch.uncheck()

        expect(_part(page, "arrow-values")).to_be_hidden()
        assert _part(page, "canvas").get_attribute("data-arrows") is None
        _wait_for(page, lambda: _arrow_pixels(_canvas(page)) == 0)

    def test_the_phase_of_a_quadrature_detector_is_drawn(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session()
        _load(page)
        count = _choose(page, "LsdEL QFSt Odd", session)
        _part(page, "arrows").check()
        _arrows_drawn(page, session)

        _part(page, "arrow-source").select_option("phase")

        expected = len(session.phase_arrows(cell=_CELL))
        canvas = _part(page, "canvas")
        expect(canvas).to_have_attribute("data-arrows", str(expected))
        assert _requests(sent, "arrows")[-1]["source"] == "phase"

        _part(page, "arrow-source").select_option("phase_direction")

        expected = len(session.phase_arrows(cell=_CELL, direction=True))
        _wait_for(page, lambda: _asked(sent, "arrows") == 3)
        _settled(page)
        expect(canvas).to_have_attribute("data-arrows", str(expected))

        # a detector without a phase: the arrows go, and it says why
        _choose(page, "LsdCC", session)
        assert count > 0
        expect(_part(page, "error")).to_contain_text("no layer 'phase'")
        assert canvas.get_attribute("data-arrows") is None

    def test_a_phase_that_cannot_be_drawn_keeps_the_gradient(self, page: Page) -> None:
        session = _session()
        _load(page)
        _part(page, "arrows").check()
        _arrows_drawn(page, session)

        _part(page, "arrow-source").select_option("phase")

        expect(_part(page, "error")).to_contain_text("no layer 'phase'")
        expect(_part(page, "arrow-source")).to_have_value("gradient")
        _arrows_drawn(page, session)

    def test_each_value_is_asked_with(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session(_textured())
        _load(page, _textured())
        _part(page, "arrows").check()
        _arrows_drawn(page, session)

        _set(page, "arrow-cell", "4")
        _arrows_drawn(page, session, cell=4)
        _set(page, "arrow-threshold", "200")
        _arrows_drawn(page, session, cell=4, threshold=200)
        _part(page, "arrow-scaled").uncheck()
        _wait_for(page, lambda: _asked(sent, "arrows") == 4)

        asked = _requests(sent, "arrows")[-1]
        assert (asked["cell"], asked["threshold"], asked["scaled"]) == (4, 200, False)

    def test_they_stay_with_the_prepared_image(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session()
        _load(page)
        _part(page, "arrows").check()
        _set(page, "arrow-cell", "3")
        _arrows_drawn(page, session, cell=3)
        asked = _asked(sent, "arrows")
        plain = len(session.gradient_arrows(cell=3))

        # neither a detection, a parameter, a layer nor the view asks again
        _part(page, "detect").click()
        _settled(page)
        _set(page, "param-edge_min_pixels", "30")
        _settled(page)
        _part(page, "layer").select_option("mag")
        _settled(page)
        _drag(page, _at(page, 100, 100), (30, 20))
        page.mouse.wheel(0, -300)
        _settled(page)
        assert _asked(sent, "arrows") == asked
        expect(_part(page, "canvas")).to_have_attribute("data-arrows", str(plain))

        _set(page, "blur", "3")

        session.set_preprocessing(blur=3)
        assert len(session.gradient_arrows(cell=3)) != plain
        _arrows_drawn(page, session, cell=3)

        other = _textured()
        _load(page, other)
        session.load_image(_png(other))
        _arrows_drawn(page, session, cell=3)

    def test_a_refused_value_is_reported(self, page: Page) -> None:
        session = _session()
        _load(page)
        _part(page, "arrows").check()
        _arrows_drawn(page, session)

        _set(page, "arrow-cell", "0")

        expect(_part(page, "error")).to_contain_text("cell is a whole number")
        expect(_part(page, "arrow-cell")).to_have_value("8")
        _arrows_drawn(page, session)

    def test_a_late_answer_is_dropped(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        session = _session()
        _load(page)
        release = _hold(monkeypatch, "gradient_arrows")

        _part(page, "arrows").check()
        _wait_for(page, lambda: _asked(sent, "arrows") == 1)
        for cell in ("2", "5", "4"):
            _set(page, "arrow-cell", cell)
        page.wait_for_timeout(100)
        assert _asked(sent, "arrows") == 1
        assert _part(page, "canvas").get_attribute("data-arrows") is None
        release.set()

        _arrows_drawn(page, session, cell=4)
        assert _asked(sent, "arrows") == 2

    def test_another_view_takes_a_blur_back_under_a_layer(self, page: Page) -> None:
        widget = AnalyzerWidget(_png(_pixels()))
        notebook = _Notebook(page, widget)
        first, second = notebook.show("a"), notebook.show("b")
        _part(first, "layer").select_option("mag")
        _part(first, "arrows").check()
        _set(first, "arrow-cell", "3")
        _arrows_drawn(first, widget.session, cell=3)
        sharp = len(widget.session.gradient_arrows(cell=3))
        _set(first, "blur", "3")
        _wait_for(page, lambda: widget.session.preprocessing.blur == 3)
        assert len(widget.session.gradient_arrows(cell=3)) != sharp
        _arrows_drawn(first, widget.session, cell=3)
        _settled(second)

        _set(second, "blur", "0")

        _wait_for(page, lambda: widget.session.preprocessing.blur == 0)
        _arrows_drawn(first, widget.session, cell=3)

    def test_python_changes_the_image_of_a_widget(self, page: Page) -> None:
        widget = AnalyzerWidget(_png(_pixels()))
        notebook = _Notebook(page, widget)
        view = notebook.show()
        _part(view, "arrows").check()
        _arrows_drawn(view, widget.session)

        widget.session.load_image(_png(_textured()))
        widget.refresh()
        notebook.flush()

        _arrows_drawn(view, widget.session)


def _numbers(page: _Holder, name: str, attribute: str) -> list[float]:
    """The numbers an element states in an attribute, none where it has none."""
    text = _part(page, name).get_attribute(attribute)
    return [] if not text else [float(value) for value in text.split(",")]


def _shows(
    page: Page, name: str, attribute: str, values: NDArray[np.float64] | list[float]
) -> None:
    """Wait until an element states these numbers."""
    expected = pytest.approx(np.asarray(values).tolist(), abs=1e-6, nan_ok=True)
    _wait_for(page, lambda: _numbers(page, name, attribute) == expected)


def _length(row: NDArray[np.float64]) -> float:
    return float(np.hypot(*(row[2:4] - row[:2])))


def _along(
    session: Session, line: int, step: float = 1.0, **values: Any
) -> NDArray[np.float64]:
    """The values along a line, one every ``step`` pixels from its first end."""
    move = values.get("move")
    row = _lines_of(session)[line] if move is None else session.moved_line(line, **move)
    positions = np.arange(int(_length(row) / step + 1e-9) + 1) * step
    sampled = session.line_samples(line, positions, [0.0], **values)
    return np.asarray(sampled[0], dtype=np.float64)


def _across(
    session: Session,
    line: int,
    share: float,
    offsets: list[float] | None = None,
    **values: Any,
) -> NDArray[np.float64]:
    """The cross-section at a share of a line's length."""
    position = share * _length(_lines_of(session)[line])
    chosen = _OFFSETS if offsets is None else offsets
    sampled = session.line_samples(line, [position], chosen, **values)
    return np.asarray(sampled[:, 0], dtype=np.float64)


def _marked(
    page: Page, row: NDArray[np.float64], share: float, reach: float = 5.0
) -> None:
    """Wait until the image marks a share of a line, across the range."""

    def there() -> bool:
        ends = _numbers(page, "canvas", "data-mark")
        if not ends:
            return False
        first, second = np.array(ends[:2]), np.array(ends[2:])
        along = (row[2:4] - row[:2]) / _length(row)
        at = row[:2] + share * (row[2:4] - row[:2])
        return bool(
            np.allclose((first + second) / 2, at, atol=1e-3)
            and abs(np.hypot(*(second - first)) - 2 * reach) < 1e-3
            and abs(float(along @ (second - first))) < 1e-3
        )

    _wait_for(page, there)


def _full(page: Page, line: int = 3) -> Session:
    """Load the image, show the full profile and select a line.

    :return: A session with the page's lines.
    """
    session = _session()
    session.detect()
    _load(page)
    _part(page, "full").check()
    _row(page, line).click()
    return session


def _bounds(page: _Holder) -> list[float]:
    return _numbers(page, "profile", "data-bounds")


class TestProfilePlot:
    def test_the_deviation_is_hidden_on_request(self, page: Page) -> None:
        sent = _sent_frames(page)
        _full(page)
        expect(_part(page, "profile")).to_have_attribute("data-line", "3")
        _settled(page)
        sent.clear()
        with_band = _shot(page, "profile")
        wide = _bounds(page)

        _part(page, "profile-deviation").uncheck()

        expect(_part(page, "profile")).to_have_attribute("data-deviation", "false")
        assert (_shot(page, "profile") != with_band).any()
        narrow = _bounds(page)
        assert narrow[1] - narrow[0] < wide[1] - wide[0]
        assert sent == []

    def test_the_axis_is_held_while_it_does_not_fit(self, page: Page) -> None:
        _full(page)
        expect(_part(page, "profile")).to_have_attribute("data-line", "3")
        _settled(page)
        fitted = _bounds(page)
        expect(_part(page, "profile-fit")).to_be_disabled()

        _part(page, "profile-autofit").uncheck()
        _part(page, "profile-deviation").uncheck()

        assert _bounds(page) == fitted
        _part(page, "profile-fit").click()
        assert _bounds(page) != fitted
        _part(page, "profile-autofit").check()
        expect(_part(page, "profile-fit")).to_be_disabled()


class TestFullProfile:
    def test_a_very_long_line_is_sampled_at_ten_thousand_places(
        self, page: Page
    ) -> None:
        # 12,000 pixels at a tenth of a pixel would be a request past 1 MiB
        pixels = np.zeros((64, 12000), dtype=np.uint8)
        pixels[32:] = 200
        session = _session(pixels)
        row = session.detect()[0]
        _load(page, pixels)
        _part(page, "full").check()
        _set(page, "profile-step", "0.1")

        _row(page, 0).click()

        positions = np.linspace(0.0, _length(row), 10_000)
        sampled = session.line_samples(0, positions, [0.0])
        _shows(page, "along", "data-values", sampled[0])
        _settled(page)
        expect(_part(page, "error")).to_have_text("")

    def test_it_is_folded_until_asked_for(self, page: Page) -> None:
        sent = _sent_frames(page)
        _load(page)
        _row(page, 3).click()
        expect(_part(page, "profile")).to_have_attribute("data-line", "3")
        _settled(page)
        for name in ("full", "along", "position", "profile-values"):
            if name == "full":
                expect(_part(page, name)).not_to_be_checked()
            else:
                expect(_part(page, name)).to_be_hidden()
        assert _asked(sent, "line_samples") == 0
        assert _part(page, "canvas").get_attribute("data-mark") is None

        _part(page, "full").check()

        for name in ("along", "position", "profile-values"):
            expect(_part(page, name)).to_be_visible()
        expect(_part(page, "along")).to_have_attribute("data-line", "3")
        _settled(page)
        assert _asked(sent, "line_samples") == 2

        _part(page, "full").uncheck()
        _row(page, 7).click()

        expect(_part(page, "profile")).to_have_attribute("data-line", "7")
        _settled(page)
        expect(_part(page, "along")).to_be_hidden()
        assert _part(page, "canvas").get_attribute("data-mark") is None
        assert _asked(sent, "line_samples") == 2

    def test_a_position_is_chosen(self, page: Page) -> None:
        session = _full(page)
        row = _lines_of(session)[3]

        for share in (0.5, 0.25):
            _part(page, "position").fill(str(int(share * 1000)))

            cross = _across(session, 3, share)
            _shows(page, "profile", "data-cross", cross)
            _shows(page, "along", "data-values", _along(session, 3))
            _shows(page, "value-at", "data-value", [float(cross[5])])
            expect(_part(page, "value-at")).to_contain_text(
                f"at {share * _length(row):.1f} px"
            )
            _marked(page, row, share)
        shown = _shot(page, "profile")
        red = (shown[..., 0] > 180) & (shown[..., 1] < 90) & (shown[..., 2] < 90)
        assert int(red.sum()) > 20

        _row(page, 7).click()

        # the position is kept as a share of the next line's length
        _shows(page, "profile", "data-cross", _across(session, 7, 0.25))
        _marked(page, _lines_of(session)[7], 0.25)

        page.mouse.click(*_at(page, 5, 5))

        expect(_part(page, "value-at")).to_have_text("")
        assert _part(page, "canvas").get_attribute("data-mark") is None
        assert _part(page, "along").get_attribute("data-values") is None

    def test_a_wider_range_and_finer_offsets(self, page: Page) -> None:
        session = _full(page)

        _set(page, "profile-range", "8")
        _set(page, "profile-per", "4")

        offsets = [at / 4 for at in range(-32, 33)]
        _shows(page, "profile", "data-offsets", offsets)
        mean, _ = session.profile(3, offsets)
        _shows(page, "profile", "data-mean", mean)
        _shows(page, "profile", "data-cross", _across(session, 3, 0.5, offsets))
        _marked(page, _lines_of(session)[3], 0.5, reach=8)

    def test_the_sampling_and_interpolation_are_asked_with(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _full(page)

        _set(page, "profile-step", "2.5")
        _part(page, "profile-interpolation").select_option("bicubic")

        along = _along(session, 3, 2.5, interpolation="bicubic")
        _shows(page, "along", "data-values", along)
        mean, _ = session.profile(3, _OFFSETS, step=2.5, interpolation="bicubic")
        _shows(page, "profile", "data-mean", mean)
        across = _across(session, 3, 0.5, interpolation="bicubic")
        _shows(page, "profile", "data-cross", across)
        asked = _requests(sent, "profile")[-1]
        assert (asked["step"], asked["interpolation"]) == (2.5, "bicubic")

    def test_the_values_are_held_in_their_range(self, page: Page) -> None:
        _full(page)

        for name, given, used in (
            ("profile-range", "500", "50"),
            ("profile-range", "-1", "1"),
            ("profile-per", "100", "40"),
            ("profile-per", "2.4", "2"),
            ("profile-step", "0", "0.1"),
        ):
            _set(page, name, given)
            expect(_part(page, name)).to_have_value(used)
        _settled(page)
        expect(_part(page, "error")).to_have_text("")

    def test_the_shown_layer_is_sampled(self, page: Page) -> None:
        session = _full(page)

        _part(page, "layer").select_option("mag")

        expect(_part(page, "along")).to_have_attribute("data-layer", "mag")
        _shows(page, "along", "data-values", _along(session, 3, layer="mag"))
        _shows(page, "profile", "data-cross", _across(session, 3, 0.5, layer="mag"))

    def test_it_follows_a_move_and_an_undo(self, page: Page) -> None:
        session = _full(page)
        row = _lines_of(session)[3].copy()
        _part(page, "tab-lines").click()

        _part(page, "move-end").fill("-10")

        move = {"end": -10.0}
        moved = session.moved_line(3, **move)
        _shows(page, "along", "data-values", _along(session, 3, move=move))
        _marked(page, moved, 0.5)

        _part(page, "keep").click()

        session.move_line(3, **move)
        _shows(page, "along", "data-values", _along(session, 3))
        _marked(page, moved, 0.5)

        _part(page, "undo").click()

        session.undo()
        _shows(page, "along", "data-values", _along(session, 3))
        _marked(page, row, 0.5)

    def test_the_cross_section_follows_a_slider_faster_than_the_answers(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        session = _full(page)
        _shows(page, "profile", "data-cross", _across(session, 3, 0.5))
        _settled(page)
        asked = _asked(sent, "line_samples")
        # before the calls are held, which would hold these too
        crosses = {share: _across(session, 3, share) for share in (0.6, 0.7, 0.8)}
        calls = _OneAtATime(monkeypatch, "line_samples")

        _part(page, "position").fill("600")
        _wait_for(page, lambda: _asked(sent, "line_samples") == asked + 1)
        # the slider has moved on each time an answer arrives, which still shows
        for answered, next_value in ((0.6, "700"), (0.7, "800")):
            _part(page, "position").fill(next_value)
            calls.release()
            _shows(page, "profile", "data-cross", crosses[answered])
            expect(_part(page, "value-at")).to_contain_text(
                f"at {answered * _length(_lines_of(session)[3]):.1f} px"
            )
        calls.release()

        _shows(page, "profile", "data-cross", crosses[0.8])
        _settled(page)
        assert _asked(sent, "line_samples") == asked + 3

    def test_one_cross_section_is_asked_for_at_a_time(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        session = _full(page)
        _shows(page, "profile", "data-cross", _across(session, 3, 0.5))
        _settled(page)
        asked = _asked(sent, "line_samples")
        release = _hold(monkeypatch, "line_samples")

        for value in ("600", "700", "800", "900"):
            _part(page, "position").fill(value)
        _wait_for(page, lambda: _asked(sent, "line_samples") == asked + 1)
        page.wait_for_timeout(100)
        assert _asked(sent, "line_samples") == asked + 1
        # the image follows the pointer at once
        _marked(page, _lines_of(session)[3], 0.9)
        release.set()

        _shows(page, "profile", "data-cross", _across(session, 3, 0.9))
        _settled(page)
        assert _asked(sent, "line_samples") == asked + 2


def _surface_of(page: Page, session: Session, line: int, **values: Any) -> None:
    """Wait until the page draws the surface the session gives for a line."""
    expected = session.quality_surface(line, **values)
    surface = _part(page, "surface")
    expect(surface).to_have_attribute("data-line", str(line))
    _shows(page, "surface", "data-value", [expected.value])
    best = [expected.best_shift, expected.best_rotation, expected.best_value]
    _shows(page, "surface", "data-best", best)
    grid = [float(expected.values.min()), float(expected.values.max())]
    _shows(page, "surface", "data-grid", [len(expected.values), *grid])


def _surface(page: Page, line: int = 3) -> Session:
    """Load the image, show the surface view and select a line.

    :return: A session with the page's lines.
    """
    session = _session()
    session.detect()
    _load(page)
    _part(page, "show-surface").click()
    _row(page, line).click()
    return session


def _colors(shot: NDArray[np.int16]) -> int:
    return len(np.unique(shot.reshape(-1, 3), axis=0))


class TestSurface:
    def test_a_chosen_line_is_drawn_with_both_marks(self, page: Page) -> None:
        session = _session()
        session.detect()
        _load(page)
        expect(_part(page, "surface")).to_be_hidden()

        _part(page, "show-surface").click()

        expect(_part(page, "show-surface")).to_have_attribute("aria-selected", "true")
        expect(_part(page, "profile")).to_be_hidden()
        expect(_part(page, "surface-caption")).to_contain_text("Select a line")
        assert _colors(_shot(page, "surface")) == 1

        _row(page, 3).click()

        _surface_of(page, session, 3)
        expect(_part(page, "surface-current")).to_contain_text(
            "current: shift 0 px, rotation 0\u00b0, value "
        )
        expect(_part(page, "surface-best")).to_contain_text("best: shift ")
        expect(_part(page, "surface-range")).to_contain_text("values ")
        _settled(page)
        assert _colors(_shot(page, "surface")) > 50

    def test_the_source_and_the_samples_are_asked_with(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _surface(page)
        _surface_of(page, session, 3)
        expect(_part(page, "surface-source")).to_have_value("sobel")

        _part(page, "surface-source").select_option("mag")
        _surface_of(page, session, 3, layer="mag")
        _part(page, "surface-count").check()
        _set(page, "surface-step", "7")
        _part(page, "surface-fast").check()

        _surface_of(page, session, 3, layer="mag", points=7, fast=True)
        asked = _requests(sent, "surface")[-1]
        assert (asked["layer"], asked["points"], asked["fast"]) == ("mag", 7, True)
        assert "step" not in asked

    def test_another_style_is_drawn_without_asking(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _surface(page)
        _surface_of(page, session, 3)
        _settled(page)
        surface = _part(page, "surface")
        expect(surface).to_have_attribute("data-style", "filled mesh")
        sent.clear()
        first = _shot(page, "surface")

        for name in ("filled", "wireframe", "hidden line", "points", "no plot"):
            _part(page, "surface-style").select_option(name)
            expect(surface).to_have_attribute("data-style", name)
            assert (_shot(page, "surface") != first).any()
        _part(page, "surface-style").select_option("filled mesh")
        for name in ("box", "none"):
            _part(page, "surface-frame").select_option(name)
            expect(surface).to_have_attribute("data-frame", name)
            assert (_shot(page, "surface") != first).any()
        for side, view in (("shift", "0,0"), ("rotation", "-90,0")):
            _part(page, f"surface-side-{side}").click()
            expect(surface).to_have_attribute("data-view", view)

        assert sent == []

    def test_it_is_turned_and_reset(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _surface(page)
        _surface_of(page, session, 3)
        _settled(page)
        surface = _part(page, "surface")
        expect(surface).to_have_attribute("data-view", "-35,30")
        first = _shot(page, "surface")
        box = surface.bounding_box()
        assert box is not None
        middle = (box["x"] + box["width"] / 2, box["y"] + box["height"] / 2)

        page.mouse.move(*middle)
        page.mouse.down()
        page.mouse.move(middle[0] + 80, middle[1] + 40, steps=4)
        page.mouse.up()

        expect(surface).to_have_attribute("data-view", "5,50")
        _wait_for(page, lambda: bool((_shot(page, "surface") != first).any()))
        # neither a press without the button nor a turn past the top does more
        page.mouse.move(*middle)
        expect(surface).to_have_attribute("data-view", "5,50")
        # within the window: outside it Firefox reports the pointer at its corner,
        # so the drag starts at the top of the plot, which is low in the page
        page.mouse.move(middle[0], box["y"] + 5)
        page.mouse.down()
        page.mouse.move(middle[0], box["y"] + 95, steps=2)
        page.mouse.up()
        expect(surface).to_have_attribute("data-view", "5,90")

        _part(page, "surface-reset").click()

        expect(surface).to_have_attribute("data-view", "-35,30")
        _wait_for(page, lambda: bool((_shot(page, "surface") == first).all()))
        assert _asked(sent, "surface") == 1

    def test_nothing_is_asked_while_another_view_is_shown(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session()
        session.detect()
        _load(page)
        _part(page, "full").check()
        _row(page, 3).click()
        expect(_part(page, "along")).to_have_attribute("data-line", "3")
        _settled(page)
        assert _asked(sent, "surface") == 0

        _part(page, "show-surface").click()
        expect(_part(page, "full")).to_be_hidden()
        _surface_of(page, session, 3)
        _settled(page)
        profiles, samples = _asked(sent, "profile"), _asked(sent, "line_samples")
        _row(page, 7).click()
        _surface_of(page, session, 7)
        _settled(page)
        assert _asked(sent, "surface") == 2
        assert _asked(sent, "profile") == profiles
        assert _asked(sent, "line_samples") == samples
        assert _part(page, "canvas").get_attribute("data-mark") is None

        _part(page, "show-profile").click()

        expect(_part(page, "profile")).to_have_attribute("data-line", "7")
        _row(page, 5).click()
        expect(_part(page, "profile")).to_have_attribute("data-line", "5")
        _settled(page)
        assert _asked(sent, "surface") == 2

    def test_the_values_are_asked_with(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _surface(page)
        for name, value in (("shift", "1"), ("rotation", "1"), ("samples", "41")):
            expect(_part(page, f"surface-{name}")).to_have_value(value)
        expect(_part(page, "surface-interpolation")).to_have_value("bilinear")

        _set(page, "surface-shift", "2")
        _set(page, "surface-rotation", "3")
        _set(page, "surface-samples", "21")
        _part(page, "surface-interpolation").select_option("bicubic")

        values = {"shift": 2.0, "rotation": 3.0, "samples": 21}
        _surface_of(page, session, 3, interpolation="bicubic", **values)
        asked = _requests(sent, "surface")[-1]
        assert {name: asked[name] for name in values} == values
        assert asked["interpolation"] == "bicubic"

    def test_a_refused_value_is_reported(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _surface(page)
        _surface_of(page, session, 3)

        _set(page, "surface-samples", "4")

        expect(_part(page, "error")).to_contain_text("samples is")
        expect(_part(page, "surface-samples")).to_have_value("41")
        _settled(page)
        _surface_of(page, session, 3)
        # what is drawn is not asked for again
        assert _asked(sent, "surface") == 2

    def test_it_follows_a_move_an_undo_and_a_detection(self, page: Page) -> None:
        session = _surface(page)
        _surface_of(page, session, 3)
        _part(page, "tab-lines").click()

        _part(page, "move-shift").fill("0.5")

        move = {"shift": 0.5}
        _surface_of(page, session, 3, move=move)

        _part(page, "keep").click()
        session.move_line(3, **move)
        _surface_of(page, session, 3)

        _part(page, "undo").click()
        session.undo()
        _surface_of(page, session, 3)

        _part(page, "tab-detect").click()
        _set(page, "blur", "3")

        expect(_part(page, "surface-caption")).to_contain_text("Select a line")
        assert _part(page, "surface").get_attribute("data-line") is None
        _settled(page)
        _row(page, 3).click()
        session.set_preprocessing(blur=3)
        session.detect()
        _surface_of(page, session, 3)

    def test_a_refused_move_is_asked_for_once(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _surface(page)
        _surface_of(page, session, 3)
        _part(page, "tab-lines").click()

        _part(page, "move-end-value").fill("-500")

        expect(_part(page, "error")).to_contain_text("no line of a finite length")
        _settled(page)
        page.wait_for_timeout(300)
        assert _asked(sent, "surface") == 2
        # the surface of the line as it was is not that of the refused move
        assert _part(page, "surface").get_attribute("data-line") is None

        _part(page, "move-end-value").fill("0")

        _surface_of(page, session, 3)
        _settled(page)
        assert _asked(sent, "surface") == 3

    @pytest.mark.parametrize("values", [False, True])
    def test_a_failure_for_a_moved_line_ends(
        self, page: Page, monkeypatch: pytest.MonkeyPatch, values: bool
    ) -> None:
        sent = _sent_frames(page)
        session = _surface(page)
        _surface_of(page, session, 3)

        def broken(*arguments: Any, **options: Any) -> Any:
            raise AnalyzerError("no surface today")

        monkeypatch.setattr(Session, "quality_surface", broken)
        _part(page, "tab-lines").click()
        if values:
            # a value changes along with the line
            _part(page, "surface-samples").evaluate("input => input.value = '21'")
            _part(page, "surface-samples").dispatch_event("input")

        _part(page, "move-shift").fill("0.5")
        if values:
            _part(page, "surface-samples").dispatch_event("change")

        expect(_part(page, "error")).to_contain_text("no surface today")
        _settled(page)
        asked = _asked(sent, "surface")
        page.wait_for_timeout(300)
        assert _asked(sent, "surface") == asked <= 4
        assert _part(page, "surface").get_attribute("data-line") is None

    def test_one_surface_is_asked_for_at_a_time(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        sent = _sent_frames(page)
        release = _hold(monkeypatch, "quality_surface")
        session = _surface(page)
        _wait_for(page, lambda: _asked(sent, "surface") == 1)

        _row(page, 5).click()
        _row(page, 7).click()
        page.wait_for_timeout(100)
        assert _asked(sent, "surface") == 1
        assert _part(page, "surface").get_attribute("data-line") is None
        release.set()

        _surface_of(page, session, 7)
        _settled(page)
        assert _asked(sent, "surface") == 2


class _OneAtATime:
    """Lets the calls of a session's method through one by one."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch, name: str) -> None:
        self._passes = threading.Semaphore(0)
        method = getattr(Session, name)

        def held(*arguments: Any, **options: Any) -> Any:
            self._passes.acquire(timeout=10)
            return method(*arguments, **options)

        monkeypatch.setattr(Session, name, held)

    def release(self) -> None:
        self._passes.release()


class _Notebook:
    """A page on which views of one widget talk to it, as in a notebook."""

    def __init__(
        self, page: Page, widget: SessionWidget, more: tuple[str, ...] = ()
    ) -> None:
        self.page = page
        self.widget = widget
        #: Whether the widget shows one view and not the whole page.
        self.part = "_part" in more
        #: The id of every request the views have sent.
        self.ids: list[str] = []
        self._outbox: list[dict[str, Any]] = []
        widget.comm.send = self._sent
        page.set_content('<div id="a"></div><div id="b"></div>')
        page.expose_function("kernel", self._receive)
        page.evaluate(
            _NOTEBOOK,
            {
                "source": widget._esm,
                "selected": widget.selected,
                "more": {name: getattr(widget, name) for name in more},
            },
        )

    def _sent(
        self, data: Any = None, metadata: Any = None, buffers: Any = None
    ) -> None:
        encoded = [base64.b64encode(bytes(b)).decode() for b in buffers or []]
        self._outbox.append({"data": data, "buffers": encoded})

    def _take(self) -> list[dict[str, Any]]:
        taken, self._outbox = self._outbox, []
        return taken

    def _receive(
        self, data: dict[str, Any], buffers: list[str]
    ) -> list[dict[str, Any]]:
        if data["method"] == "custom":
            self.ids.append(data["content"]["id"])
        views = [memoryview(base64.b64decode(buffer)) for buffer in buffers]
        self.widget._handle_msg({"content": {"data": data}, "buffers": views})
        return self._take()

    def show(self, name: str = "a") -> Locator:
        """Display a view and return the element it is in."""
        self.page.evaluate("name => window.show(name)", name)
        view = self.page.locator(f"#{name}")
        if self.part:
            expect(view.locator("[data-busy]")).to_have_attribute("data-busy", "false")
        else:
            _settled(view)
        return view

    def flush(self) -> None:
        """Hand the views what Python has sent on its own."""
        self.page.evaluate("messages => window.fromKernel(messages)", self._take())


def _truth_csv(rows: NDArray[np.float64], name: str = "image.png") -> bytes:
    """A ground truth file of these segments, all of one image."""
    lines = [",".join([name, *(repr(float(v)) for v in row[:4])]) for row in rows]
    return "\n".join(["image_name,x1,y1,x2,y2", *lines, ""]).encode()


def _shifted(lines: NDArray[np.float64], by: float) -> NDArray[np.float64]:
    """End points of lines, each moved by this along its normal."""
    return lines[:, :4] + by * np.tile(lines[:, 4:6], 2)


#: A segment where the drawn image has no edge, so that no line matches it.
_NOWHERE = np.array([5.0, 5.0, 35.0, 5.0])


def _truth_rows(by: float = 0.5) -> NDArray[np.float64]:
    """Three of the image's lines, moved off them, and one that no line is near."""
    lines = _session().detect()
    return np.vstack([_shifted(lines[:3], by), _NOWHERE])


def _measured(data: bytes) -> Session:
    """A session with the page's image, its lines and this ground truth."""
    session = _session()
    session.detect()
    session.load_ground_truth(data)
    return session


def _evaluate_tab(page: _Holder) -> None:
    _part(page, "tab-evaluate").click()
    expect(_part(page, "panel-evaluate")).to_be_visible()


def _upload_truth(page: _Holder, data: bytes, name: str = "truth.csv") -> None:
    _part(page, "truth-file").set_input_files(
        {"name": name, "mimeType": "text/csv", "buffer": data}
    )


def _with_truth(page: Page, data: bytes | None = None) -> Session:
    """Load the image and ground truth and leave the tab Evaluate open.

    :return: A session that holds the same.
    """
    data = _truth_csv(_truth_rows()) if data is None else data
    session = _measured(data)
    _load(page)
    _evaluate_tab(page)
    _upload_truth(page, data)
    truth = session.ground_truth
    assert truth is not None
    expect(_part(page, "canvas")).to_have_attribute("data-truth", str(len(truth)))
    _settled(page)
    return session


def _inked_truth(shot: NDArray[np.int16]) -> int:
    """Count the pixels in the color of a ground truth line."""
    return _colored_like(shot, (77, 163, 255))


class TestGroundTruth:
    def test_a_loaded_file_states_its_lines_and_draws_them(self, page: Page) -> None:
        _load(page)
        _evaluate_tab(page)
        expect(_part(page, "canvas")).not_to_have_attribute(
            "data-truth", re.compile("")
        )

        _upload_truth(page, _truth_csv(_truth_rows()))

        expect(_part(page, "truth-count")).to_have_text("4 truth lines")
        expect(_part(page, "canvas")).to_have_attribute("data-truth", "4")
        _wait_for(page, lambda: _inked_truth(_canvas(page)) > 50)
        # they are part of this tab
        _part(page, "tab-detect").click()
        expect(_part(page, "canvas")).not_to_have_attribute(
            "data-truth", re.compile("")
        )
        assert _inked_truth(_canvas(page)) == 0

    def test_a_file_of_several_images_waits_for_a_name(self, page: Page) -> None:
        markup = "<img src=x onerror=alert(1)>"
        rows = _truth_rows()
        data = (
            _truth_csv(rows[:2], "a.png") + _truth_csv(rows, markup).split(b"\n", 1)[1]
        )
        _load(page)
        _evaluate_tab(page)

        _upload_truth(page, data)

        image = _part(page, "truth-image")
        expect(image).to_have_value("")
        expect(image.locator("option")).to_have_text(
            ["choose an image", "a.png", markup]
        )
        expect(_part(page, "panel-evaluate").locator("img")).to_have_count(0)
        expect(_part(page, "canvas")).not_to_have_attribute(
            "data-truth", re.compile("")
        )

        image.select_option(label=markup)

        expect(_part(page, "canvas")).to_have_attribute("data-truth", "4")
        image.select_option(label="a.png")
        expect(_part(page, "canvas")).to_have_attribute("data-truth", "2")

    def test_a_refused_file_is_reported_and_keeps_the_one_there(
        self, page: Page
    ) -> None:
        _with_truth(page)

        _upload_truth(page, b"1,2,3,4\n5,6,seven,8\n")

        expect(_part(page, "error")).to_contain_text("line 2")
        _settled(page)
        expect(_part(page, "truth-count")).to_have_text("4 truth lines")
        expect(_part(page, "canvas")).to_have_attribute("data-truth", "4")

    def test_clearing_takes_the_lines_away(self, page: Page) -> None:
        _with_truth(page)

        _part(page, "truth-clear").click()

        expect(_part(page, "canvas")).not_to_have_attribute(
            "data-truth", re.compile("")
        )
        expect(_part(page, "truth-count")).to_have_text("No ground truth is loaded.")
        expect(_part(page, "truth-image")).to_be_hidden()
        expect(_part(page, "truth-clear")).to_be_disabled()

    def test_normalized_coordinates_are_sent_with_their_values(
        self, page: Page
    ) -> None:
        sent = _sent_frames(page)
        _load(page)
        _evaluate_tab(page)
        expect(_part(page, "truth-reduced_scale")).to_be_hidden()
        _part(page, "truth-normalized").check()
        expect(_part(page, "truth-image_width")).to_have_value("16384")
        _set(page, "truth-reduced_scale", "8")

        _upload_truth(page, b"100,100,900,100\n")

        expect(_part(page, "canvas")).to_have_attribute("data-truth", "1")
        (request,) = _requests(sent, "load_ground_truth")
        assert request["normalized"] == {
            "image_width": 16384,
            "image_height": 16384,
            "reduced_scale": 8,
            "offset": 0.5,
        }

    def test_nothing_is_asked_while_the_tab_is_closed(self, page: Page) -> None:
        sent = _sent_frames(page)
        _load(page)
        assert _asked(sent, "ground_truth") == 0

        _evaluate_tab(page)

        _wait_for(page, lambda: _asked(sent, "ground_truth") == 1)

    def test_the_views_of_a_widget_show_the_same(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        first, second = notebook.show("a"), notebook.show("b")
        _evaluate_tab(first)
        _evaluate_tab(second)

        _upload_truth(first, _truth_csv(_truth_rows()))

        expect(_part(second, "canvas")).to_have_attribute("data-truth", "4")
        _part(second, "truth-clear").click()
        expect(_part(first, "canvas")).not_to_have_attribute(
            "data-truth", re.compile("")
        )

        widget.session.load_ground_truth(_truth_csv(_truth_rows()[:2]))
        widget.refresh()
        notebook.flush()

        for view in (first, second):
            expect(_part(view, "canvas")).to_have_attribute("data-truth", "2")


_MATCHED = (47, 220, 90)
_UNMATCHED = (255, 82, 82)
_MISSED = (255, 240, 60)

#: The scores the page states with three digits, and the counts it states.
_SHARES = ("precision", "recall", "f1", "sap")
_COUNTS = ("true_positives", "false_positives", "false_negatives", "truth_count")


def _unmarked(page: _Holder) -> None:
    """Wait until neither scores nor matches are shown."""
    expect(_part(page, "scores")).to_be_hidden()
    expect(_part(page, "legend")).to_be_hidden()
    expect(_part(page, "canvas")).not_to_have_attribute("data-matched", re.compile(""))


def _unmarked_matches(page: _Holder) -> None:
    expect(_part(page, "canvas")).not_to_have_attribute("data-matched", re.compile(""))


def _expect_scores(page: _Holder, session: Session, threshold: float = 5) -> None:
    result = session.evaluate(threshold)
    for name in _SHARES:
        stated = f"{getattr(result, name):.3f}"
        expect(_part(page, f"score-{name}")).to_have_text(stated)
    for name in _COUNTS:
        expect(_part(page, f"score-{name}")).to_have_text(str(getattr(result, name)))
    paired = result.true_positives
    expect(_part(page, "canvas")).to_have_attribute(
        "data-matched", f"{paired},{paired}"
    )


def _evaluated(page: Page, data: bytes | None = None) -> Session:
    session = _with_truth(page, data)
    _part(page, "evaluate").click()
    _expect_scores(page, session)
    _settled(page)
    return session


def _flip(page: _Holder) -> None:
    _part(page, "tab-lines").click()
    _part(page, "flip-normals").click()


def _move(page: _Holder, line: int, shift: float) -> None:
    """Shift a line on the tab Lines and keep that."""
    _part(page, "tab-lines").click()
    _row(page, line).click()
    _set(page, "move-shift-value", str(shift))
    _part(page, "keep").click()
    _settled(page)


def _undo_a_flip(page: _Holder) -> None:
    _part(page, "tab-lines").click()
    _part(page, "undo").click()


def _other_detection(page: _Holder) -> None:
    _part(page, "tab-detect").click()
    _set(page, "param-edge_min_pixels", "150")


class TestScores:
    def test_the_scores_are_shown_and_the_lines_colored(self, page: Page) -> None:
        session = _with_truth(page)
        _unmarked(page)

        _part(page, "evaluate").click()

        _expect_scores(page, session)
        assert session.evaluate().true_positives == 3
        legend = _part(page, "legend")
        expect(legend).to_contain_text("one to one")
        expect(legend).to_contain_text("5 px")
        expect(_part(page, "canvas")).to_have_attribute("data-colors", "scores")
        for color in (_MATCHED, _UNMATCHED, _MISSED):
            _wait_for(page, lambda: _colored_like(_canvas(page), color) > 30)

    def test_evaluate_needs_ground_truth(self, page: Page) -> None:
        _load(page)
        _evaluate_tab(page)
        expect(_part(page, "evaluate")).to_be_disabled()

        _upload_truth(page, _truth_csv(_truth_rows()))

        expect(_part(page, "evaluate")).to_be_enabled()

    def test_another_threshold_evaluates_again(self, page: Page) -> None:
        session = _evaluated(page, _truth_csv(_truth_rows(by=2)))

        _set(page, "threshold", "1")

        _expect_scores(page, session, 1)
        assert session.evaluate(1).true_positives == 0
        expect(_part(page, "legend")).to_contain_text("1 px")

    @pytest.mark.parametrize("change", [_flip, _other_detection])
    def test_changed_lines_clear_the_scores(
        self, page: Page, change: Callable[[Page], None]
    ) -> None:
        sent = _sent_frames(page)
        _evaluated(page)

        change(page)
        _settled(page)
        _evaluate_tab(page)

        _unmarked(page)
        assert _asked(sent, "evaluate") == 1

    def test_a_move_and_an_undo_clear_the_scores(self, page: Page) -> None:
        _evaluated(page)

        _move(page, 0, 1)
        _evaluate_tab(page)
        _unmarked(page)

        _part(page, "evaluate").click()
        expect(_part(page, "scores")).to_be_visible()
        _undo_a_flip(page)
        _settled(page)
        _evaluate_tab(page)
        _unmarked(page)

    def test_a_detection_of_the_same_lines_keeps_the_scores(self, page: Page) -> None:
        session = _evaluated(page)

        _part(page, "tab-detect").click()
        _part(page, "detect").click()
        _settled(page)
        _evaluate_tab(page)

        _expect_scores(page, session)

    def test_another_ground_truth_clears_the_scores(self, page: Page) -> None:
        _evaluated(page)

        _upload_truth(page, _truth_csv(_truth_rows(by=1)))

        _unmarked(page)

    def test_a_change_in_another_view_clears_the_scores(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        first, second = notebook.show("a"), notebook.show("b")
        _evaluate_tab(first)
        _upload_truth(first, _truth_csv(_truth_rows()))
        _part(first, "evaluate").click()
        expect(_part(first, "scores")).to_be_visible()

        _flip(second)

        _unmarked(first)

    def test_a_late_answer_is_dropped(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        data = _truth_csv(_truth_rows(by=2))
        session = _with_truth(page, data)
        passes = _OneAtATime(monkeypatch, "evaluate")
        sent = _sent_frames(page)
        _load(page)
        _evaluate_tab(page)
        _upload_truth(page, data)
        _part(page, "evaluate").click()
        _wait_for(page, lambda: _asked(sent, "evaluate") == 1)

        _set(page, "threshold", "1")
        passes.release()
        _wait_for(page, lambda: _asked(sent, "evaluate") == 2)
        expect(_part(page, "scores")).to_be_hidden()
        passes.release()

        expect(_part(page, "score-precision")).to_have_text("0.000")
        monkeypatch.undo()
        _expect_scores(page, session, 1)

    def test_a_refused_evaluation_is_not_asked_again(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        def refused(*_: object, **__: object) -> None:
            raise AnalyzerError("no scores today")

        monkeypatch.setattr(Session, "evaluate", refused)
        sent = _sent_frames(page)
        _load(page)
        _evaluate_tab(page)
        _upload_truth(page, _truth_csv(_truth_rows()))

        _part(page, "evaluate").click()

        expect(_part(page, "error")).to_have_text("no scores today")
        _settled(page)
        page.wait_for_timeout(300)
        assert _asked(sent, "evaluate") == 1
        _unmarked(page)


def _listed(page: _Holder, name: str) -> list[list[str]]:
    """The cells of the rows a list of the tab Evaluate shows."""
    rows = _part(page, name).all()
    return [row.locator("span").all_inner_texts() for row in rows]


def _values(values: NDArray[np.float64], digits: int = 2) -> list[str]:
    return [f"{value:.{digits}f}" for value in values]


def _match_rows(session: Session, truth: int) -> list[list[str]]:
    """What the list of a truth line's matches has to state."""
    found = session.match_ground_truth()
    return [
        [str(line), *_values(values)]
        for (of, line), values in zip(found.pairs, found.values, strict=True)
        if of == truth
    ]


def _matched(page: Page, data: bytes | None = None) -> Session:
    session = _with_truth(page, data)
    _part(page, "match").click()
    count = len(session.match_ground_truth().pairs)
    expect(_part(page, "match-count")).to_have_text(f"{count} matches")
    _settled(page)
    return session


def _expect_pair(page: _Holder, session: Session, truth: int, line: int) -> None:
    caption = f"Truth line {truth} and line {line}"
    expect(_part(page, "pair-caption")).to_have_text(caption)
    values = _values(session.compare_to_truth(truth, line), 3)
    for name, value in zip(
        ("error", "angle", "length", "start", "end"), values, strict=True
    ):
        expect(_part(page, f"pair-{name}")).to_have_text(value)


def _truth_row(page: _Holder, at: int) -> Any:
    return _part(page, "truth-row").nth(at)


class TestInspectTruth:
    def test_a_chosen_truth_line_lists_its_matches(self, page: Page) -> None:
        session = _matched(page)
        expect(_part(page, "truth-row")).to_have_count(4)
        expect(_part(page, "match-row")).to_have_count(0)

        _truth_row(page, 1).click()

        rows = _match_rows(session, 1)
        assert rows
        expect(_part(page, "matched-caption")).to_have_text("Matches of truth line 1")
        _wait_for(page, lambda: _listed(page, "match-row") == rows)
        expect(_truth_row(page, 1)).to_have_attribute("aria-selected", "true")
        lines = ",".join(row[0] for row in rows)
        expect(_part(page, "canvas")).to_have_attribute("data-highlight", f"1:{lines}")
        legend = _part(page, "legend")
        expect(legend).to_contain_text("inspector")
        expect(legend).to_contain_text("distance 1.5 px")
        expect(_part(page, "canvas")).to_have_attribute("data-colors", "matches")

        # a row of the matches selects its line everywhere
        _part(page, "match-row").first.click()

        line = rows[0][0]
        expect(_part(page, "canvas")).to_have_attribute("data-selected", line)
        _expect_pair(page, session, 1, int(line))

    def test_a_missed_truth_line_is_compared_with_any_line(self, page: Page) -> None:
        session = _matched(page)

        page.mouse.click(*_at(page, 20, 5))

        expect(_truth_row(page, 3)).to_have_attribute("aria-selected", "true")
        expect(_part(page, "match-row")).to_have_count(0)
        expect(_part(page, "pair-caption")).to_contain_text("Choose")

        _row(page, 5).click()

        _expect_pair(page, session, 3, 5)

        # a click where there is nothing unchooses both
        page.mouse.click(*_at(page, 100, 5))
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "-1")
        expect(_part(page, "canvas")).not_to_have_attribute(
            "data-highlight", re.compile("")
        )
        expect(_part(page, "pair")).to_be_hidden()

    def test_a_click_where_both_lie_chooses_both(self, page: Page) -> None:
        session = _matched(page)
        line = session.lines
        assert line is not None

        page.mouse.click(*_middle(page, line[1]))

        expect(_part(page, "canvas")).to_have_attribute("data-selected", "1")
        expect(_truth_row(page, 1)).to_have_attribute("aria-selected", "true")
        _expect_pair(page, session, 1, 1)

    def test_a_changed_line_is_compared_anew(self, page: Page) -> None:
        session = _matched(page)
        _truth_row(page, 0).click()
        _move(page, 0, 1)
        _evaluate_tab(page)

        session.move_line(0, shift=1)

        _expect_pair(page, session, 0, 0)
        # the matches were of the lines before
        expect(_part(page, "match-count")).to_have_text("")
        expect(_part(page, "match-row")).to_have_count(0)
        _unmarked_matches(page)

    def test_scores_shown_after_matches_highlight_their_partner(
        self, page: Page
    ) -> None:
        session = _matched(page)
        _part(page, "check-distance").uncheck()
        _part(page, "check-error").uncheck()
        loose = session.match_ground_truth(distance=None, error=None)
        expect(_part(page, "match-count")).to_have_text(f"{len(loose.pairs)} matches")
        partner = int(session.evaluate().truth_line[1])
        assert [int(line) for of, line in loose.pairs if of == 1] != [partner]

        _part(page, "evaluate").click()
        expect(_part(page, "canvas")).to_have_attribute("data-colors", "scores")
        _truth_row(page, 1).click()

        highlight = f"1:{partner}"
        expect(_part(page, "canvas")).to_have_attribute("data-highlight", highlight)

    def test_the_highlighted_lines_alone(self, page: Page) -> None:
        _matched(page)
        _truth_row(page, 0).click()
        expect(_part(page, "canvas")).to_have_attribute(
            "data-highlight", re.compile("^0:")
        )
        _wait_for(page, lambda: _colored_like(_canvas(page), _UNMATCHED) > 30)

        _part(page, "alone").check()

        expect(_part(page, "canvas")).to_have_attribute("data-alone", "true")
        _wait_for(page, lambda: _colored_like(_canvas(page), _UNMATCHED) == 0)
        assert _colored_like(_canvas(page), _MATCHED) > 10
        # what is not drawn is not hit: the missed truth line's place
        page.mouse.click(*_at(page, 20, 5))
        expect(_part(page, "canvas")).not_to_have_attribute(
            "data-highlight", re.compile("")
        )

    def test_a_check_that_is_left_out_is_sent_as_null(self, page: Page) -> None:
        sent = _sent_frames(page)
        _load(page)
        _evaluate_tab(page)
        data = _truth_csv(_truth_rows(by=3))
        session = _measured(data)
        _upload_truth(page, data)
        _part(page, "match").click()
        expect(_part(page, "match-count")).to_have_text("0 matches")

        _part(page, "check-distance").uncheck()

        found = session.match_ground_truth(distance=None, error=None)
        _part(page, "check-error").uncheck()
        expect(_part(page, "match-count")).to_have_text(f"{len(found.pairs)} matches")
        last = _requests(sent, "match_ground_truth")[-1]
        assert (last["distance"], last["angle"], last["error"]) == (None, 4, None)
        expect(_part(page, "match-distance")).to_be_disabled()

    def test_a_refused_match_is_not_asked_again(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        def refused(*_: object, **__: object) -> None:
            raise AnalyzerError("no matches today")

        monkeypatch.setattr(Session, "match_ground_truth", refused)
        sent = _sent_frames(page)
        _load(page)
        _evaluate_tab(page)
        _upload_truth(page, _truth_csv(_truth_rows()))

        _part(page, "match").click()

        expect(_part(page, "error")).to_have_text("no matches today")
        _settled(page)
        page.wait_for_timeout(300)
        assert _asked(sent, "match_ground_truth") == 1

    def test_many_truth_lines_are_listed_as_far_as_in_view(self, page: Page) -> None:
        _load(page)
        _evaluate_tab(page)
        rows = np.tile(_NOWHERE, (20_000, 1))

        _upload_truth(page, _truth_csv(rows))

        expect(_part(page, "truth-count")).to_have_text("20000 truth lines")
        expect(_part(page, "truth-row")).not_to_have_count(0)
        assert _part(page, "truth-row").count() < 20


def _compared_rows(found: Matches) -> list[list[str]]:
    """What a list of the comparison has to state of these matches."""
    return [
        [str(truth), str(line), *_values(values)]
        for (truth, line), values in zip(found.pairs, found.values, strict=True)
    ]


def _gains(before: Matches, after: Matches) -> list[str]:
    """The change of each error in percent, positive where it fell."""
    with np.errstate(divide="ignore", invalid="ignore"):
        gains = (before.values[:, 0] - after.values[:, 0]) / before.values[:, 0] * 100
    return [f"{gain:.1f}" if np.isfinite(gain) else "\u2013" for gain in gains]


def _comparing(page: Page, data: bytes | None = None) -> tuple[Session, Matches]:
    """Match the lines and keep what a change makes of them.

    :return: A session with the same, and its matches.
    """
    session = _matched(page, data)
    _part(page, "compare").check()
    return session, session.match_ground_truth()


def _numbers_of(row: str) -> list[float]:
    """The numbers of a row of a LaTeX table, after its number."""
    cells = row.split("\\\\")[0].split("&")[1:]
    return [float(cell.strip().strip("$")) for cell in cells]


def _latex(page: Page) -> tuple[str, str]:
    """Save the comparison and read the file: its name and text."""
    with page.expect_download() as download:
        _part(page, "save-latex").click()
    text = download.value.path().read_text(encoding="utf-8")
    return download.value.suggested_filename, text


class TestComparison:
    def test_a_change_lists_the_old_and_the_new_matches(self, page: Page) -> None:
        sent = _sent_frames(page)
        session, before = _comparing(page)
        expect(_part(page, "old-row")).to_have_count(0)
        expect(_part(page, "save-latex")).to_be_disabled()

        _move(page, 0, 0.3)
        # nothing is matched while the tab is closed
        assert _asked(sent, "match_ground_truth") == 1
        _evaluate_tab(page)

        session.move_line(0, shift=0.3)
        after = session.match_ground_truth()
        assert len(after.pairs) == len(before.pairs)
        _wait_for(page, lambda: _listed(page, "old-row") == _compared_rows(before))
        rows = [
            [*row, gain]
            for row, gain in zip(
                _compared_rows(after), _gains(before, after), strict=True
            )
        ]
        _wait_for(page, lambda: _listed(page, "new-row") == rows)
        assert rows[0][-1] != "0.0"
        assert _asked(sent, "match_ground_truth") == 2
        expect(_part(page, "match-count")).to_have_text(f"{len(after.pairs)} matches")

    def test_a_row_of_the_new_matches_chooses_its_lines(self, page: Page) -> None:
        session, _ = _comparing(page)
        _move(page, 0, 0.3)
        _evaluate_tab(page)
        expect(_part(page, "new-row")).not_to_have_count(0)
        session.move_line(0, shift=0.3)
        truth, line = session.match_ground_truth().pairs[1]

        _part(page, "new-row").nth(1).click()

        expect(_part(page, "canvas")).to_have_attribute("data-selected", str(line))
        expect(_truth_row(page, truth)).to_have_attribute("aria-selected", "true")

    def test_sets_of_different_size_give_no_percentage(self, page: Page) -> None:
        session, before = _comparing(page)

        _move(page, 0, 4)
        _evaluate_tab(page)

        session.move_line(0, shift=4)
        after = session.match_ground_truth()
        assert len(after.pairs) != len(before.pairs)
        rows = [[*row, ""] for row in _compared_rows(after)]
        _wait_for(page, lambda: _listed(page, "new-row") == rows)
        expect(_part(page, "comparison-note")).to_contain_text("no percentage")
        _, text = _latex(page)
        assert text.count("\\begin{tabular}") == 2
        assert "Percentage" not in text

    def test_without_comparing_nothing_is_kept(self, page: Page) -> None:
        _matched(page)
        expect(_part(page, "comparison")).to_be_hidden()

        _move(page, 0, 0.3)
        _evaluate_tab(page)
        _part(page, "compare").check()

        expect(_part(page, "old-row")).to_have_count(0)
        expect(_part(page, "new-row")).to_have_count(0)

    def test_other_ground_truth_drops_what_was_kept(self, page: Page) -> None:
        _comparing(page)
        _move(page, 0, 0.3)
        _evaluate_tab(page)
        expect(_part(page, "old-row")).not_to_have_count(0)

        _upload_truth(page, _truth_csv(_truth_rows(by=1)))

        expect(_part(page, "old-row")).to_have_count(0)
        expect(_part(page, "new-row")).to_have_count(0)
        expect(_part(page, "save-latex")).to_be_disabled()

    def test_a_change_in_another_view_is_compared_at_once(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        first, second = notebook.show("a"), notebook.show("b")
        _evaluate_tab(first)
        _upload_truth(first, _truth_csv(_truth_rows()))
        _part(first, "match").click()
        expect(_part(first, "match-count")).not_to_have_text("")
        _part(first, "compare").check()

        _flip(second)

        expect(_part(first, "old-row")).not_to_have_count(0)
        expect(_part(first, "new-row")).to_have_count(_part(first, "old-row").count())

    def test_the_comparison_is_saved_as_latex_tables(self, page: Page) -> None:
        image = "a_b%&#$^~\\input{x}<|>"
        escaped = (
            "a\\_b\\%\\&\\#\\$\\textasciicircum{}\\textasciitilde{}"
            "\\textbackslash{}input\\{x\\}\\textless{}\\textbar{}\\textgreater{}"
        )
        session, before = _comparing(page, _truth_csv(_truth_rows(), image))
        lines = _lines_of(session)
        _move(page, 0, 0.3)
        _evaluate_tab(page)
        expect(_part(page, "save-latex")).to_be_enabled()

        name, text = _latex(page)

        assert name == "analysis.txt"
        assert "\\input" not in text
        for caption in ("Previous Line", "Optimized Line"):
            assert f"\\caption{{{caption} Information: {escaped}}}" in text
        assert f"\\caption{{Percentage Variance: {escaped}}}" in text
        tables = text.split("\\begin{table}")[1:]
        assert len(tables) == 3
        # the rows of the lines, not the titles or the caption
        rows = [
            [row for row in table.splitlines() if "\t&\t" in row] for table in tables
        ]
        assert [len(part) for part in rows] == [len(before.pairs)] * 3
        x1, y1, x2, y2, normal_x, normal_y = lines[before.pairs[0, 1]]
        assert _numbers_of(rows[0][0]) == pytest.approx(
            [
                np.degrees(np.arctan2(-normal_x, normal_y)),
                np.hypot(x2 - x1, y2 - y1),
                x1,
                y1,
                x2,
                y2,
                before.values[0, 0],
            ],
            rel=1e-5,
        )
        session.move_line(0, shift=0.3)
        after = session.match_ground_truth()
        old, new = before.values[0, 0], after.values[0, 0]
        assert _numbers_of(rows[2][0]) == pytest.approx(
            [old, new, (old - new) / old * 100], rel=1e-5
        )

    def test_a_failed_match_after_a_change_is_not_repeated(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        def refused(*_: object, **__: object) -> None:
            raise AnalyzerError("no matches today")

        sent = _sent_frames(page)
        _comparing(page)
        monkeypatch.setattr(Session, "match_ground_truth", refused)

        _move(page, 0, 0.3)
        _evaluate_tab(page)

        expect(_part(page, "error")).to_have_text("no matches today")
        _settled(page)
        page.wait_for_timeout(300)
        assert _asked(sent, "match_ground_truth") == 2


class TestMeasuringAgain:
    @pytest.mark.parametrize("shown_before", [True, False])
    def test_a_threshold_after_a_refused_one_evaluates(
        self, page: Page, shown_before: bool
    ) -> None:
        session = _with_truth(page)
        if shown_before:
            _part(page, "evaluate").click()
            _expect_scores(page, session)
            _set(page, "threshold", "100")
        else:
            _set(page, "threshold", "100")
            _part(page, "evaluate").click()
        expect(_part(page, "error")).to_contain_text("threshold")
        _unmarked(page)
        _settled(page)

        _set(page, "threshold", "4")

        _expect_scores(page, session, 4)
        expect(_part(page, "error")).to_have_text("")

    def test_a_check_ticked_again_matches(self, page: Page) -> None:
        session = _matched(page)
        for name in ("distance", "angle", "error"):
            _part(page, f"check-{name}").uncheck()
        expect(_part(page, "error")).to_contain_text("at least one")
        expect(_part(page, "match-count")).to_have_text("")
        _settled(page)

        _part(page, "check-distance").check()

        found = session.match_ground_truth(angle=None, error=None)
        expect(_part(page, "match-count")).to_have_text(f"{len(found.pairs)} matches")
        expect(_part(page, "error")).to_have_text("")

    def test_nothing_is_measured_again_for_other_lines(self, page: Page) -> None:
        sent = _sent_frames(page)
        _with_truth(page)
        _set(page, "threshold", "100")
        _part(page, "evaluate").click()
        _part(page, "match").click()
        expect(_part(page, "match-count")).not_to_have_text("")
        _flip(page)
        _settled(page)
        _evaluate_tab(page)

        _set(page, "threshold", "4")
        _set(page, "match-distance", "2")

        page.wait_for_timeout(300)
        assert _asked(sent, "evaluate") == 1
        assert _asked(sent, "match_ground_truth") == 1

    def test_scrolling_the_comparison_does_not_work_out_its_changes_again(
        self, page: Page
    ) -> None:
        count = 1000
        rows = np.tile(_shifted(_session().detect()[:1], 0.5), (count, 1))
        _matched(page, _truth_csv(rows))
        _part(page, "compare").check()
        _move(page, 0, 0.3)
        _evaluate_tab(page)
        expect(_part(page, "new-row").first.locator("span").last).not_to_have_text("")
        _settled(page)
        # count the lists that are built with one element per match
        page.evaluate(
            """count => {
              const from = Array.from;
              window.built = 0;
              Array.from = function (items, ...rest) {
                window.built += items.length === count ? 1 : 0;
                return from.call(this, items, ...rest);
              };
            }""",
            count,
        )

        list_of_new = _part(page, "new-list").locator(".list")
        list_of_new.evaluate("list => list.scrollTop = 500 * 20")

        expect(_part(page, "new-list").locator('[data-row="500"]')).to_be_visible()
        assert page.evaluate("window.built") == 0

    def test_a_file_larger_than_is_read_is_refused_unsent(
        self, page: Page, tmp_path: Path
    ) -> None:
        sent = _sent_frames(page)
        _with_truth(page)
        large = tmp_path / "large.csv"
        with large.open("wb") as file:
            file.truncate(32 * 1024 * 1024 + 1)

        _part(page, "truth-file").set_input_files(large)

        expect(_part(page, "error")).to_have_text(
            "the ground truth file is larger than 32 MiB, the most that is read"
        )
        _settled(page)
        assert _asked(sent, "load_ground_truth") == 1
        expect(_part(page, "truth-count")).to_have_text("4 truth lines")


class TestWidget:
    def test_a_change_and_a_detection_reach_the_session(self, page: Page) -> None:
        widget = AnalyzerWidget()
        view = _Notebook(page, widget).show()
        session = _session()
        first = len(session.detect())

        _upload(view, _png(_pixels()))
        _count(view, first)
        _set(view, "param-edge_min_pixels", "150")

        session.set_parameters({"edge_min_pixels": 150})
        lines = session.detect()
        assert len(lines) != first
        _count(view, len(lines))
        _settled(view)
        values = {p.name: p.value for p in widget.session.parameters()}
        assert values["edge_min_pixels"] == 150
        np.testing.assert_array_equal(widget.lines, lines)

    def test_an_image_of_python_is_shown_with_its_lines(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())

        view = _Notebook(page, widget).show()

        lines = widget.lines
        assert lines is not None
        _count(view, len(lines))
        expect(_part(view, "row")).not_to_have_count(0)
        assert _line_pixels(_canvas(view)) > 100

    def test_the_selected_line_is_synced(self, page: Page) -> None:
        lines = _session().detect()
        widget = AnalyzerWidget(_png(_pixels()))
        notebook = _Notebook(page, widget)
        view = notebook.show()
        canvas = _part(view, "canvas")

        page.mouse.click(*_middle(view, lines[3]))
        _wait_for(page, lambda: widget.selected == 3)
        _row(view, 7).click()
        _wait_for(page, lambda: widget.selected == 7)
        page.mouse.click(*_at(view, 5, 5))
        _wait_for(page, lambda: widget.selected == -1)

        widget.selected = 5
        notebook.flush()

        expect(canvas).to_have_attribute("data-selected", "5")
        expect(_row(view, 5)).to_have_attribute("aria-selected", "true")
        expect(_part(view, "profile")).to_have_attribute("data-line", "5")

        _set(view, "param-edge_min_pixels", "150")

        _wait_for(page, lambda: widget.selected == -1)
        expect(canvas).to_have_attribute("data-selected", "-1")

    def test_a_selection_made_in_python_is_shown_on_display(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        widget.selected = 2

        view = _Notebook(page, widget).show()

        expect(_part(view, "canvas")).to_have_attribute("data-selected", "2")
        assert widget.selected == 2

    def test_refresh_makes_the_view_reload(self, page: Page) -> None:
        widget = AnalyzerWidget()
        notebook = _Notebook(page, widget)
        view = notebook.show()
        widget.session.load_image(_pixels())
        widget.session.set_detector("LsdHoughP")
        widget.session.set_preprocessing(scale=2)
        count = len(widget.session.detect())

        widget.refresh()
        notebook.flush()

        _count(view, count)
        expect(_part(view, "detector")).to_have_value("LsdHoughP")
        expect(_part(view, "scale")).to_have_value("2")
        assert _line_pixels(_canvas(view)) > 100

    def test_a_line_selected_in_python_after_a_refresh_stays(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        view = notebook.show()
        _row(view, 2).click()
        _wait_for(page, lambda: widget.selected == 2)
        widget.session.set_parameters({"edge_min_pixels": 30})
        widget.session.detect()

        widget.refresh()
        widget.selected = 4
        notebook.flush()

        _settled(view)
        expect(_part(view, "canvas")).to_have_attribute("data-selected", "4")
        expect(_row(view, 4)).to_have_attribute("aria-selected", "true")
        assert widget.selected == 4

    def test_an_edit_keeps_the_selection_in_every_view(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        first, second = notebook.show("a"), notebook.show("b")
        session = _session()
        session.detect()
        _part(first, "tab-lines").click()
        _row(first, 3).click()
        _wait_for(page, lambda: widget.selected == 3)

        _part(first, "move-shift").fill("2")
        _part(first, "keep").click()

        session.move_line(3, shift=2)
        for view in (first, second):
            _expect_ends(page, 3, _lines_of(session)[3])
            _settled(view)
            expect(_part(view, "canvas")).to_have_attribute("data-selected", "3")
        assert widget.selected == 3
        np.testing.assert_array_equal(widget.lines, session.lines)
        # and a second view's own selection is not undone by the first's change
        _part(second, "tab-lines").click()
        _part(second, "move-end").fill("-5")
        _settled(second)
        _part(second, "keep").click()
        session.move_line(3, end=-5)
        _wait_for(page, lambda: np.array_equal(_lines_of(widget), _lines_of(session)))
        _settled(first)
        expect(_part(first, "canvas")).to_have_attribute("data-selected", "3")
        assert widget.selected == 3

    def test_a_pending_move_goes_with_the_line_another_view_changes(
        self, page: Page
    ) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        first, second = notebook.show("a"), notebook.show("b")
        _part(first, "tab-lines").click()
        _row(first, 3).click()
        _wait_for(page, lambda: widget.selected == 3)
        _part(first, "move-shift").fill("2")
        _settled(first)
        assert _preview(first) != []

        _part(second, "tab-lines").click()
        _part(second, "flip-normals").click()

        expect(_steps(first)).to_have_text(["Flip normals"])
        _settled(first)
        assert _preview(first) == []
        expect(_part(first, "move-shift")).to_have_value("0")
        expect(_part(first, "keep")).to_be_disabled()
        # so another line can be selected without the move becoming a step
        _row(first, 5).click()
        _wait_for(page, lambda: widget.selected == 5)
        _settled(first)
        assert widget.session.steps == ["Flip normals"]

    def test_a_refresh_shows_the_lines_of_python(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        view = notebook.show()
        widget.session.run_tool("Flip direction")
        lines = widget.lines
        assert lines is not None

        widget.refresh()
        notebook.flush()

        _settled(view)
        _expect_ends(page, 3, lines[3])
        np.testing.assert_array_equal(widget.lines, lines)
        assert widget.session.steps == ["Flip direction"]

    def test_a_view_shown_later_keeps_the_lines(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        widget.session.move_line(3, shift=2)
        lines = widget.lines
        assert lines is not None

        view = _Notebook(page, widget).show()

        _count(view, len(lines))
        _expect_ends(page, 3, lines[3])
        assert widget.session.steps == ["Move line 3"]

    def test_a_change_in_one_view_reaches_the_others(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        first, second = notebook.show("a"), notebook.show("b")
        _part(second, "layer").select_option("mag")
        _settled(second)

        _set(first, "param-edge_min_pixels", "150")

        _settled(first)
        lines = widget.lines
        assert lines is not None
        _count(second, len(lines))
        expect(_part(second, "param-edge_min_pixels")).to_have_value("150")
        expect(_part(second, "canvas")).to_have_attribute("data-shown", "mag")

        _upload(first, _png(_textured()))

        _wait_for(page, lambda: widget.session.image[210:230, 30:70].std() > 0)
        _settled(first)
        lines = widget.lines
        assert lines is not None
        _count(second, len(lines))

        _row(second, 1).click()

        _wait_for(page, lambda: widget.selected == 1)
        expect(_part(first, "canvas")).to_have_attribute("data-selected", "1")
        expect(_row(first, 1)).to_have_text(str(_row(second, 1).text_content()))
        # the views have stopped asking
        page.wait_for_timeout(200)
        sent = len(notebook.ids)
        page.wait_for_timeout(300)
        assert len(notebook.ids) == sent

    @pytest.mark.parametrize("before", [None, 1])
    def test_a_line_clicked_while_a_detection_runs_is_dropped(
        self, page: Page, before: int | None
    ) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        view = notebook.show()
        old = len(widget.session.detect())
        if before is not None:
            _row(view, before).click()
            _wait_for(page, lambda: widget.selected == before)
        # the view does not know yet: its next detection finds other lines
        widget.session.set_parameters({"edge_min_pixels": 150})
        page.evaluate("window.hold()")
        _part(view, "detect").click()
        _wait_for(page, lambda: widget.session.lines is not None)
        assert len(widget.session.detect()) != old

        _row(view, 2).click()
        _wait_for(page, lambda: widget.selected == 2)
        page.evaluate("window.release()")

        _settled(view)
        _wait_for(page, lambda: widget.selected == -1)
        expect(_part(view, "canvas")).to_have_attribute("data-selected", "-1")

    def test_two_views_keep_their_answers_apart(self, page: Page) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        first, second = notebook.show("a"), notebook.show("b")
        page.evaluate("window.hold()")

        # both views have sent as much, so only their own ids tell them apart
        _set(first, "param-edge_min_pixels", "150")
        _set(second, "blur", "5")
        _wait_for(page, lambda: widget.session.preprocessing.blur == 5)
        page.evaluate("window.release()")

        count = len(widget.session.detect())
        for view in (first, second):
            _settled(view)
            _count(view, count)
            expect(_part(view, "error")).to_have_text("")
        expect(_part(first, "param-edge_min_pixels")).to_have_value("150")
        expect(_part(second, "scale")).to_have_value("1")
        expect(_part(second, "blur")).to_have_value("5")
        assert len(set(notebook.ids)) == len(notebook.ids)

    def test_enter_enters_a_value_where_the_notebook_takes_its_default(
        self, page: Page
    ) -> None:
        widget = AnalyzerWidget(_pixels())
        view = _Notebook(page, widget).show()
        # JupyterLab's output leaves Enter in a field without a change event
        page.evaluate(
            "document.addEventListener('keypress', e => e.preventDefault(), true)"
        )

        _set(view, "param-edge_min_pixels", "150")

        _wait_for(page, lambda: widget.session.lines is not None)
        _settled(view)
        values = {p.name: p.value for p in widget.session.parameters()}
        assert values["edge_min_pixels"] == 150

    def test_an_upload_over_10_mib_reaches_the_kernel_in_parts(
        self, page: Page
    ) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        view = notebook.show()
        # uncompressed, so that the file holds more than one message takes
        large = np.zeros((3400, 3400), dtype=np.uint8)
        large[100:2000, 100:3000] = 200
        stream = io.BytesIO()
        Image.fromarray(large).save(stream, format="BMP")
        data = stream.getvalue()
        assert len(data) > 10 * 1024 * 1024
        before = len(notebook.ids)

        _upload(view, data, "large.bmp")

        _wait_for(page, lambda: widget.session.image.shape == large.shape)
        np.testing.assert_array_equal(widget.session.image, large)
        _settled(view)
        expect(_part(view, "error")).to_have_text("")
        # the load in two parts, under one id
        assert len(notebook.ids) - before > len(set(notebook.ids[before:]))

    def test_an_upload_the_widget_would_not_take_is_refused(
        self, page: Page, tmp_path: Path
    ) -> None:
        widget = AnalyzerWidget(_pixels())
        notebook = _Notebook(page, widget)
        view = notebook.show()
        lines = widget.lines
        sent = len(notebook.ids)
        huge = tmp_path / "huge.png"
        with huge.open("wb") as stream:
            stream.truncate(128 * 1024 * 1024 + 1)

        _part(view, "file").set_input_files(huge)

        expect(_part(view, "error")).to_contain_text("128 MiB")
        expect(_part(view, "error")).to_contain_text("load_image")
        _settled(view)
        assert len(notebook.ids) == sent
        np.testing.assert_array_equal(widget.lines, lines)

    def test_a_removed_view_stops_listening(self, page: Page) -> None:
        notebook = _Notebook(page, AnalyzerWidget(_pixels()))
        view = notebook.show("a")
        one = page.evaluate("window.listening()")
        canvas = _part(notebook.show("b"), "canvas").element_handle()
        assert not canvas.evaluate(_LOST)

        page.evaluate("window.remove('b')")

        assert canvas.evaluate(_LOST)
        assert page.evaluate("window.listening()") == one > 0
        page.evaluate("window.remove('a')")
        assert page.evaluate("window.listening()") == 0
        expect(view.locator("div")).to_have_count(0)


_HOST_PAGE = """<!doctype html>
<meta charset="utf-8">
<title>A page of another application</title>
<link rel="icon" href="data:,">
<script>
  window.heard = [];
  for (const name of ["lsfm-detect", "lsfm-select"]) {
    document.addEventListener(name, (event) => window.heard.push([name, event.detail]));
  }
</script>
<script type="module" src="{script}"></script>
<div id="frame"></div>
<script>
  // inside a shadow root, which an event has to leave
  const frame = document.getElementById("frame").attachShadow({ mode: "open" });
  frame.innerHTML = '<lsfm-analyzer url="{address}"></lsfm-analyzer>';
</script>
"""


@contextmanager
def _site() -> Iterator[tuple[str, dict[str, bytes]]]:
    """A web server of another origin, which serves the pages put into it.

    :return: Yields its origin and its pages by path.
    """
    pages: dict[str, bytes] = {}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            content = pages.get(self.path)
            self.send_response(404 if content is None else 200)
            kind = "javascript" if self.path.endswith(".js") else "html"
            self.send_header("Content-Type", f"text/{kind}; charset=utf-8")
            self.end_headers()
            self.wfile.write(content or b"")

        def log_message(self, *_: object) -> None:
            pass

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as site:
        thread = threading.Thread(target=site.serve_forever, daemon=True)
        thread.start()
        try:
            yield f"http://127.0.0.1:{site.server_address[1]}", pages
        finally:
            site.shutdown()
            thread.join()


@contextmanager
def _public_page(
    driver: Playwright,
    pages: dict[str, bytes],
    origin: str,
    analyzer: server.BackgroundServer,
    secure: bool,
    permissions: tuple[str, ...] = (),
) -> Iterator[Page]:
    """A page that Chromium takes to come from a public address.

    The page is that of ``origin``, under a name that is not this machine's, and
    brings its own copy of the script, as an application with a build of its own
    would.
    """
    port = urlsplit(origin).port
    public = f"http://analyzer.test:{port}"
    pages["/viewer.js"] = (_STATIC / "viewer.js").read_bytes()
    pages["/"] = (
        '<!doctype html><link rel="icon" href="data:,">'
        f'<lsfm-analyzer url="{_address(analyzer)}"></lsfm-analyzer>'
        '<script type="module" src="/viewer.js"></script>'
    ).encode()
    arguments = [
        "--enable-unsafe-swiftshader",
        "--host-resolver-rules=MAP analyzer.test 127.0.0.1",
        f"--ip-address-space-overrides=127.0.0.1:{port}=public",
    ]
    if secure:  # as an https page is
        arguments.append(f"--unsafely-treat-insecure-origin-as-secure={public}")
    # the whole Chromium, as the headless shell ignores the flag for a secure
    # origin, and with a profile of its own, which it needs
    with tempfile.TemporaryDirectory() as profile:
        context = driver.chromium.launch_persistent_context(
            profile, args=arguments, channel="chromium"
        )
        if permissions:
            context.grant_permissions(list(permissions), origin=public)
        page = context.new_page()
        page.set_default_timeout(15_000)
        try:
            page.goto(public)
            yield page
        finally:
            context.close()


def _address(analyzer: server.BackgroundServer) -> str:
    return f"ws://127.0.0.1:{analyzer.port}/ws?token={analyzer.token}"


def _host_page(analyzer: server.BackgroundServer) -> bytes:
    page = _HOST_PAGE.replace("{script}", f"{analyzer.url}viewer.js")
    return page.replace("{address}", _address(analyzer)).encode()


@pytest.fixture
def embedding(browser: Browser) -> Iterator[tuple[Page, server.BackgroundServer]]:
    """A page of an allowed origin that holds the element, without an error."""
    with _site() as (origin, pages):
        with server.BackgroundServer(port=0, allowed_origins=[origin]) as analyzer:
            pages["/"] = _host_page(analyzer)
            context = browser.new_context(viewport={"width": 1200, "height": 800})
            page = context.new_page()
            page.set_default_timeout(15_000)
            errors: list[str] = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.on(
                "console",
                lambda message: (
                    errors.append(message.text) if message.type == "error" else None
                ),
            )
            page.goto(origin)
            yield page, analyzer
            context.close()
            assert errors == []


def _heard(page: Page, name: str) -> list[Any]:
    """The details of the events of this name the host page has received."""
    heard = page.evaluate("window.heard")
    return [detail for event, detail in heard if event == name]


class TestEmbed:
    def test_another_page_detects_and_hears_of_it(
        self, embedding: tuple[Page, server.BackgroundServer]
    ) -> None:
        page, _ = embedding
        lines = _session().detect()

        _load(page)

        _count(page, len(lines))
        assert _heard(page, "lsfm-detect") == [{"count": len(lines)}]
        assert _heard(page, "lsfm-select") == []

        page.mouse.click(*_middle(page, lines[3]))
        _wait_for(page, lambda: len(_heard(page, "lsfm-select")) == 1)
        _row(page, 7).click()
        page.mouse.click(*_at(page, 5, 5))

        _wait_for(page, lambda: len(_heard(page, "lsfm-select")) == 3)
        assert _heard(page, "lsfm-select") == [
            {"index": 3, "line": pytest.approx(lines[3].tolist())},
            {"index": 7, "line": pytest.approx(lines[7].tolist())},
            {"index": -1},
        ]

    def test_a_detection_that_drops_the_selection_says_so(
        self, embedding: tuple[Page, server.BackgroundServer]
    ) -> None:
        page, _ = embedding
        _load(page)
        _row(page, 2).click()

        _part(page, "detect").click()

        _wait_for(page, lambda: len(_heard(page, "lsfm-detect")) == 2)
        assert _heard(page, "lsfm-select")[-1] == {"index": -1}

    def test_an_edit_of_the_selected_line_is_told(
        self, embedding: tuple[Page, server.BackgroundServer]
    ) -> None:
        page, _ = embedding
        session = _edit(page)

        _part(page, "move-shift").fill("2")
        _part(page, "keep").click()

        session.move_line(3, shift=2)
        _wait_for(page, lambda: len(_heard(page, "lsfm-select")) == 2)
        assert _heard(page, "lsfm-select")[-1] == {
            "index": 3,
            "line": pytest.approx(_lines_of(session)[3].tolist()),
        }

    def test_the_url_mounts_anew_and_removal_closes_the_socket(
        self, embedding: tuple[Page, server.BackgroundServer]
    ) -> None:
        page, analyzer = embedding
        sockets: list[Any] = []
        # once its socket has answered, the first page cannot report it late
        _load(page)
        page.on("websocket", lambda socket: sockets.append(socket))
        page.reload()
        _load(page)
        element = page.locator("lsfm-analyzer")
        assert len(sockets) == 1

        # another place in the page is no other address
        element.evaluate("element => document.body.append(element)")
        _settled(page)
        assert len(sockets) == 1 and not sockets[0].is_closed()

        canvas = _part(page, "canvas").element_handle()
        element.evaluate(
            "(element, url) => element.setAttribute('url', url)",
            f"{_address(analyzer)}&again",
        )

        _wait_for(page, lambda: len(sockets) == 2 and sockets[0].is_closed())
        assert canvas.evaluate(_LOST)
        expect(_part(page, "status")).to_contain_text("Choose an image")
        expect(_part(page, "canvas")).to_have_count(1)

        element.evaluate("element => element.remove()")

        _wait_for(page, lambda: sockets[1].is_closed())

    def test_the_url_is_a_property_too(
        self, embedding: tuple[Page, server.BackgroundServer]
    ) -> None:
        page, analyzer = embedding
        sockets: list[Any] = []
        _load(page)
        page.on("websocket", lambda socket: sockets.append(socket))
        element = page.locator("lsfm-analyzer")
        address = _address(analyzer)
        assert element.evaluate("element => element.url") == address

        element.evaluate(
            "(element, url) => { element.url = url; }", f"{address}&property"
        )

        _wait_for(page, lambda: len(sockets) == 1)
        assert element.get_attribute("url") == f"{address}&property"
        element.evaluate(
            "(element, url) => element.setAttribute('url', url)", f"{address}&attribute"
        )
        _wait_for(page, lambda: len(sockets) == 2 and sockets[0].is_closed())
        assert element.evaluate("element => element.url") == f"{address}&attribute"

        element.evaluate("element => { element.url = null; }")

        _wait_for(page, lambda: sockets[1].is_closed())
        assert element.get_attribute("url") is None

    def test_a_url_set_before_the_script_has_run_is_taken(
        self, browser: Browser
    ) -> None:
        with _site() as (origin, pages):
            with server.BackgroundServer(port=0, allowed_origins=[origin]) as analyzer:
                pages["/"] = (
                    '<!doctype html><link rel="icon" href="data:,">'
                    "<lsfm-analyzer></lsfm-analyzer>"
                    "<script>document.querySelector('lsfm-analyzer').url = "
                    f"'{_address(analyzer)}';</script>"
                    f'<script type="module" src="{analyzer.url}viewer.js"></script>'
                ).encode()
                context = browser.new_context()
                page = context.new_page()

                page.goto(origin)
                _load(page)

                _count(page, len(_session().detect()))
                element = page.locator("lsfm-analyzer")
                assert element.get_attribute("url") == _address(analyzer)
                context.close()

    def test_a_page_of_another_origin_gets_nothing(self, browser: Browser) -> None:
        with _site() as (origin, pages), _site() as (allowed, _):
            with server.BackgroundServer(port=0, allowed_origins=[allowed]) as analyzer:
                pages["/"] = _host_page(analyzer)
                context = browser.new_context()
                page = context.new_page()
                refused: list[str] = []
                page.on("console", lambda message: refused.append(message.text))

                page.goto(origin)

                # Chromium and Firefox speak of CORS, WebKit of access control
                _wait_for(
                    page,
                    lambda: any(
                        "CORS" in text or "Access-Control" in text for text in refused
                    ),
                )
                assert page.evaluate("!customElements.get('lsfm-analyzer')")
                outcome = page.evaluate(
                    """(url) => new Promise((resolve) => {
                        const socket = new WebSocket(url);
                        socket.onopen = () => resolve("open");
                        socket.onerror = () => resolve("refused");
                    })""",
                    _address(analyzer),
                )
                assert outcome == "refused"
                context.close()

    @_CHROMIUM_ONLY
    @pytest.mark.parametrize(
        "secure, said",
        [
            # asked and not answered, or refused: a browser without a window
            # refuses by itself
            (True, "(not been allowed to reach|blocks this page from reaching) this"),
            (False, "only over https"),
        ],
        ids=["not allowed", "no https"],
    )
    def test_a_page_from_a_public_address_says_what_holds_it_back(
        self, driver: Playwright, secure: bool, said: str
    ) -> None:
        with _site() as (origin, pages):
            public = f"http://analyzer.test:{urlsplit(origin).port}"
            with server.BackgroundServer(port=0, allowed_origins=[public]) as analyzer:
                with _public_page(driver, pages, origin, analyzer, secure) as page:
                    expect(_part(page, "error")).to_contain_text(re.compile(said))

    @_CHROMIUM_ONLY
    def test_a_page_from_a_public_address_works_once_it_is_allowed(
        self, driver: Playwright
    ) -> None:
        with _site() as (origin, pages):
            public = f"http://analyzer.test:{urlsplit(origin).port}"
            with server.BackgroundServer(port=0, allowed_origins=[public]) as analyzer:
                with _public_page(
                    driver,
                    pages,
                    origin,
                    analyzer,
                    True,
                    ("local-network-access",),
                ) as page:
                    _load(page)
                    _count(page, len(_session().detect()))

    def test_a_refused_server_names_the_origin_to_allow(self, browser: Browser) -> None:
        with _site() as (origin, pages), _site() as (allowed, _):
            with server.BackgroundServer(port=0, allowed_origins=[allowed]) as analyzer:
                with server.BackgroundServer(
                    port=0, allowed_origins=[origin]
                ) as scripts:
                    pages["/"] = (
                        '<!doctype html><link rel="icon" href="data:,">'
                        f'<lsfm-analyzer url="{_address(analyzer)}"></lsfm-analyzer>'
                        f'<script type="module" src="{scripts.url}viewer.js"></script>'
                    ).encode()
                    context = browser.new_context()
                    page = context.new_page()

                    page.goto(origin)

                    error = _part(page, "error")
                    expect(error).to_contain_text(f"allows the origin {origin}")
                    expect(error).to_contain_text(f"127.0.0.1:{analyzer.port}")
                    expect(error).not_to_contain_text(analyzer.token)
                    context.close()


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


class _Live:
    """A script's session on a server, and pages that look at it."""

    def __init__(
        self, browser: Browser, server_: server.BackgroundServer, session: Session
    ) -> None:
        self.session = session
        self.server = server_
        self._context = browser.new_context(viewport={"width": 1200, "height": 800})
        self.errors: list[str] = []

    def open(self) -> tuple[Page, list[str]]:
        """Open a page on the server.

        :return: The page and what it sends.
        """
        page = self._context.new_page()
        page.set_default_timeout(15_000)
        page.on("pageerror", lambda error: self.errors.append(str(error)))
        sent: list[str] = []
        page.on(
            "websocket",
            lambda socket: socket.on(
                "framesent", lambda frame: sent.append(str(frame))
            ),
        )
        page.goto(self.server.page_url)
        return page, sent

    def close(self) -> None:
        self._context.close()


@pytest.fixture
def live(browser: Browser) -> Iterator[_Live]:
    """A server that serves a script's session with lines."""
    session = _session()
    session.detect()
    with server.BackgroundServer(port=0, session=session) as background:
        looked = _Live(browser, background, session)
        yield looked
        looked.close()
    assert looked.errors == []


class TestLiveView:
    """The page of a server that holds a script's session follows it."""

    def test_it_shows_the_session_and_follows_a_move(self, live: _Live) -> None:
        page, sent = live.open()
        _count(page, len(_lines_of(live.session)))
        _part(page, "tab-lines").click()
        _row(page, 2).click()

        live.session.move_line(3, shift=4.0)

        _expect_ends(page, 3, _lines_of(live.session)[3])
        _settled(page)
        # the number of lines is kept, and with it the selection
        expect(_part(page, "canvas")).to_have_attribute("data-selected", "2")
        expect(_steps(page)).to_have_text(["Move line 3"])
        assert _asked(sent, "detect") == 0

    def test_a_tool_run_from_python_is_shown(self, live: _Live) -> None:
        page, sent = live.open()
        _count(page, len(_lines_of(live.session)))
        _part(page, "tab-lines").click()

        live.session.run_tool("Flip direction")

        expect(_steps(page)).to_have_text(["Flip direction"])
        _expect_ends(page, 3, _lines_of(live.session)[3])
        assert _asked(sent, "run_tool") == 0

    def test_another_image_and_detection_are_followed(self, live: _Live) -> None:
        page, sent = live.open()
        _count(page, len(_lines_of(live.session)))
        fitted = _view(page)
        pixels = np.tile(_pixels(), (2, 2))

        live.session.load_image(pixels)
        live.session.set_detector("LsdEL")
        count = len(live.session.detect())

        _count(page, count)
        _settled(page)
        expect(_part(page, "detector")).to_have_value("LsdEL")
        assert _view(page) != pytest.approx(fitted)  # the larger image is fitted
        assert _line_pixels(_canvas(page)) > 100
        assert _asked(sent, "detect") == 0

    def test_a_changed_parameter_is_shown_without_a_detection(
        self, live: _Live
    ) -> None:
        page, sent = live.open()
        _count(page, len(_lines_of(live.session)))
        _part(page, "tab-detect").click()

        live.session.set_parameters({"edge_min_pixels": 77})

        expect(_part(page, "param-edge_min_pixels")).to_have_value("77")
        expect(_part(page, "status")).to_contain_text("No lines yet.")
        _settled(page)
        assert live.session.lines is None
        assert _asked(sent, "detect") == 0

    def test_what_a_page_does_is_in_the_script_and_on_other_pages(
        self, live: _Live
    ) -> None:
        first, _ = live.open()
        second, _ = live.open()
        count = len(_lines_of(live.session))
        _count(first, count)
        _count(second, count)
        _part(second, "tab-lines").click()

        _move(first, 3, 4.0)

        _wait_for(first, lambda: live.session.steps == ["Move line 3"])
        _expect_ends(second, 3, _lines_of(live.session)[3])

        _part(first, "tab-detect").click()
        _set(first, "param-edge_min_pixels", "77")

        session = live.session
        _wait_for(first, lambda: session.lines is not None and not session.steps)
        values = {p.name: p.value for p in live.session.parameters()}
        assert values["edge_min_pixels"] == 77
        _count(second, len(_lines_of(live.session)))

    def test_many_changes_at_once_are_read_once_more_not_each(
        self, live: _Live
    ) -> None:
        page, sent = live.open()
        _count(page, len(_lines_of(live.session)))
        _settled(page)
        before = _asked(sent, "lines")

        with live.session.lock:
            for _ in range(25):
                live.session.move_line(3, shift=1.0)
                live.session.move_line(3, shift=-1.0)
            live.session.move_line(3, shift=4.0)

        _expect_ends(page, 3, _lines_of(live.session)[3])
        _settled(page)
        page.wait_for_timeout(300)
        assert 1 <= _asked(sent, "lines") - before <= 2

    def test_the_page_saves_what_the_session_writes(self, live: _Live) -> None:
        page, _ = live.open()
        _count(page, len(_lines_of(live.session)))
        _part(page, "tab-lines").click()
        with page.expect_download() as download:
            _part(page, "csv").click()

        text = download.value.path().read_text(encoding="utf-8")

        assert text == live.session.csv()


def _compare_tab(page: _Holder) -> None:
    _part(page, "tab-compare").click()
    expect(_part(page, "panel-compare")).to_be_visible()


def _choose_detectors(page: _Holder, names: tuple[str, ...]) -> None:
    _part(page, "compare-none").click()
    for name in names:
        _part(page, "compare-detectors").get_by_label(name, exact=True).check()


class TestCompare:
    def test_detectors_are_compared_drawn_and_used(self, page: Page) -> None:
        _with_truth(page)
        _compare_tab(page)
        _choose_detectors(page, ("LsdCC", "LsdEL"))
        session = _session()
        session.load_ground_truth(_truth_csv(_truth_rows()))
        first, second = compare(session, ["LsdCC", "LsdEL"])

        _part(page, "compare-start").click()

        expect(_part(page, "compare-status")).to_have_text("Ran 2 of 2.")
        row = _part(page, "compare-entry-1")
        expect(row.locator("td").nth(1)).to_have_text(str(len(second.lines)))
        assert first.evaluation is not None
        expect(_part(page, "compare-entry-0").locator("td").nth(3)).to_have_text(
            f"{first.evaluation.f1:.3f}"
        )
        canvas = _part(page, "canvas")
        row.get_by_role("checkbox").check()
        expect(canvas).to_have_attribute(
            "data-extra-comparison", str(len(second.lines))
        )
        row.get_by_role("button", name="Use").click()
        expect(_part(page, "detector")).to_have_value("LsdEL")
        _count(page, len(second.lines))

        # another image has nothing to do with what was compared
        _load(page, _textured())
        expect(canvas).not_to_have_attribute("data-extra-comparison", re.compile("."))
        expect(row.get_by_role("checkbox")).to_be_disabled()
        expect(_part(page, "compare-status")).to_have_text("Of an image shown before.")

    def test_a_running_comparison_is_cancelled(
        self, page: Page, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        _load(page)
        _compare_tab(page)
        release = _hold(monkeypatch, "detect")
        _part(page, "compare-start").click()
        expect(_part(page, "compare-cancel")).to_be_enabled()
        expect(_part(page, "search-start")).to_be_disabled()
        _part(page, "compare-cancel").click()
        page.wait_for_timeout(200)
        release.set()
        expect(_part(page, "compare-status")).to_contain_text("Cancelled")
        expect(_part(page, "compare-start")).to_be_enabled()

    def test_a_search_is_run_and_its_best_applied(self, page: Page) -> None:
        _with_truth(page)
        _compare_tab(page)
        expect(_part(page, "search-detector")).to_have_text("LsdCC")
        # the parameters arrive after the detector's name
        expect(_part(page, "search-on-edge_min_pixels")).to_be_checked()
        for box in _part(page, "search-space").get_by_role("checkbox").all():
            box.uncheck()
        _part(page, "search-on-edge_min_pixels").check()
        _part(page, "search-low-edge_min_pixels").fill("5")
        _part(page, "search-high-edge_min_pixels").fill("500")
        _part(page, "search-step-edge_min_pixels").fill("495")
        _part(page, "search-strategy").select_option("grid")

        _part(page, "search-start").click()

        expect(_part(page, "search-status")).to_have_text("Ran 2 of 2.")
        expect(_part(page, "search-baseline")).to_contain_text("current: ")
        best = _part(page, "search-trial-0")
        expect(best).to_contain_text("edge_min_pixels 5")
        best.get_by_role("button", name="Apply").click()
        _part(page, "tab-detect").click()
        expect(_part(page, "param-edge_min_pixels")).to_have_value("5")
        _settled(page)

    def test_the_line_graph_and_the_edge_segments_are_shown(self, page: Page) -> None:
        _load(page)
        canvas = _part(page, "canvas")
        _part(page, "display-summary").click()
        _part(page, "show-graph").check()
        session = _session()
        session.detect()
        graph = session.line_graph()
        nodes = sum(kind != "Endpoint" for kind in graph.types)
        expect(canvas).to_have_attribute(
            "data-extra-graph", str(len(graph.links) + nodes)
        )
        expect(_part(page, "graph-legend")).to_contain_text("between edges")
        _part(page, "show-graph").uncheck()
        expect(canvas).not_to_have_attribute("data-extra-graph", re.compile("."))

        _part(page, "detector").select_option("LsdEL")
        _settled(page)
        _part(page, "layer").select_option("edge_segments")
        expect(canvas).to_have_attribute("data-shown", "edge_segments")


def _moved() -> NDArray[np.uint8]:
    """The right picture to :func:`_pixels`, 8 pixels to the left of it."""
    return np.roll(_pixels(), -8, axis=1)


def _in_pair(page: _Holder, side: str, line: NDArray[np.float64]) -> None:
    """Click the middle of a line in one of the two pictures of a pair."""
    canvas = _part(page, "pictures")
    box = canvas.bounding_box()
    assert box is not None
    half = (box["width"] - 12) / 2
    scale = min(half / _WIDTH, box["height"] / _HEIGHT)
    x = (line[0] + line[2]) / 2 + 0.5 - _WIDTH / 2
    y = (line[1] + line[3]) / 2 + 0.5 - _HEIGHT / 2
    left = half + 12 if side == "right" else 0
    canvas.click(
        position={"x": left + half / 2 + x * scale, "y": box["height"] / 2 + y * scale}
    )


def _pair_settled(page: _Holder) -> None:
    for name in ("lsfm-matches", "lsfm-lines3d"):
        expect(page.locator(name)).to_have_attribute("data-busy", "false")


def _states_matches(view: _Holder, matches: int) -> None:
    """Wait until the view of the two pictures states this many matches.

    :param view: What holds that view alone, as ``lsfm-lines3d`` counts too.
    """
    expect(_part(view, "count")).to_contain_text(f"{matches} matches")


@contextmanager
def _pair_page(
    browser: Browser, serving: server.BackgroundServer, *, load: bool = True
) -> Iterator[Page]:
    """The page of two pictures, which has to get through without an error."""
    context = browser.new_context(viewport={"width": 1300, "height": 950})
    page = context.new_page()
    page.set_default_timeout(15_000)
    errors: list[str] = []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.on(
        "console",
        lambda message: (
            errors.append(message.text) if message.type == "error" else None
        ),
    )
    page.goto(f"{serving.url}pair#token={serving.token}")
    # The matchers widen their list, which moves what stands after it in the
    # toolbar: a click while they arrive can miss its button.
    expect(_part(page, "matcher").locator("option")).not_to_have_count(0)
    if load:
        for side, pixels in (("left", _pixels()), ("right", _moved())):
            _part(page, f"drop-{side}").set_input_files(
                {"name": f"{side}.png", "mimeType": "image/png", "buffer": _png(pixels)}
            )
        expect(_part(page, "match")).to_be_enabled()
    yield page
    context.close()
    assert errors == []


def _served_pair() -> Pair:
    pair = Pair()
    pair.left.load_image(_pixels())
    pair.right.load_image(_moved())
    pair.detect()
    return pair


class TestPair:
    """The page of two pictures: the matched lines and their 3D lines."""

    def test_matches_are_selected_joined_and_removed(
        self, browser: Browser, running: server.BackgroundServer
    ) -> None:
        with _pair_page(browser, running) as page:
            pictures = _part(page, "pictures")
            expect(pictures).to_have_attribute("data-lines", "24")
            expect(_part(page, "choose-left")).to_be_hidden()
            _part(page, "match").click()
            _pair_settled(page)
            _states_matches(page.locator("lsfm-matches"), 12)
            expect(pictures).to_have_attribute("data-links", "12")
            lines = _served_pair().left.lines
            assert lines is not None

            # a line is selected with its partner
            _in_pair(page, "left", lines[4])
            expect(pictures).to_have_attribute("data-selected", "4:4")
            expect(_part(page, "join")).to_be_disabled()
            _part(page, "remove").click()
            _states_matches(page.locator("lsfm-matches"), 11)
            _pair_settled(page)
            expect(_part(page, "remove")).to_be_disabled()

            # two lines without a partner are joined by hand
            _in_pair(page, "left", lines[4])
            expect(pictures).to_have_attribute("data-selected", "4:4")
            _part(page, "join").click()
            _states_matches(page.locator("lsfm-matches"), 12)
            expect(
                page.locator("lsfm-matches").locator('[data-testid="count"]')
            ).to_contain_text("matched by hand")

            with page.expect_download() as download:
                _part(page, "matches-csv").click()
            assert download.value.suggested_filename == "matches.csv"
            rows = download.value.path().read_text(encoding="utf-8").splitlines()
            assert len(rows) == 13

    def test_each_view_of_the_pair_has_its_guide(
        self, browser: Browser, running: server.BackgroundServer
    ) -> None:
        with _pair_page(browser, running, load=False) as page:
            for view, guide, title in (
                ("lsfm-matches", "matching", "Matching two pictures"),
                ("lsfm-lines3d", "lines-3d", "3D lines"),
            ):
                part = page.locator(view)
                part.locator(f'[data-testid="guide-{guide}"]').click()
                panel = part.locator('[data-testid="guide-panel"]')
                expect(panel.locator("h2")).to_have_text(title)
                page.keyboard.press("Escape")
                expect(panel).to_have_count(0)

    def test_a_line_without_a_match_offers_no_removal(self, browser: Browser) -> None:
        pair = _served_pair()
        pair.set_matches([[0, 0]])
        with server.BackgroundServer(port=0, pair=pair) as serving:
            with _pair_page(browser, serving, load=False) as page:
                _states_matches(page.locator("lsfm-matches"), 1)
                lines = pair.left.lines
                assert lines is not None
                _in_pair(page, "left", lines[4])
                expect(_part(page, "pictures")).to_have_attribute(
                    "data-selected", "4:-1"
                )
                expect(_part(page, "remove")).to_be_disabled()

    def test_the_3d_lines_are_computed_and_selected(
        self, browser: Browser, running: server.BackgroundServer
    ) -> None:
        with _pair_page(browser, running) as page:
            space = page.locator("lsfm-lines3d")
            count = space.locator('[data-testid="count"]')
            expect(count).to_contain_text("No calibration")
            _part(page, "match").click()
            _states_matches(page.locator("lsfm-matches"), 12)
            space.locator("summary").click()
            expect(_part(page, "cx")).to_have_value("159.5")
            _part(page, "focal").fill("400")
            _part(page, "baseline").fill("1")
            _part(page, "calibrate").click()
            space.locator("summary").click()
            expect(count).to_contain_text("Ready to reconstruct")

            _part(page, "reconstruct").click()

            # the six upright lines; the level ones are along the epipolar line
            expect(count).to_contain_text("6 3D lines, 6 without (6 along the epipolar")
            expect(_part(page, "space")).to_have_attribute("data-lines", "6")
            lines = _served_pair().left.lines
            assert lines is not None
            _in_pair(page, "left", lines[4])
            expect(count).to_contain_text("selected: depth 50.0 to 50.0")
            _in_pair(page, "left", lines[1])
            expect(count).to_contain_text("selected has no 3D line: epipolar")
            _part(page, "front").click()
            _part(page, "color").select_option("distance")
            with page.expect_download() as download:
                _part(page, "obj").click()
            assert download.value.suggested_filename == "lines3d.obj"
            text = download.value.path().read_text(encoding="utf-8")
            assert text.startswith("v ")

    def test_a_scaled_picture_is_calibrated_in_its_loaded_pixels(
        self, browser: Browser, running: server.BackgroundServer
    ) -> None:
        with _pair_page(browser, running) as page:
            left = page.locator('lsfm-detector[side="left"]')
            field = left.locator('[data-testid="scale"]')
            field.fill("2")
            field.blur()
            _pair_settled(page)
            _part(page, "match").click()
            space = page.locator("lsfm-lines3d")
            count = space.locator('[data-testid="count"]')
            _pair_settled(page)
            space.locator("summary").click()
            expect(_part(page, "cx")).to_have_value("159.5")
            _part(page, "focal").fill("400")
            _part(page, "baseline").fill("1")
            _part(page, "calibrate").click()
            space.locator("summary").click()

            _part(page, "reconstruct").click()

            expect(_part(page, "space")).not_to_have_attribute("data-lines", "0")
            expect(count).not_to_contain_text("No calibration")

    def test_a_setting_of_one_picture_detects_it_anew(
        self, browser: Browser, running: server.BackgroundServer
    ) -> None:
        with _pair_page(browser, running) as page:
            _part(page, "match").click()
            _states_matches(page.locator("lsfm-matches"), 12)
            left = page.locator('lsfm-detector[side="left"]')

            field = left.locator('[data-testid="param-edge_min_pixels"]')
            field.fill("100")
            field.blur()

            # the sides of the two smaller rectangles are shorter than that
            expect(_part(page, "pictures")).to_have_attribute("data-lines", "16")
            expect(
                page.locator("lsfm-matches").locator('[data-testid="count"]')
            ).to_contain_text("not matched · left 4 lines, right 12 lines")

    def test_what_a_script_does_with_a_served_pair_is_shown(
        self, browser: Browser
    ) -> None:
        pair = _served_pair()
        with server.BackgroundServer(port=0, pair=pair) as serving:
            with _pair_page(browser, serving, load=False) as page:
                pictures = _part(page, "pictures")
                expect(pictures).to_have_attribute("data-lines", "24")

                pair.match()
                _states_matches(page.locator("lsfm-matches"), 12)
                pair.set_matches([[0, 0], [1, 1]])
                _states_matches(page.locator("lsfm-matches"), 2)

                _part(page, "match").click()
                _states_matches(page.locator("lsfm-matches"), 12)
                found = pair.matches
                assert found is not None and len(found.pairs) == 12

    def test_the_views_of_a_pair_work_in_a_notebook(self, page: Page) -> None:
        pair = _served_pair()
        view = MatchesView(pair)
        notebook = _Notebook(page, view, more=("_part", "height", "selected_right"))
        shown = notebook.show()
        pictures = _part(shown, "pictures")
        expect(pictures).to_have_attribute("data-lines", "24")

        _part(shown, "match").click()
        _wait_for(page, lambda: pair.matches is not None)
        _states_matches(shown, 12)
        lines = pair.left.lines
        assert lines is not None
        _in_pair(shown, "left", lines[4])
        _wait_for(page, lambda: (view.selected, view.selected_right) == (4, 4))

        view.selected, view.selected_right = 2, 2
        notebook.flush()
        expect(pictures).to_have_attribute("data-selected", "2:2")

        pair.remove_match(2)
        notebook.flush()
        _states_matches(shown, 11)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))


#: A page of another application that puts the views on their own together.
_PARTS_PAGE = """<!doctype html>
<meta charset="utf-8">
<title>A page of views</title>
<link rel="icon" href="data:,">
<script>
  window.heard = [];
  for (const name of ["lsfm-detect", "lsfm-select"]) {
    document.addEventListener(name, (event) => window.heard.push([name, event.detail]));
  }
</script>
<script type="module" src="{script}"></script>
<style>lsfm-lines { width: 500px; } lsfm-surface, lsfm-profile { width: 500px; }</style>
<lsfm-session url="{address}">
  <lsfm-lines></lsfm-lines>
  <lsfm-surface></lsfm-surface>
  <lsfm-profile></lsfm-profile>
</lsfm-session>
"""


@contextmanager
def _parts_page(
    browser: Browser, session: Session | None = None, layout: str = _PARTS_PAGE
) -> Iterator[tuple[Page, list[str]]]:
    """The page of views against a server, and what its pages send.

    It has to get through without an error.
    """
    with _site() as (origin, pages):
        with server.BackgroundServer(
            port=0, allowed_origins=[origin], session=session
        ) as analyzer:
            page_text = layout.replace("{script}", f"{analyzer.url}viewer.js")
            pages["/"] = page_text.replace("{address}", _address(analyzer)).encode()
            context = browser.new_context(viewport={"width": 1200, "height": 900})
            page = context.new_page()
            page.set_default_timeout(15_000)
            errors: list[str] = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.on(
                "console",
                lambda message: (
                    errors.append(message.text) if message.type == "error" else None
                ),
            )
            sent: list[str] = []
            page.on(
                "websocket",
                lambda socket: socket.on(
                    "framesent", lambda frame: sent.append(str(frame))
                ),
            )
            page.goto(origin)
            yield page, sent
            context.close()
            assert errors == []


def _lines_view(page: _Holder, lines: int) -> None:
    """Wait until the view of lines draws this many."""
    expect(page.locator('lsfm-lines [data-testid="canvas"]')).to_have_attribute(
        "data-count", str(lines)
    )


class TestParts:
    def test_views_of_one_session_detect_once_and_follow_the_selection(
        self, browser: Browser
    ) -> None:
        session = _session()
        lines = session.detect()
        with _parts_page(browser) as (page, sent):
            page.locator('lsfm-lines [data-testid="file"]').set_input_files(
                {"name": "a.png", "mimeType": "image/png", "buffer": _png(_pixels())}
            )
            _lines_view(page, len(lines))
            canvas = page.locator('lsfm-lines [data-testid="canvas"]')
            expect(page.locator('lsfm-lines [data-testid="choose"]')).to_be_hidden()
            expect(
                page.locator('lsfm-surface [data-testid="surface-caption"]')
            ).to_contain_text("Select a line")

            page.mouse.click(*_middle(page, lines[3]))

            expect(canvas).to_have_attribute("data-selected", "3")
            _surface_of(page, session, 3)
            assert _asked(sent, "detect") == 1
            assert _heard(page, "lsfm-detect") == [{"count": len(lines)}]
            assert _heard(page, "lsfm-select") == [
                {"index": 3, "line": pytest.approx(lines[3].tolist())}
            ]

    def test_a_script_shows_in_the_views_of_a_live_session(
        self, browser: Browser
    ) -> None:
        script = _session()
        lines = script.detect()
        with _parts_page(browser, script) as (page, sent):
            _lines_view(page, len(lines))
            page.mouse.click(*_middle(page, lines[3]))
            _surface_of(page, script, 3)

            script.move_line(3, shift=1.0)

            _surface_of(page, script, 3)
            _wait_for(
                page,
                lambda: (
                    _heard(page, "lsfm-select")[-1]["line"]
                    == pytest.approx(_lines_of(script)[3].tolist())
                ),
            )
            script.set_parameters({"edge_min_pixels": 40})
            _lines_view(page, 0)
            expect(page.locator('lsfm-lines [data-testid="canvas"]')).to_have_attribute(
                "data-selected", "-1"
            )
            # following never detects
            assert _asked(sent, "detect") == 0

    def test_other_numbers_are_drawn_over_the_first(self, page: Page) -> None:
        expect(_part(page, "status")).to_contain_text("Choose an image")
        page.evaluate("""() => {
                const view = document.createElement("lsfm-lines");
                view.style.width = "400px";
                view.data = {
                    image: { pixels: new Uint8Array(100 * 100), width: 100, height: 100 },
                    lines: [],
                };
                document.body.replaceChildren(view);
            }""")
        view = page.locator("lsfm-lines")
        _wait_for(page, lambda: _shot(view, "canvas").max() < 60)

        view.evaluate("""view => (view.data = {
                image: {
                    pixels: new Uint8Array(100 * 100).fill(200),
                    width: 100,
                    height: 100,
                },
                lines: [],
            })""")

        _wait_for(page, lambda: _shot(view, "canvas").max() > 190)

    def test_a_layer_that_is_left_is_not_drawn_late(
        self, browser: Browser, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        script = _session()
        lines = script.detect()
        layer = script.layers()[0].name
        with _parts_page(browser, script) as (page, sent):
            _lines_view(page, len(lines))
            view = page.locator("lsfm-lines")
            _wait_for(page, lambda: _line_pixels(_shot(view, "canvas")) > 100)
            shown = _shot(view, "canvas")
            release = _hold(monkeypatch, "layer_image")

            view.evaluate("(view, name) => view.setAttribute('layer', name)", layer)
            _wait_for(page, lambda: _asked(sent, "layer_image") == 1)
            view.evaluate("view => view.setAttribute('layer', 'image')")
            release.set()
            page.wait_for_timeout(500)

            assert np.array_equal(_shot(view, "canvas"), shown)

    def test_a_dragged_line_is_a_step_of_the_session(self, browser: Browser) -> None:
        script = _session()
        lines = script.detect()
        with _parts_page(browser, script) as (page, _):
            _lines_view(page, len(lines))
            start = _middle(page, lines[3])
            page.mouse.click(*start)
            expect(page.locator('lsfm-lines [data-testid="canvas"]')).to_have_attribute(
                "data-selected", "3"
            )

            page.mouse.move(*start)
            page.mouse.down()
            page.mouse.move(start[0] + 30, start[1] + 10, steps=4)
            page.mouse.up()

            _wait_for(page, lambda: bool(script.steps))
            assert not np.allclose(_lines_of(script)[3], lines[3])

    def test_numbers_are_shown_without_a_session(self, page: Page) -> None:
        sent = _sent_frames(page)
        session = _session()
        lines = session.detect()
        surface = session.quality_surface(0)
        # what the page itself has asked for
        expect(_part(page, "status")).to_contain_text("Choose an image")
        _settled(page)
        before = len(sent)
        page.evaluate(
            """([pixels, lines, values, shift]) => {
                const view = document.createElement("lsfm-lines");
                view.style.width = "400px";
                view.data = {
                    image: { pixels: Uint8Array.from(pixels), width: 320, height: 240 },
                    lines,
                };
                const surface = document.createElement("lsfm-surface");
                surface.style.width = "400px";
                surface.data = { values, shift, rotation: 1 };
                document.body.replaceChildren(view, surface);
            }""",
            [
                _pixels().ravel().tolist(),
                lines.ravel().tolist(),
                surface.values.ravel().tolist(),
                1,
            ],
        )

        _lines_view(page, len(lines))
        expect(page.locator('lsfm-surface [data-testid="surface"]')).to_have_attribute(
            "data-grid", re.compile("^41,")
        )
        expect(
            page.locator('lsfm-surface [data-testid="surface-values"]')
        ).to_be_hidden()
        _wait_for(
            page,
            lambda: _line_pixels(_shot(page.locator("lsfm-lines"), "canvas")) > 100,
        )
        assert len(sent) == before

    def test_a_lost_context_is_made_again_with_the_lines(
        self, browser: Browser
    ) -> None:
        script = _session()
        lines = script.detect()
        with _parts_page(browser, script) as (page, _):
            _lines_view(page, len(lines))
            view = page.locator("lsfm-lines")
            _wait_for(page, lambda: _line_pixels(_shot(view, "canvas")) > 100)
            shown = _line_pixels(_shot(view, "canvas"))
            lost = view.locator('[data-testid="canvas"]').element_handle()

            lost.evaluate(
                "canvas => canvas.getContext('webgl2')"
                ".getExtension('WEBGL_lose_context').loseContext()"
            )

            _wait_for(page, lambda: not lost.evaluate("canvas => canvas.isConnected"))
            _wait_for(page, lambda: _line_pixels(_shot(view, "canvas")) == shown)
            expect(view.locator('[data-testid="canvas"]')).to_have_attribute(
                "data-count", str(len(lines))
            )

    def test_a_context_the_browser_does_not_give_back_is_said(
        self, browser: Browser
    ) -> None:
        script = _session()
        lines = script.detect()
        with _parts_page(browser, script) as (page, _):
            _lines_view(page, len(lines))
            view = page.locator("lsfm-lines")
            _wait_for(page, lambda: _line_pixels(_shot(view, "canvas")) > 100)
            shown = _line_pixels(_shot(view, "canvas"))
            notice = view.locator('[data-testid="drawing-notice"]')
            expect(notice).to_have_count(0)

            # as a browser does that has no context left to give
            view.locator('[data-testid="canvas"]').evaluate(
                "canvas => {"
                " const lose = canvas.getContext('webgl2')"
                "   .getExtension('WEBGL_lose_context');"
                " const get = HTMLCanvasElement.prototype.getContext;"
                " window.giveContexts = () => {"
                "   HTMLCanvasElement.prototype.getContext = get; };"
                " HTMLCanvasElement.prototype.getContext = function (kind, ...more) {"
                "   return kind === 'webgl2' ? null : get.call(this, kind, ...more); };"
                " lose.loseContext(); }"
            )

            expect(notice).to_contain_text("gives this view no drawing context")
            page.evaluate("() => window.giveContexts()")
            view.hover()
            expect(notice).to_have_count(0)
            _wait_for(page, lambda: _line_pixels(_shot(view, "canvas")) == shown)

    def test_a_context_lost_twice_in_a_row_says_how_to_get_it_back(
        self, browser: Browser
    ) -> None:
        script = _session()
        lines = script.detect()
        with _parts_page(browser, script) as (page, _):
            _lines_view(page, len(lines))
            view = page.locator("lsfm-lines")
            _wait_for(page, lambda: _line_pixels(_shot(view, "canvas")) > 100)
            shown = _line_pixels(_shot(view, "canvas"))
            notice = view.locator('[data-testid="drawing-notice"]')
            lose = (
                "canvas => canvas.getContext('webgl2')"
                ".getExtension('WEBGL_lose_context').loseContext()"
            )
            first = view.locator('[data-testid="canvas"]').element_handle()
            first.evaluate(lose)
            _wait_for(page, lambda: not first.evaluate("canvas => canvas.isConnected"))
            _wait_for(page, lambda: _line_pixels(_shot(view, "canvas")) == shown)

            # within ten seconds, so that nothing but a person asks for another
            view.locator('[data-testid="canvas"]').evaluate(lose)

            expect(notice).to_contain_text("taken this view's drawing context away")
            view.hover()
            expect(notice).to_have_count(0)
            _wait_for(page, lambda: _line_pixels(_shot(view, "canvas")) == shown)

    def test_widget_views_show_the_kernels_session(self, page: Page) -> None:
        session = _session()
        view = LineView(session)
        notebook = _Notebook(
            page, view, more=("_part", "layer", "arrows", "height", "data")
        )

        shown = notebook.show()

        canvas = shown.locator('[data-testid="canvas"]')
        assert view.lines is not None
        expect(canvas).to_have_attribute("data-count", str(len(view.lines)))
        view.selected = 2
        notebook.flush()
        expect(canvas).to_have_attribute("data-selected", "2")

        # as for the whole page, a refresh detects where the lines are gone
        session.set_parameters({"edge_min_pixels": 40})
        notebook.flush()
        expect(canvas).to_have_attribute("data-count", "0")
        view.refresh()
        notebook.flush()

        _wait_for(page, lambda: session.lines is not None)
        assert view.lines is not None
        expect(canvas).to_have_attribute("data-count", str(len(view.lines)))

    def test_the_profile_follows_and_marks_its_cross_section(
        self, browser: Browser
    ) -> None:
        script = _session()
        lines = script.detect()
        with _parts_page(browser, script) as (page, sent):
            _lines_view(page, len(lines))
            view = page.locator("lsfm-lines")
            canvas = view.locator('[data-testid="canvas"]')
            plot = page.locator('lsfm-profile [data-testid="profile"]')
            mean = script.profile(3, np.arange(-5.0, 6.0))[0]

            page.mouse.click(*_middle(page, lines[3]))

            expect(plot).to_have_attribute("data-line", "3")
            stated = plot.get_attribute("data-mean")
            assert stated is not None
            assert [float(value) for value in stated.split(",")] == pytest.approx(
                mean.tolist()
            )
            expect(canvas).to_have_attribute("data-selected", "3")
            unmarked = _shot(view, "canvas")

            page.locator('lsfm-profile [data-testid="full"]').check()

            value = page.locator('lsfm-profile [data-testid="value-at"]')
            expect(value).to_contain_text("at ")
            expect(
                page.locator('lsfm-profile [data-testid="along"]')
            ).to_have_attribute("data-line", "3")
            _wait_for(
                page,
                lambda: (
                    not np.array_equal(
                        np.asarray(_shot(view, "canvas")), np.asarray(unmarked)
                    )
                ),
            )
            before = value.text_content()
            page.locator('lsfm-profile [data-testid="position"]').fill("100")
            expect(value).not_to_have_text(str(before))
            assert _asked(sent, "detect") == 0

    def test_a_part_opens_its_guide_and_a_page_can_hide_the_button(
        self, page: Page
    ) -> None:
        expect(_part(page, "status")).to_contain_text("Choose an image")
        page.evaluate("""() => {
                const part = document.createElement("lsfm-detector");
                part.style.width = "340px";
                document.body.replaceChildren(part);
            }""")
        button = page.locator('lsfm-detector [data-testid="guide-detector"]')
        panel = page.locator('lsfm-detector [data-testid="guide-panel"]')

        button.click()

        expect(panel.locator("h2")).to_have_text("Detector and parameters")
        page.keyboard.press("Escape")
        expect(panel).to_have_count(0)

        page.add_style_tag(content="lsfm-detector::part(guide) { display: none; }")

        expect(button).to_be_hidden()

    def test_a_part_that_is_removed_closes_its_guide(self, page: Page) -> None:
        expect(_part(page, "status")).to_contain_text("Choose an image")
        page.evaluate("""() => {
                window.keydown = new Set();
                const add = document.addEventListener.bind(document);
                const remove = document.removeEventListener.bind(document);
                document.addEventListener = (type, listener, options) => {
                    if (type === "keydown") window.keydown.add(listener);
                    add(type, listener, options);
                };
                document.removeEventListener = (type, listener, options) => {
                    window.keydown.delete(listener);
                    remove(type, listener, options);
                };
                const part = document.createElement("lsfm-detector");
                document.body.replaceChildren(part);
            }""")
        page.locator('lsfm-detector [data-testid="guide-detector"]').click()
        assert page.evaluate("window.keydown.size") == 1

        page.evaluate("document.body.replaceChildren()")

        _wait_for(page, lambda: page.evaluate("window.keydown.size") == 0)

    def test_a_profile_of_numbers_is_drawn_without_a_session(self, page: Page) -> None:
        sent = _sent_frames(page)
        expect(_part(page, "status")).to_contain_text("Choose an image")
        _settled(page)
        before = len(sent)

        page.evaluate("""() => {
                const view = document.createElement("lsfm-profile");
                view.style.width = "400px";
                view.data = {
                    offsets: [-1, 0, 1],
                    mean: [1, 4, 2],
                    deviation: [0, 1, 0],
                    along: { values: [3, 4, 5], step: 1, length: 2 },
                };
                document.body.replaceChildren(view);
            }""")

        plot = page.locator('lsfm-profile [data-testid="profile"]')
        expect(plot).to_have_attribute("data-mean", "1,4,2")
        expect(page.locator('lsfm-profile [data-testid="along"]')).to_have_attribute(
            "data-values", "3,4,5"
        )
        expect(
            page.locator('lsfm-profile [data-testid="profile-values"]')
        ).to_be_hidden()
        assert len(sent) == before

    def test_a_profile_is_drawn_at_its_offsets(self, page: Page) -> None:
        expect(_part(page, "status")).to_contain_text("Choose an image")
        page.evaluate("""() => {
                const view = document.createElement("lsfm-profile");
                view.style.width = "400px";
                view.data = {
                    offsets: [-1, 0, 1, 9],
                    mean: [0, 0, 10, 0],
                    deviation: [0, 0, 0, 0],
                };
                document.body.replaceChildren(view);
            }""")
        view = page.locator("lsfm-profile")
        expect(view.locator('[data-testid="profile"]')).to_have_attribute(
            "data-mean", "0,0,10,0"
        )

        shot = _shot(view, "profile")

        blue = (shot[:, :, 0] < 80) & (shot[:, :, 2] > 150)
        rows, columns = np.nonzero(blue)
        peak = columns[rows == rows.min()].mean() / shot.shape[1]
        # the third of four values, but only a fifth of the way along the offsets
        assert peak < 0.45

    def test_a_widget_profile_marks_its_place_in_python(self, page: Page) -> None:
        session = _session()
        session.detect()
        view = ProfileView(session, full=True)
        view.selected = 2
        notebook = _Notebook(
            page, view, more=("_part", "layer", "height", "data", "full", "mark")
        )

        shown = notebook.show()

        expect(shown.locator('[data-testid="profile"]')).to_have_attribute(
            "data-line", "2"
        )
        _wait_for(page, lambda: len(view.mark) == 4)


#: A page of another application with the lines and the panels around them.
_PANELS_PAGE = _PARTS_PAGE.replace(
    """  <lsfm-lines></lsfm-lines>
  <lsfm-surface></lsfm-surface>
  <lsfm-profile></lsfm-profile>
""",
    """  <lsfm-lines></lsfm-lines>
  <lsfm-table></lsfm-table>
  <lsfm-detector style="width: 340px"></lsfm-detector>
  <lsfm-tools style="width: 340px"></lsfm-tools>
  <lsfm-evaluation style="width: 420px"></lsfm-evaluation>
""",
)


def _panel(page: Page, name: str, part: str) -> Locator:
    """An element of one of the panels, by its test id."""
    return page.locator(f'lsfm-{name} [data-testid="{part}"]')


def _rows_of(page: Page) -> Locator:
    return _panel(page, "table", "row")


class TestPanels:
    def test_the_table_and_the_lines_share_the_selection(
        self, browser: Browser
    ) -> None:
        script = _session()
        lines = script.detect()
        with _parts_page(browser, script, _PANELS_PAGE) as (page, sent):
            _lines_view(page, len(lines))

            _panel(page, "table", "row").nth(3).click()

            expect(page.locator('lsfm-lines [data-testid="canvas"]')).to_have_attribute(
                "data-selected", "3"
            )
            expect(_rows_of(page).nth(3)).to_have_attribute("aria-selected", "true")
            assert _heard(page, "lsfm-select") == [
                {"index": 3, "line": pytest.approx(lines[3].tolist())}
            ]
            assert _asked(sent, "detect") == 0

    def test_the_detector_panel_detects_and_the_parts_follow(
        self, browser: Browser
    ) -> None:
        script = _session()
        with _parts_page(browser, script, _PANELS_PAGE) as (page, sent):
            # the panel detects where the session has no lines
            _wait_for(page, lambda: script.lines is not None)
            _lines_view(page, len(_lines_of(script)))
            expect(_panel(page, "detector", "detector")).to_have_value("LsdCC")

            _set(page.locator("lsfm-detector"), "param-edge_min_pixels", "40")

            _wait_for(
                page,
                lambda: (
                    {p.name: p.value for p in script.parameters()}["edge_min_pixels"]
                    == 40
                ),
            )
            _wait_for(page, lambda: script.lines is not None)
            _lines_view(page, len(_lines_of(script)))
            expect(_rows_of(page).first).to_be_visible()

            _panel(page, "detector", "detector").select_option("LsdEL")

            _wait_for(
                page, lambda: script.detector == "LsdEL" and script.lines is not None
            )
            _lines_view(page, len(_lines_of(script)))
            values = {p.name: p.value for p in script.parameters()}
            expect(_panel(page, "detector", "param-edge_min_pixels")).to_have_value(
                str(values["edge_min_pixels"])
            )
            assert _asked(sent, "detect") <= 3

    def test_a_script_changes_what_the_detector_panel_shows(
        self, browser: Browser
    ) -> None:
        script = _session()
        script.detect()
        with _parts_page(browser, script, _PANELS_PAGE) as (page, sent):
            expect(_panel(page, "detector", "detector")).to_have_value("LsdCC")

            script.set_detector("LsdEL")

            expect(_panel(page, "detector", "detector")).to_have_value("LsdEL")
            assert _asked(sent, "detect") == 0

    def test_a_refused_value_is_stated_and_taken_back(self, browser: Browser) -> None:
        script = _session()
        script.detect()
        with _parts_page(browser, script, _PANELS_PAGE) as (page, _):
            field = _panel(page, "detector", "param-edge_min_pixels")
            expect(field).to_have_value("10")

            _set(page.locator("lsfm-detector"), "param-edge_min_pixels", "-3")

            expect(_panel(page, "detector", "error")).not_to_be_empty()
            expect(field).to_have_value("10")

    def test_one_tool_alone_runs_on_the_selected_line_and_undoes(
        self, browser: Browser
    ) -> None:
        script = _session()
        lines = script.detect()
        layout = _PANELS_PAGE.replace(
            "<lsfm-tools ", '<lsfm-tools tools="Optimize position" '
        )
        with _parts_page(browser, script, layout) as (page, _):
            _lines_view(page, len(lines))
            tools = page.locator("lsfm-tools")
            expect(tools.locator('[data-testid="tool"]')).to_have_count(1)
            expect(tools.locator('[data-testid="tool"]')).to_have_attribute(
                "data-tool", "Optimize position"
            )
            expect(_panel(page, "tools", "undo")).to_be_disabled()

            _panel(page, "tools", "run").click()

            _wait_for(page, lambda: script.steps == ["Optimize position"])
            expect(_panel(page, "tools", "steps")).to_have_text("1 step(s)")

            _panel(page, "tools", "undo").click()

            _wait_for(page, lambda: script.steps == [])
            assert np.allclose(_lines_of(script), lines)

    def test_a_tool_that_is_not_there_is_reported(self, browser: Browser) -> None:
        script = _session()
        script.detect()
        layout = _PANELS_PAGE.replace("<lsfm-tools ", '<lsfm-tools tools="None such" ')
        with _parts_page(browser, script, layout) as (page, _):
            expect(_panel(page, "tools", "error")).to_have_text(
                "there is no tool None such"
            )

    def test_what_a_tool_shows_is_in_its_panel_and_on_the_lines(
        self, browser: Browser
    ) -> None:
        script = _session()
        script.add_tool(Report)
        lines = script.detect()
        layout = _PANELS_PAGE.replace("<lsfm-tools ", '<lsfm-tools tools="Report" ')
        with _parts_page(browser, script, layout) as (page, _):
            _lines_view(page, len(lines))
            drawn = page.locator('lsfm-lines [data-testid="tool-marks"]')

            _panel(page, "tools", "run").click()

            expect(_panel(page, "tools", "result")).to_have_count(4)
            expect(_panel(page, "tools", "result-table")).to_have_attribute(
                "data-rows", str(len(lines))
            )
            expect(drawn).to_have_attribute("data-marks", "1,1,1")

            script.move_line(0, shift=3.0)

            expect(_panel(page, "tools", "result")).to_have_count(0)
            expect(drawn).to_have_attribute("data-marks", "0,0,0")

    def test_a_following_tool_follows_the_selection_in_its_panel(
        self, browser: Browser
    ) -> None:
        script = _session()
        script.add_tool(Chosen)
        lines = script.detect()
        layout = _PANELS_PAGE.replace(
            "<lsfm-tools ", '<lsfm-tools tools="Chosen line" '
        )
        with _parts_page(browser, script, layout) as (page, _):
            _lines_view(page, len(lines))
            caption = page.locator("lsfm-tools figcaption")

            _panel(page, "table", "row").nth(2).click()
            _panel(page, "tools", "run").click()

            expect(caption).to_have_text("Line 2")

            _panel(page, "table", "row").nth(4).click()

            expect(caption).to_have_text("Line 4")
            expect(
                page.locator('lsfm-lines [data-testid="tool-marks"]')
            ).to_have_attribute("data-marks", "0,1,0")

            _panel(page, "tools", "stop").click()

            expect(caption).to_have_count(0)

    def test_the_evaluation_scores_and_colors_the_lines(self, browser: Browser) -> None:
        script = _session()
        lines = script.detect()
        rows = _truth_rows()
        with _parts_page(browser, script, _PANELS_PAGE) as (page, _):
            _lines_view(page, len(lines))
            canvas = page.locator('lsfm-lines [data-testid="canvas"]')

            _panel(page, "evaluation", "truth-file").set_input_files(
                {
                    "name": "truth.csv",
                    "mimeType": "text/csv",
                    "buffer": _truth_csv(rows),
                }
            )

            expect(canvas).to_have_attribute("data-truth", str(len(rows)))
            _panel(page, "evaluation", "evaluate").click()
            expected = script.evaluate()
            expect(_panel(page, "evaluation", "score-f1")).to_have_text(
                f"{expected.f1:.3f}"
            )
            expect(canvas).to_have_attribute("data-colors", "scores")

            _panel(page, "evaluation", "match").click()
            expect(canvas).to_have_attribute("data-colors", "matches")
            _panel(page, "evaluation", "truth-row").nth(1).click()
            expect(canvas).to_have_attribute("data-highlight", re.compile("^1:"))

            script.move_line(0, shift=3.0)

            expect(_panel(page, "evaluation", "scores")).to_be_hidden()

    def test_a_late_score_stays_with_the_session_the_panel_has_left(
        self, browser: Browser, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        script = _session()
        lines = script.detect()
        release = _hold(monkeypatch, "evaluate")
        layout = (
            _PANELS_PAGE + '<lsfm-session id="other" url="{address}"></lsfm-session>'
        )
        with _parts_page(browser, script, layout) as (page, sent):
            _lines_view(page, len(lines))
            _panel(page, "evaluation", "truth-file").set_input_files(
                {
                    "name": "truth.csv",
                    "mimeType": "text/csv",
                    "buffer": _truth_csv(_truth_rows()),
                }
            )
            _panel(page, "evaluation", "evaluate").click()
            _wait_for(page, lambda: _asked(sent, "evaluate") == 1)

            page.evaluate("""() => document.getElementById("other")
                    .append(document.querySelector("lsfm-evaluation"))""")
            release.set()

            # the panel is in its new place and both sessions have answered
            expect(_panel(page, "evaluation", "evaluate")).to_be_enabled()
            expect(page.locator("lsfm-evaluation")).to_have_attribute(
                "data-busy", "false"
            )
            expect(_panel(page, "evaluation", "scores")).to_be_hidden()
            canvas = page.locator('lsfm-lines [data-testid="canvas"]')
            assert canvas.get_attribute("data-colors") is None

    def test_a_long_table_keeps_its_height_and_its_rows_in_view(
        self, page: Page
    ) -> None:
        expect(_part(page, "status")).to_contain_text("Choose an image")

        page.evaluate("""() => {
                const view = document.createElement("lsfm-table");
                view.style.width = "500px";
                view.data = { lines: Array.from({ length: 6000 }, (_, at) => at) };
                document.body.replaceChildren(view);
            }""")

        expect(_rows_of(page).first).to_be_visible()
        assert _rows_of(page).count() < 30
        box = page.locator("lsfm-table").bounding_box()
        assert box is not None and box["height"] == 300

    def test_the_example_web_app_shows_its_session(self, browser: Browser) -> None:
        spec = importlib.util.spec_from_file_location("example_web_app", _EXAMPLE_APP)
        assert spec is not None and spec.loader is not None
        example = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(example)
        script = _session()
        lines = script.detect()

        with example.serve(script) as address:
            context = browser.new_context(viewport={"width": 1500, "height": 1000})
            page = context.new_page()
            page.set_default_timeout(15_000)
            errors: list[str] = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(address)

            _lines_view(page, len(lines))
            expect(_panel(page, "detector", "detector")).to_have_value("LsdCC")
            expect(page.locator('lsfm-tools [data-testid="tool"]')).to_have_attribute(
                "data-tool", "Optimize position"
            )
            _panel(page, "table", "row").nth(2).click()
            expect(
                page.locator('lsfm-surface [data-testid="surface"]')
            ).to_have_attribute("data-line", "2")
            context.close()
        assert errors == []

    def test_a_tool_widget_runs_a_step_on_its_session(self, page: Page) -> None:
        script = _session()
        lines = script.detect()
        widget = ToolPanel(script, tools=["Optimize position"])
        view = _Notebook(page, widget, more=("_part", "height", "data", "tools")).show()
        expect(view.locator('[data-testid="tool"]')).to_have_count(1)

        view.locator('[data-testid="run"]').click()

        _wait_for(page, lambda: script.steps == ["Optimize position"])
        expect(view.locator('[data-testid="steps"]')).to_have_text("1 step(s)")
        assert not np.allclose(_lines_of(script), lines)

    def test_a_tool_widget_shows_results_and_shares_marks(self, page: Page) -> None:
        script = _session()
        script.add_tool(Report)
        script.detect()
        widget = ToolPanel(script, tools=["Report"])
        view = _Notebook(page, widget, more=("_part", "height", "data", "tools")).show()

        view.locator('[data-testid="run"]').click()

        expect(view.locator('[data-testid="result"]')).to_have_count(4)
        _wait_for(page, lambda: "items" in widget.marks)

    def test_a_table_widget_selects_its_line(self, page: Page) -> None:
        script = _session()
        script.detect()
        widget = LineTable(script)
        view = _Notebook(page, widget, more=("_part", "height", "data")).show()

        view.locator('[data-testid="row"]').nth(3).click()

        _wait_for(page, lambda: widget.selected == 3)

    def test_an_evaluation_widget_shares_what_it_draws(self, page: Page) -> None:
        script = _session()
        script.detect()
        rows = _truth_rows()
        widget = EvaluationView(script)
        view = _Notebook(page, widget, more=("_part", "height", "data")).show()

        view.locator('[data-testid="truth-file"]').set_input_files(
            {
                "name": "truth.csv",
                "mimeType": "text/csv",
                "buffer": _truth_csv(rows),
            }
        )

        _wait_for(page, lambda: "truth" in widget.overlay)
        view.locator('[data-testid="evaluate"]').click()
        _wait_for(page, lambda: widget.overlay.get("coloredBy") == "scores")

    def test_numbers_are_listed_without_a_session(self, page: Page) -> None:
        sent = _sent_frames(page)
        expect(_part(page, "status")).to_contain_text("Choose an image")
        _settled(page)
        before = len(sent)

        page.evaluate("""() => {
                const view = document.createElement("lsfm-table");
                view.style.width = "500px";
                view.data = { lines: [1, 2, 11, 2, 0, 1, 5, 5, 5, 25, 1, 0] };
                document.body.replaceChildren(view);
            }""")

        expect(_rows_of(page)).to_have_count(2)
        expect(_rows_of(page).first.locator("span").nth(5)).to_have_text("10.0")
        assert len(sent) == before


def test_the_theme_follows_the_system_unless_the_page_chooses(
    browser: Browser, running: server.BackgroundServer
) -> None:
    context = browser.new_context(color_scheme="dark")
    opened = context.new_page()
    opened.goto(running.page_url)
    shown = opened.locator("#analyzer .app")
    expect(shown).to_have_css("background-color", "rgb(27, 31, 39)")
    opened.emulate_media(color_scheme="light")
    expect(shown).to_have_css("background-color", "rgb(255, 255, 255)")
    opened.emulate_media(color_scheme="dark")
    opened.locator("#analyzer").evaluate(
        "place => place.style.setProperty('--lsfm-color-scheme', 'light')"
    )
    expect(shown).to_have_css("background-color", "rgb(255, 255, 255)")
    context.close()
