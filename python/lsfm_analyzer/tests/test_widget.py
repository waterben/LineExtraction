"""Tests of the notebook widget, without a browser.

The messages of a view are handed to the widget the way a kernel hands them on,
and what it sends is collected from its comm.
"""

from __future__ import annotations

import base64
import gc
import io
import sys
from importlib.metadata import EntryPoint
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from numpy.typing import NDArray
from PIL import Image

from lsfm_analyzer import (
    AnalyzerError,
    Change,
    Session,
    Tool,
    ToolView,
    installed,
)
from lsfm_analyzer.widget import AnalyzerWidget


def _pixels(height: int = 240, width: int = 320) -> NDArray[np.uint8]:
    """A gray image with two rectangles, so that there are lines to find."""
    pixels = np.full((height, width), 40, dtype=np.uint8)
    pixels[height // 8 : height * 5 // 8, width // 8 : width // 2] = 200
    pixels[height // 4 : height // 2, width * 5 // 8 : width * 7 // 8] = 130
    return pixels


def _png(pixels: NDArray[np.uint8]) -> bytes:
    stream = io.BytesIO()
    Image.fromarray(pixels).save(stream, format="PNG")
    return stream.getvalue()


class Kernel:
    """What a view and the widget say to each other, as the comm carries it."""

    def __init__(self, widget: AnalyzerWidget) -> None:
        self.widget = widget
        self.sent: list[tuple[dict[str, Any], list[Any]]] = []
        widget.comm.send = self._sent

    def _sent(
        self, data: Any = None, metadata: Any = None, buffers: Any = None
    ) -> None:
        self.sent.append((data, list(buffers or [])))

    def custom(self, content: object, buffers: tuple[bytes, ...] = ()) -> None:
        """A view sends a message of its own."""
        self._deliver({"method": "custom", "content": content}, buffers)

    def set(self, name: str, value: object) -> None:
        """A view changes a synced attribute."""
        self._deliver(
            {"method": "update", "state": {name: value}, "buffer_paths": []}, ()
        )

    def _deliver(self, data: object, buffers: tuple[bytes, ...]) -> None:
        views = [memoryview(buffer) for buffer in buffers]
        self.widget._handle_msg({"content": {"data": data}, "buffers": views})

    def answers(self) -> list[tuple[dict[str, Any], list[Any]]]:
        """The custom messages the widget has sent, and their buffers."""
        return [
            (data["content"], buffers)
            for data, buffers in self.sent
            if data["method"] == "custom"
        ]

    def ask(
        self, header: dict[str, Any], buffers: tuple[bytes, ...] = ()
    ) -> tuple[dict[str, Any], list[Any]]:
        """Send a request and return its answer."""
        before = len(self.answers())
        self.custom(header, buffers)
        (answer,) = [a for a in self.answers()[before:] if "status" in a[0]]
        return answer


class TestRequests:
    def test_a_parameter_change_and_a_detection_are_seen_in_python(self) -> None:
        widget = AnalyzerWidget()
        kernel = Kernel(widget)
        assert widget.session.lines is None

        kernel.ask({"op": "load_image", "id": "a:1"}, (_png(_pixels()),))
        kernel.ask(
            {"op": "set_parameters", "values": {"edge_min_pixels": 30}, "id": "a:2"}
        )
        header, buffers = kernel.ask({"op": "detect", "id": "a:3"})

        assert (header["id"], header["status"]) == ("a:3", "ok")
        values = {p.name: p.value for p in widget.session.parameters()}
        assert values["edge_min_pixels"] == 30
        lines = widget.lines
        assert lines is not None and len(lines) == header["lines"] > 0
        assert np.frombuffer(buffers[0], dtype=np.float64).tolist() == (
            lines.ravel().tolist()
        )

    @pytest.mark.parametrize(
        "content",
        ["detect", None, 7, [], {}, {"op": "nonsense", "id": "a:1"}],
    )
    def test_a_malformed_message_is_answered_with_an_error(
        self, content: object
    ) -> None:
        kernel = Kernel(AnalyzerWidget())

        kernel.custom(content)

        ((header, buffers),) = kernel.answers()
        assert header["status"] == "error" and header["error"]
        assert buffers == []
        if isinstance(content, dict) and "id" in content:
            assert header["id"] == content["id"]

    def test_a_failure_outside_the_request_is_answered_too(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)

        def broken(*_: object) -> None:
            raise RuntimeError("it broke")

        monkeypatch.setattr(widget._requests, "handle", broken)
        header, _ = kernel.ask({"op": "layers", "id": "a:1"})

        assert (header["id"], header["status"]) == ("a:1", "error")
        assert "it broke" in header["error"]


def _part_of(
    data: bytes, part: int, parts: int, size: int, **header: object
) -> tuple[dict[str, Any], tuple[bytes, ...]]:
    """One part of a load_image upload of ``data``, cut into ``size`` bytes."""
    upload: dict[str, Any] = {"part": part, "parts": parts}
    if part == 0:
        upload["sizes"] = [len(data)]
        header = {"op": "load_image", **header}
    else:
        header = {}
    piece = data[part * size : (part + 1) * size]
    return {**header, "id": "a:1", "upload": upload}, (piece,)


class TestUploads:
    """An upload that arrives in parts."""

    def test_it_is_loaded_once_its_last_part_is_there(self) -> None:
        widget = AnalyzerWidget()
        kernel = Kernel(widget)
        data = _png(_pixels())
        size = len(data) // 3 + 1

        for part in range(3):
            assert kernel.answers() == []
            kernel.custom(*_part_of(data, part, 3, size))

        header = next(h for h, _ in kernel.answers() if "status" in h)
        assert (header["id"], header["status"]) == ("a:1", "ok")
        np.testing.assert_array_equal(widget.session.image, _pixels())

    @pytest.mark.parametrize(
        "messages, said",
        [
            ([(1, 3)], "without its first"),
            ([(0, 3), (2, 3)], "out of order"),
            ([(0, 3), (1, 4)], "out of order"),
        ],
        ids=["no first part", "a part missing", "another count"],
    )
    def test_parts_that_do_not_fit_are_refused(
        self, messages: list[tuple[int, int]], said: str
    ) -> None:
        widget = AnalyzerWidget()
        kernel = Kernel(widget)
        data = _png(_pixels())

        for part, parts in messages:
            kernel.custom(*_part_of(data, part, parts, len(data) // 3 + 1))

        header, _ = kernel.answers()[-1]
        assert (header["id"], header["status"]) == ("a:1", "error")
        assert said in header["error"]
        with pytest.raises(AnalyzerError):
            widget.session.image  # noqa: B018

    @pytest.mark.parametrize(
        "upload, said",
        [
            ({"part": 0, "parts": 0, "sizes": [1]}, "parts"),
            ({"part": 0, "parts": 1000, "sizes": [1]}, "parts"),
            ({"part": 0, "parts": 1, "sizes": [-1]}, "size"),
            ({"part": 0, "parts": 1, "sizes": "1"}, "size"),
            ({"part": 0, "parts": 20, "sizes": [2**30]}, "128 MiB"),
            ({"part": 0, "parts": 1, "sizes": [2]}, "smaller"),
            ({"part": 0, "parts": 2, "sizes": [0]}, "larger"),
        ],
    )
    def test_an_impossible_upload_is_refused(
        self, upload: dict[str, Any], said: str
    ) -> None:
        kernel = Kernel(AnalyzerWidget())

        header, _ = kernel.ask(
            {"op": "load_image", "id": "a:1", "upload": upload}, (b"x",)
        )

        assert header["status"] == "error"
        assert said in header["error"]

    def test_a_new_upload_of_a_view_replaces_its_unfinished_one(self) -> None:
        widget = AnalyzerWidget()
        kernel = Kernel(widget)
        data = _png(_pixels())
        half = len(data) // 2 + 1
        kernel.custom(*_part_of(data, 0, 2, half))

        for part in range(2):
            kernel.custom(*_part_of(data, part, 2, half))

        header = next(h for h, _ in kernel.answers() if "status" in h)
        assert header["status"] == "ok"

    def test_uploads_that_never_end_are_dropped(self) -> None:
        widget = AnalyzerWidget()
        kernel = Kernel(widget)

        for view in range(10):
            upload = {"part": 0, "parts": 2, "sizes": [2]}
            kernel.custom(
                {"op": "load_image", "id": f"{view}:1", "upload": upload}, (b"x",)
            )

        assert len(widget._uploads._pending) == 4


class TestViews:
    def test_they_are_told_of_what_changes_the_session(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)

        def told(header: dict[str, Any], *buffers: bytes) -> list[object]:
            before = len(kernel.answers())
            kernel.ask(header, buffers)
            return [
                a["changed"] for a, _ in kernel.answers()[before:] if "changed" in a
            ]

        # what reads, and a detection that finds the same lines, change nothing
        assert told({"op": "lines", "id": "a:1"}) == []
        assert told({"op": "detect", "id": "a:2"}) == []
        refused = {"op": "set_parameters", "values": {"nothing": 1}, "id": "a:3"}
        assert told(refused) == []
        values = {"edge_min_pixels": 150}
        changes = {"op": "set_parameters", "values": values, "id": "a:4"}
        assert told(changes) == ["a:4"]
        assert told({"op": "detect", "id": "a:5"}) == ["a:5"]
        blur = {"op": "set_preprocessing", "blur": 2, "id": "a:6"}
        assert told(blur) == ["a:6"]
        image = _png(_pixels())
        assert told({"op": "load_image", "id": "a:7"}, image) == ["a:7"]
        other = {"op": "set_detector", "detector": "LsdEL", "id": "a:8"}
        assert told(other) == ["a:8"]
        # without lines too, so that other views read the parameters anew
        assert told({"op": "apply_profile", "detail": 90, "id": "a:9"}) == ["a:9"]

    def test_they_are_told_of_ground_truth_and_keep_their_selection(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        kernel.set("selected", 3)

        def told(header: dict[str, Any], *buffers: bytes) -> list[object]:
            before = len(kernel.answers())
            kernel.custom(header, buffers)
            return [a for a, _ in kernel.answers()[before:] if "changed" in a]

        # the other views keep their selection: the lines are the same
        load = {"op": "load_ground_truth", "id": "a:1"}
        assert told(load, b"a,0,0,9,0\nb,0,5,9,5\n") == [
            {"changed": "a:1", "edited": True}
        ]
        choose = {"op": "select_ground_truth", "name": "b", "id": "a:2"}
        assert told(choose) == [{"changed": "a:2", "edited": True}]
        assert widget.session.ground_truth_image == "b"
        # what reads, and what is refused, change nothing
        assert told({"op": "ground_truth", "id": "a:3"}) == []
        assert told({"op": "evaluate", "id": "a:4"}) == []
        assert told({"op": "match_ground_truth", "id": "a:5"}) == []
        assert told({"op": "compare_to_truth", "truth": 0, "line": 0}) == []
        assert told({"op": "load_ground_truth", "id": "a:6"}, b"nonsense") == []
        clear = {"op": "clear_ground_truth", "id": "a:7"}
        assert told(clear) == [{"changed": "a:7", "edited": True}]
        assert widget.session.ground_truth is None
        assert widget.selected == 3


class TestSelected:
    def test_a_selection_of_a_view_is_seen_in_python(self) -> None:
        widget = AnalyzerWidget(_pixels())
        assert widget.selected == -1

        Kernel(widget).set("selected", 3)

        assert widget.selected == 3

    def test_it_lasts_as_long_as_the_lines(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        kernel.set("selected", 3)

        kernel.ask({"op": "detect", "id": "a:1"})
        assert widget.selected == 3

        kernel.ask(
            {"op": "set_parameters", "values": {"edge_min_pixels": 150}, "id": "a:2"}
        )
        assert widget.selected == -1

    @pytest.mark.parametrize(
        "edit",
        [
            {"op": "move_line", "line": 3, "shift": 2.0},
            {"op": "set_line", "line": 3, "endpoints": [5.0, 5.0, 60.0, 9.0]},
            {"op": "undo"},
            {"op": "run_tool", "name": "Flip direction"},
        ],
        ids=["move", "set", "undo", "tool"],
    )
    def test_it_stays_through_an_edit_of_a_view(self, edit: dict[str, Any]) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        widget.session.move_line(3, shift=-1.0)
        before = widget.lines
        assert before is not None
        kernel.set("selected", 3)

        header, _ = kernel.ask({**edit, "id": "a:1"})

        assert header["status"] == "ok"
        assert widget.selected == 3
        assert widget.lines is not None
        assert not np.array_equal(widget.lines[3], before[3])
        # the other views are told, and that they may keep their selection
        assert kernel.answers()[-1][0] == {"changed": "a:1", "edited": True}

    def test_it_stays_through_repeated_steps(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        widget.session.run_tool("Flip direction")
        widget.session.detect()
        before = widget.lines
        assert before is not None
        kernel.set("selected", 3)

        header, _ = kernel.ask({"op": "repeat_steps", "id": "a:1"})

        assert header["status"] == "ok"
        assert widget.selected == 3
        assert widget.lines is not None
        assert not np.array_equal(widget.lines[3], before[3])
        assert kernel.answers()[-1][0] == {"changed": "a:1", "edited": True}

    def test_views_are_told_of_steps_that_change_no_line(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        widget.session.run_tool("Flip direction")
        widget.session.run_tool("Flip direction")
        widget.session.detect()

        class Nothing(Tool):
            name = "Flip direction"

            def run(self, view: ToolView) -> None:
                return None

        # a tool in the place of the built-in ones, so that no line changes
        widget.session._tools["Flip direction"] = Nothing()
        kernel.set("selected", 3)

        for number, op in enumerate(["repeat_steps", "undo"]):
            kernel.ask({"op": op, "id": f"a:{number}"})

            assert widget.selected == 3
            told = {"changed": f"a:{number}", "edited": True}
            assert kernel.answers()[-1][0] == told

    def test_views_are_told_of_steps_a_detection_drops(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        widget.session.run_tool("Flip direction")
        widget.session.run_tool("Flip direction")
        lines = widget.lines
        kernel.set("selected", 3)

        kernel.ask({"op": "detect", "id": "a:1"})

        np.testing.assert_array_equal(widget.lines, lines)
        assert widget.selected == 3
        assert kernel.answers()[-1][0] == {"changed": "a:1", "edited": True}
        # a second one drops nothing
        told = len(kernel.answers())
        kernel.ask({"op": "detect", "id": "a:2"})
        assert len(kernel.answers()) == told + 1

    def test_views_are_told_of_what_there_is_to_repeat(self) -> None:
        class Fails(Tool):
            name = "Flip direction"

            def run(self, view: ToolView) -> None:
                raise RuntimeError("out of order")

        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        widget.session.run_tool("Flip direction")
        widget.session.run_tool("Flip direction")
        widget.session.detect()
        widget.session._tools["Flip direction"] = Fails()
        kernel.set("selected", 3)

        # no step and no line changes, only what is offered
        for number, op in enumerate(["repeat_steps", "detect"]):
            kernel.ask({"op": op, "id": f"a:{number}"})

            assert widget.selected == 3
            told = {"changed": f"a:{number}", "edited": True}
            assert kernel.answers()[-1][0] == told

    def test_a_detection_after_an_edit_drops_it(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        kernel.set("selected", 3)
        kernel.ask({"op": "move_line", "line": 3, "shift": 2.0, "id": "a:1"})

        kernel.ask({"op": "detect", "id": "a:2"})

        assert widget.selected == -1

    def test_an_undo_that_changes_the_count_drops_it(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        lines = widget.lines
        assert lines is not None
        widget.session._commit(lines[:4], "Keep four", None)
        kernel.set("selected", 3)

        kernel.ask({"op": "undo", "id": "a:1"})

        assert widget.selected == -1

    def test_refresh_tells_the_views_to_reload(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        kernel.set("selected", 3)
        widget.session.set_parameters({"edge_min_pixels": 150})

        widget.refresh()

        assert widget.selected == -1
        told = [header for header, _ in kernel.answers()]
        assert told == [{"changed": None}, {"refresh": True}]


class TestFollowing:
    """The views hear of what Python changes, without a refresh."""

    def test_a_change_from_python_is_told(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        kernel.set("selected", 3)

        widget.session.move_line(3, shift=2.0)

        assert widget.selected == 3
        assert [header for header, _ in kernel.answers()] == [
            {"changed": None, "edited": True}
        ]

    def test_other_lines_from_python_drop_the_selection(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        kernel.set("selected", 3)

        widget.session.load_image(_pixels(200, 260))

        assert widget.selected == -1
        assert [header for header, _ in kernel.answers()] == [{"changed": None}]

    def test_what_changes_nothing_is_not_told(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)

        widget.session.detect()
        widget.session.set_detector(widget.session.detector)

        assert kernel.answers() == []

    def test_every_widget_on_one_session_hears_of_a_view(self) -> None:
        widget = AnalyzerWidget(_pixels())
        other = AnalyzerWidget(session=widget.session)
        kernel, second = Kernel(widget), Kernel(other)

        kernel.ask({"op": "move_line", "line": 0, "shift": 2.0, "id": "a:1"})

        assert kernel.answers()[-1][0] == {"changed": "a:1", "edited": True}
        assert [header for header, _ in second.answers()] == [
            {"changed": None, "edited": True}
        ]

    def test_the_asking_view_hears_what_a_listener_changes(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)

        def react(change: Change) -> None:
            if not change.from_listener:
                widget.session.move_line(1, shift=1.0)

        widget.session.subscribe(react)
        kernel.ask({"op": "move_line", "line": 0, "shift": 2.0, "id": "a:1"})

        notices = [header for header, _ in kernel.answers()][1:]
        assert [notice["changed"] for notice in notices] == ["a:1", None]

    def test_a_refused_widget_is_collected_quietly(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        ignored: list[object] = []
        monkeypatch.setattr(sys, "unraisablehook", ignored.append)

        with pytest.raises(AnalyzerError):
            AnalyzerWidget(detector="nope")
        gc.collect()

        assert ignored == []

    def test_a_closed_widget_hears_nothing(self) -> None:
        widget = AnalyzerWidget(_pixels())
        kernel = Kernel(widget)
        widget.close()

        widget.session.load_image(_pixels(200, 260))

        assert kernel.answers() == []


class TestConstructed:
    def test_an_image_is_loaded_and_detected(self, tmp_path: Path) -> None:
        path = tmp_path / "image.png"
        path.write_bytes(_png(_pixels()))
        session = Session()
        session.load_image(_pixels())
        expected = session.detect()

        for image in (str(path), path, _png(_pixels()), _pixels()):
            widget = AnalyzerWidget(image)
            np.testing.assert_array_equal(widget.lines, expected)

    def test_a_detector_is_chosen(self) -> None:
        widget = AnalyzerWidget(_pixels(), detector="LsdHoughP")

        assert widget.session.detector == "LsdHoughP"
        assert widget.lines is not None

    def test_a_session_is_taken_as_it_is(self) -> None:
        session = Session("LsdEL")
        session.load_image(_pixels())
        session.set_parameters({"edge_min_pixels": 30})

        widget = AnalyzerWidget(session=session)

        assert widget.session is session
        assert widget.lines is None

    def test_a_session_and_a_detector_are_not_taken_together(self) -> None:
        with pytest.raises(ValueError, match="not both"):
            AnalyzerWidget(session=Session(), detector="LsdEL")

    def test_a_failed_detection_is_left_for_the_view_to_say(self) -> None:
        session = Session("LsdHoughP")
        # an angle resolution too fine for the image makes the detector fail
        session.set_parameters({"hough_theta": 1e-7})

        widget = AnalyzerWidget(np.zeros((240, 240), dtype=np.uint8), session=session)

        assert widget.lines is None

    def test_a_faulty_image_is_refused(self) -> None:
        with pytest.raises(AnalyzerError):
            AnalyzerWidget(b"no image")


def _picture(widget: AnalyzerWidget) -> NDArray[np.int16] | None:
    """The still picture among the widget's displayed outputs, as RGB."""
    bundle = widget._repr_mimebundle_()
    assert bundle is not None
    data, _ = bundle
    assert data["application/vnd.jupyter.widget-view+json"]["model_id"]
    assert data["text/plain"]
    if "image/png" not in data:
        return None
    stream = io.BytesIO(base64.b64decode(data["image/png"]))
    with Image.open(stream) as image:
        return np.asarray(image.convert("RGB"), dtype=np.int16)


def _line_pixels(shown: NDArray[np.int16]) -> int:
    """Count the pixels in the color of a line."""
    red, green, blue = shown[..., 0], shown[..., 1], shown[..., 2]
    return int(((red > 200) & (green > 120) & (green < 220) & (blue < 90)).sum())


class TestPicture:
    def test_the_output_holds_a_picture_of_the_image_and_its_lines(self) -> None:
        widget = AnalyzerWidget(_pixels())

        shown = _picture(widget)

        assert shown is not None and shown.shape == (240, 320, 3)
        assert _line_pixels(shown) > 100
        # the image is behind the lines: the gray of its larger rectangle
        assert int((shown == 200).all(axis=-1).sum()) > 1000

    def test_without_lines_it_shows_the_image_alone(self) -> None:
        widget = AnalyzerWidget(_pixels())
        widget.session.set_parameters({"edge_min_pixels": 150})

        shown = _picture(widget)

        assert shown is not None and _line_pixels(shown) == 0

    def test_without_an_image_there_is_none(self) -> None:
        assert _picture(AnalyzerWidget()) is None

    def test_a_large_image_is_scaled_down(self) -> None:
        widget = AnalyzerWidget(_pixels(1200, 3000))

        shown = _picture(widget)

        assert shown is not None and shown.shape == (410, 1024, 3)
        assert _line_pixels(shown) > 100


class _Installed(Tool):
    """A tool an installed package declares."""

    name = "Installed"

    def run(self, view: ToolView) -> None:
        return None


class TestInstalledTools:
    @pytest.mark.parametrize("given", [None, Session])
    def test_a_widget_adds_them_to_the_session_it_shows(
        self, monkeypatch: pytest.MonkeyPatch, given: type[Session] | None
    ) -> None:
        entry = EntryPoint("one", f"{__name__}:_Installed", installed.TOOL_GROUP)
        monkeypatch.setattr(installed, "entry_points", lambda *, group: [entry])

        widget = AnalyzerWidget(session=None if given is None else given())

        assert widget.session.tools()[-1].name == "Installed"


class TestScript:
    def test_the_front_end_is_the_compiled_file(self) -> None:
        script = Path(__file__).parents[1] / "static" / "viewer.js"

        assert str(AnalyzerWidget()._esm) == script.read_text(encoding="utf-8")


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
