"""Tests of the requests an analyzer session answers."""

from __future__ import annotations

import io
import json
import sys
import threading
import time
from collections.abc import Callable
from typing import Any

import numpy as np
import pytest
from numpy.typing import NDArray
from PIL import Image

import le_algorithm
import le_lsd
from lsfm_analyzer import (
    DETECTORS,
    PRESETS,
    Lines,
    Number,
    Pair,
    RequestHandler,
    Session,
    Tool,
    ToolView,
)


def square_image() -> NDArray[np.uint8]:
    """Draw a bright square on black.

    :return: A gray image of 120 rows and 160 columns.
    """
    image = np.zeros((120, 160), dtype=np.uint8)
    image[30:90, 40:120] = 200
    return image


def png(image: NDArray[np.uint8]) -> bytes:
    buffer = io.BytesIO()
    Image.fromarray(image).save(buffer, format="PNG")
    return buffer.getvalue()


class Keep(Tool):
    """Keep the first lines."""

    name = "Keep"
    count = Number(2.0, "How many.", minimum=0.0)

    def run(self, view: ToolView) -> Lines:
        return Lines(view.lines[: int(self.count)])


def answer(
    handler: RequestHandler, header: object, buffers: object = ()
) -> tuple[dict[str, Any], list[memoryview]]:
    """Handle a request and check what holds for every answer.

    :param handler: The handler to ask.
    :param header: The request's header.
    :param buffers: The request's buffers.
    :return: The answer.
    """
    reply, data = handler.handle(header, buffers)
    # strict JSON has no NaN and no infinity
    json.dumps(reply, allow_nan=False)
    assert reply["status"] in ("ok", "error", "superseded")
    assert len(reply["arrays"]) == len(data)
    for described, buffer in zip(reply["arrays"], data):
        assert buffer.format == "B"
        assert buffer.ndim == 1
        size = np.dtype(described["dtype"]).itemsize
        assert buffer.nbytes == size * int(np.prod(described["shape"]))
    return reply, data


def ask(
    handler: RequestHandler, header: dict[str, Any], buffers: object = ()
) -> tuple[dict[str, Any], dict[str, NDArray[Any]]]:
    """Handle a request that is expected to succeed.

    :param handler: The handler to ask.
    :param header: The request's header.
    :param buffers: The request's buffers.
    :return: The answer's header and its arrays by name.
    """
    reply, data = answer(handler, header, buffers)
    assert reply["status"] == "ok", reply
    arrays = {
        described["name"]: np.frombuffer(
            buffer, dtype=np.dtype(described["dtype"]).newbyteorder("<")
        ).reshape(described["shape"])
        for described, buffer in zip(reply["arrays"], data)
    }
    return reply, arrays


def loaded(detector: str = "LsdCC") -> tuple[RequestHandler, Session]:
    """Make a handler whose session holds the square.

    :param detector: The session's detector.
    :return: The handler and its session.
    """
    session = Session(detector)
    session.load_image(square_image())
    return RequestHandler(session), session


class TestRequests:
    """Every session operation is reachable as a request with buffers."""

    def test_a_detection_over_the_interface(self) -> None:
        handler = RequestHandler(Session())
        ask(handler, {"op": "load_image"}, [png(square_image())])
        reply, arrays = ask(handler, {"op": "detect"})
        expected = Session()
        expected.load_image(square_image())
        lines = expected.detect()
        assert reply["lines"] == len(lines) >= 4
        assert reply["arrays"] == [
            {"name": "lines", "dtype": "float64", "shape": [len(lines), 6]}
        ]
        np.testing.assert_array_equal(arrays["lines"], lines)

    def test_a_detection_brings_layers_along(self) -> None:
        handler, session = loaded()
        reply, arrays = ask(handler, {"op": "detect", "layers": ["mag", "gx"]})
        assert [a["name"] for a in reply["arrays"]] == ["lines", "mag", "gx"]
        for described in reply["arrays"][1:]:
            shown = session.layer_image(described["name"])
            assert described["lowest"] == shown.lowest
            assert described["highest"] == shown.highest
            np.testing.assert_array_equal(arrays[described["name"]], shown.pixels)

    def test_a_detection_without_lines_has_an_empty_array(self) -> None:
        handler = RequestHandler(Session())
        ask(handler, {"op": "load_image"}, [png(np.zeros((32, 32), np.uint8))])
        reply, arrays = ask(handler, {"op": "detect"})
        assert reply["lines"] == 0
        assert arrays["lines"].shape == (0, 6)

    def test_a_raw_gray_array_is_loaded(self) -> None:
        handler = RequestHandler(Session())
        image = square_image()
        ask(
            handler,
            {"op": "load_image", "array": {"dtype": "uint8", "shape": [120, 160]}},
            [memoryview(image)],
        )
        _, arrays = ask(handler, {"op": "image"})
        np.testing.assert_array_equal(arrays["image"], image)

    def test_a_raw_color_array_is_read_as_rgb(self) -> None:
        handler = RequestHandler(Session())
        image = np.zeros((4, 5, 3), dtype=np.uint8)
        image[..., 0] = 255
        ask(
            handler,
            {"op": "load_image", "array": {"dtype": "uint8", "shape": [4, 5, 3]}},
            [image.tobytes()],
        )
        _, arrays = ask(handler, {"op": "image"})
        red = Image.new("RGB", (1, 1), (255, 0, 0)).convert("L").getpixel((0, 0))
        assert (arrays["image"] == red).all()

    def test_preprocessing_is_read_and_set(self) -> None:
        handler, session = loaded()
        reply, _ = ask(handler, {"op": "set_preprocessing", "blur": 1.5})
        assert reply["preprocessing"] == {
            "scale": 1.0,
            "noise": 0.0,
            "blur": 1.5,
            "interpolation": "linear",
        }
        reply, _ = ask(handler, {"op": "set_preprocessing", "interpolation": "lanczos"})
        assert reply["preprocessing"]["interpolation"] == "lanczos"
        reply, _ = ask(handler, {"op": "preprocessing"})
        assert reply["preprocessing"]["blur"] == 1.5
        _, arrays = ask(handler, {"op": "prepared_image"})
        np.testing.assert_array_equal(arrays["prepared_image"], session.prepared_image)

    def test_the_colors_of_an_image_are_read(self) -> None:
        handler, session = loaded()
        reply, _ = ask(handler, {"op": "prepared_image"})
        assert reply["colored"] is False
        reply, _ = answer(handler, {"op": "color_image"})
        assert reply["status"] == "error"
        assert "has no colors" in reply["error"]
        colors = np.zeros((4, 5, 3), dtype=np.uint8)
        colors[..., 0] = 255
        description = {"dtype": "uint8", "shape": [4, 5, 3]}
        ask(handler, {"op": "load_image", "array": description}, [colors.tobytes()])
        reply, _ = ask(handler, {"op": "prepared_image"})
        assert reply["colored"] is True
        _, arrays = ask(handler, {"op": "color_image"})
        np.testing.assert_array_equal(arrays["color_image"], colors)

    def test_an_example_is_listed_and_loaded(self) -> None:
        handler = RequestHandler(Session())
        reply, _ = ask(handler, {"op": "examples"})
        assert {"name": "easy", "truth": True} in reply["examples"]
        assert {"name": "windmill", "truth": False} in reply["examples"]
        ask(handler, {"op": "load_example", "name": "easy"})
        reply, _ = ask(handler, {"op": "ground_truth"})
        assert reply["truth_count"] == 6
        reply, _ = answer(handler, {"op": "load_example", "name": "../windmill.jpg"})
        assert reply["status"] == "error"
        assert "no example" in reply["error"]

    def test_the_parameters_are_reset(self) -> None:
        handler, session = loaded()
        fresh, _ = ask(handler, {"op": "parameters"})
        ask(handler, {"op": "set_parameters", "values": {"edge_min_pixels": 30}})
        reply, _ = ask(handler, {"op": "reset_parameters"})
        assert reply["parameters"] == fresh["parameters"]

    def test_the_detector_is_read_and_chosen(self) -> None:
        handler, session = loaded()
        reply, _ = ask(handler, {"op": "detector"})
        assert reply["detector"] == "LsdCC"
        assert reply["detectors"] == list(DETECTORS)
        assert reply["presets"] == list(PRESETS)
        assert reply["profile"] is True
        assert reply["color"] is False
        reply, _ = ask(handler, {"op": "set_detector", "detector": "LsdEL"})
        assert reply["detector"] == session.detector == "LsdEL"
        assert (reply["presets"], reply["profile"]) == (list(PRESETS), True)
        reply, _ = ask(handler, {"op": "set_detector", "detector": "LsdHough"})
        assert (reply["presets"], reply["profile"]) == ([], False)
        reply, _ = ask(handler, {"op": "detector"})
        assert (reply["presets"], reply["profile"]) == ([], False)
        reply, _ = ask(handler, {"op": "set_detector", "detector": "LsdEL RCMG"})
        assert reply["color"] is True

    def test_a_color_image_is_detected_on_in_color(self) -> None:
        handler = RequestHandler(Session("LsdEL RCMG"))
        colors = np.dstack([square_image()] * 3)
        description = {"dtype": "uint8", "shape": list(colors.shape)}
        ask(handler, {"op": "load_image", "array": description}, [colors.tobytes()])
        reply, _ = ask(handler, {"op": "detect"})
        assert reply["lines"] >= 4
        ask(handler, {"op": "load_image"}, [png(square_image())])
        reply, _ = answer(handler, {"op": "detect"})
        assert reply["status"] == "error"
        assert "needs a color image" in reply["error"]

    def test_an_added_detector_is_listed_and_chosen(self) -> None:
        handler, session = loaded()
        session.add_detector("Mine", le_lsd.LsdCC_f64)
        reply, _ = ask(handler, {"op": "detector"})
        assert reply["detectors"] == [*DETECTORS, "Mine"]
        ask(handler, {"op": "set_detector", "detector": "Mine"})
        reply, _ = ask(handler, {"op": "detect"})
        assert reply["lines"] >= 4

    def test_no_request_adds_a_detector(self) -> None:
        handler, _ = loaded()
        reply, _ = answer(handler, {"op": "add_detector", "name": "Mine"})
        assert (reply["status"], "unknown op" in reply["error"]) == ("error", True)

    def test_a_profile_is_suggested_and_applied(self) -> None:
        handler, session = loaded()
        reply, arrays = ask(handler, {"op": "suggest_profile"})
        suggested = session.suggest_profile()
        for name, value in vars(suggested).items():
            assert reply[name] == value
        assert not arrays
        reply, _ = ask(handler, {"op": "apply_profile", "detail": 90, "precision": 0})
        expected = Session()
        expected.apply_profile(detail=90, precision=0)
        values = {p["name"]: p["value"] for p in reply["parameters"]}
        assert values == {p.name: p.value for p in expected.parameters()}

    @pytest.mark.parametrize(
        ("header", "message"),
        [
            ({"op": "apply_profile", "detail": None}, "detail"),
            ({"op": "apply_profile", "noise_factor": 3}, "noise_factor"),
            ({"op": "apply_profile", "details": 3}, "no field 'details'"),
            ({"op": "suggest_profile"}, "no image"),
        ],
    )
    def test_a_faulty_profile_request_is_answered(
        self, header: dict[str, Any], message: str
    ) -> None:
        handler = RequestHandler(Session())
        reply, _ = answer(handler, header)
        assert reply["status"] == "error"
        assert message in reply["error"]

    def test_parameters_are_listed_and_set(self) -> None:
        handler, session = loaded()
        reply, _ = ask(handler, {"op": "parameters"})
        assert [p["name"] for p in reply["parameters"]] == [
            p.name for p in session.parameters()
        ]
        assert set(reply["parameters"][0]) == {"name", "type", "value", "description"}
        reply, _ = ask(
            handler, {"op": "set_parameters", "values": {"edge_min_pixels": 17}}
        )
        values = {p["name"]: p["value"] for p in reply["parameters"]}
        assert values["edge_min_pixels"] == 17

    def test_a_preset_is_applied(self) -> None:
        handler, _ = loaded()
        other = Session()
        other.apply_preset("fast")
        reply, _ = ask(handler, {"op": "apply_preset", "preset": "fast"})
        assert [p["value"] for p in reply["parameters"]] == [
            p.value for p in other.parameters()
        ]

    def test_lines_are_asked_again(self) -> None:
        handler, _ = loaded()
        reply, arrays = ask(handler, {"op": "lines"})
        assert reply["lines"] is None
        assert reply["steps"] == []
        assert not arrays
        _, detected = ask(handler, {"op": "detect"})
        reply, arrays = ask(handler, {"op": "lines"})
        assert reply["lines"] == len(detected["lines"])
        np.testing.assert_array_equal(arrays["lines"], detected["lines"])

    def test_layers_are_listed_shown_and_read(self) -> None:
        handler, session = loaded()
        reply, _ = ask(handler, {"op": "layers"})
        assert [entry["name"] for entry in reply["layers"]] == [
            layer.name for layer in session.layers()
        ]
        ask(handler, {"op": "detect"})
        reply, arrays = ask(handler, {"op": "layer_image", "layer": "mag"})
        np.testing.assert_array_equal(arrays["mag"], session.layer_image("mag").pixels)
        reply, _ = ask(handler, {"op": "layer_value", "layer": "mag", "x": 40, "y": 60})
        assert reply["value"] == session.layer_value("mag", 40, 60)
        assert reply["value"] > 0

    @pytest.mark.parametrize(
        ("value", "written"),
        [(np.nan, "NaN"), (np.inf, "Infinity"), (-np.inf, "-Infinity")],
    )
    def test_a_value_json_cannot_write_is_a_text(
        self, value: float, written: str, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        handler, session = loaded()
        monkeypatch.setattr(session, "layer_value", lambda *_: float(value))
        reply, _ = ask(handler, {"op": "layer_value", "layer": "mag", "x": 0, "y": 0})
        assert reply["value"] == written

    def test_a_profile_is_sampled(self) -> None:
        handler, session = loaded()
        ask(handler, {"op": "detect"})
        offsets = [-3, 0, 3.5, 1000]
        for layer in (None, "mag"):
            header = {"op": "profile", "line": 0, "offsets": offsets}
            if layer is not None:
                header["layer"] = layer
            _, arrays = ask(handler, header)
            mean, deviation = session.profile(0, offsets, layer=layer)
            np.testing.assert_array_equal(arrays["mean"], mean)
            np.testing.assert_array_equal(arrays["deviation"], deviation)
        # the far offset leaves the image, which only a buffer can say
        assert np.isnan(arrays["mean"][-1])

    def test_a_surface_is_answered(self) -> None:
        handler, session = loaded()
        ask(handler, {"op": "detect"})
        values: dict[str, Any] = {
            "shift": 2,
            "rotation": 3.0,
            "samples": 11,
            "interpolation": "bicubic",
            "move": {"shift": 1.0},
        }
        reply, arrays = ask(handler, {"op": "surface", "line": 1, **values})
        expected = session.quality_surface(1, **values)
        assert arrays["values"].dtype == np.float64
        assert arrays["values"].shape == (11, 11)
        np.testing.assert_array_equal(arrays["values"], expected.values)
        for name in ("value", "best_shift", "best_rotation", "best_value"):
            assert reply[name] == getattr(expected, name)
        _, arrays = ask(handler, {"op": "surface", "line": 0})
        np.testing.assert_array_equal(
            arrays["values"], session.quality_surface(0).values
        )
        assert arrays["values"].shape == (41, 41)
        values = {"samples": 5, "layer": "mag", "points": 9, "fast": True}
        _, arrays = ask(handler, {"op": "surface", "line": 0, **values})
        np.testing.assert_array_equal(
            arrays["values"], session.quality_surface(0, **values).values
        )

    def test_arrows_are_answered(self) -> None:
        handler, session = loaded()
        _, arrays = ask(handler, {"op": "arrows"})
        assert arrays["arrows"].dtype == np.float32
        np.testing.assert_array_equal(arrays["arrows"], session.gradient_arrows())
        header = {"op": "arrows", "cell": 4, "threshold": 0.5, "scaled": False}
        _, arrays = ask(handler, header)
        expected = session.gradient_arrows(cell=4, threshold=0.5, scaled=False)
        np.testing.assert_array_equal(arrays["arrows"], expected)
        _, arrays = ask(handler, {"op": "arrows", "threshold": 1e9})
        assert arrays["arrows"].shape == (0, 4)

    def test_phase_arrows_are_answered(self) -> None:
        handler, session = loaded()
        ask(handler, {"op": "set_detector", "detector": "LsdEL QFSt Odd"})
        ask(handler, {"op": "detect"})
        _, arrays = ask(handler, {"op": "arrows", "source": "phase", "cell": 4})
        np.testing.assert_array_equal(arrays["arrows"], session.phase_arrows(cell=4))
        header = {"op": "arrows", "source": "phase_direction", "cell": 4}
        _, arrays = ask(handler, header)
        expected = session.phase_arrows(cell=4, direction=True)
        np.testing.assert_array_equal(arrays["arrows"], expected)
        _, arrays = ask(handler, {"op": "arrows", "source": "gradient"})
        np.testing.assert_array_equal(arrays["arrows"], session.gradient_arrows())

    def test_an_unknown_source_of_arrows_is_refused(self) -> None:
        handler, _ = loaded()
        reply, _ = handler.handle({"op": "arrows", "source": "energy"})
        assert reply["status"] == "error" and "source is one of" in reply["error"]

    def test_the_points_of_a_line_are_answered(self) -> None:
        handler, session = loaded()
        ask(handler, {"op": "detect"})
        header = {
            "op": "line_samples",
            "line": 0,
            "positions": [0, 2.5, 1000],
            "offsets": [-3, 3],
        }
        _, arrays = ask(handler, header)
        assert arrays["values"].dtype == np.float64
        expected = session.line_samples(0, [0, 2.5, 1000], [-3, 3])
        np.testing.assert_array_equal(arrays["values"], expected)
        assert np.isnan(arrays["values"][:, -1]).all()
        values: dict[str, Any] = {
            "layer": "mag",
            "interpolation": "nearest",
            "move": {"shift": 1.0},
        }
        _, arrays = ask(handler, {**header, **values})
        expected = session.line_samples(0, [0, 2.5, 1000], [-3, 3], **values)
        np.testing.assert_array_equal(arrays["values"], expected)

    def test_a_profile_takes_a_sampling(self) -> None:
        handler, session = loaded()
        ask(handler, {"op": "detect"})
        values: dict[str, Any] = {"step": 0.5, "interpolation": "bicubic"}
        header = {"op": "profile", "line": 0, "offsets": [-1, 0.5], **values}
        _, arrays = ask(handler, header)
        mean, deviation = session.profile(0, [-1, 0.5], **values)
        np.testing.assert_array_equal(arrays["mean"], mean)
        np.testing.assert_array_equal(arrays["deviation"], deviation)

    def test_a_move_is_previewed(self) -> None:
        handler, session = loaded()
        _, detected = ask(handler, {"op": "detect"})
        move = {"shift": 2, "rotate": 5.0, "start": -1.0, "end": 3.0}
        reply, arrays = ask(handler, {"op": "preview_line", "line": 1, **move})
        assert reply["arrays"] == [{"name": "line", "dtype": "float64", "shape": [6]}]
        np.testing.assert_array_equal(arrays["line"], session.moved_line(1, **move))
        np.testing.assert_array_equal(session.lines, detected["lines"])
        assert session.steps == []

    def test_lines_are_moved_set_and_undone(self) -> None:
        handler, session = loaded()
        _, detected = ask(handler, {"op": "detect"})
        count = len(detected["lines"])

        reply, arrays = ask(handler, {"op": "move_line", "line": 0, "shift": 2.0})
        assert (reply["lines"], reply["steps"]) == (count, ["Move line 0"])
        assert not np.array_equal(arrays["lines"], detected["lines"])
        np.testing.assert_array_equal(arrays["lines"], session.lines)

        points = [10.0, 20.0, 30.0, 25.0]
        reply, arrays = ask(handler, {"op": "set_line", "line": 1, "endpoints": points})
        assert reply["steps"] == ["Move line 0", "Set line 1"]
        assert arrays["lines"][1, :4].tolist() == points

        reply, _ = ask(handler, {"op": "steps"})
        assert reply["steps"] == ["Move line 0", "Set line 1"]
        reply, arrays = ask(handler, {"op": "lines"})
        assert reply["steps"] == ["Move line 0", "Set line 1"]
        reply, _ = ask(handler, {"op": "script"})
        assert reply["script"] == session.script()
        assert "session.set_line(1, 10.0, 20.0, 30.0, 25.0)" in reply["script"]

        ask(handler, {"op": "undo"})
        reply, arrays = ask(handler, {"op": "undo"})
        assert (reply["lines"], reply["steps"]) == (count, [])
        np.testing.assert_array_equal(arrays["lines"], detected["lines"])

    def test_the_lines_before_the_last_step_are_answered(self) -> None:
        handler, session = loaded()
        reply, arrays = ask(handler, {"op": "before"})
        assert (reply["lines"], arrays) == (None, {})
        _, detected = ask(handler, {"op": "detect"})
        reply, arrays = ask(handler, {"op": "before"})
        assert (reply["lines"], arrays) == (None, {})

        ask(handler, {"op": "move_line", "line": 0, "shift": 2.0})
        reply, arrays = ask(handler, {"op": "before", "id": 7})
        assert (reply["lines"], reply["id"]) == (len(detected["lines"]), 7)
        np.testing.assert_array_equal(arrays["lines"], detected["lines"])
        assert session.steps == ["Move line 0"]

    def test_tool_steps_are_repeated(self) -> None:
        handler, session = loaded()
        session.add_tool(Keep)
        reply, _ = ask(handler, {"op": "lines"})
        assert reply["repeatable"] == []
        ask(handler, {"op": "detect"})
        reply, _ = ask(handler, {"op": "run_tool", "name": "Keep"})
        assert reply["repeatable"] == []
        _, detected = ask(handler, {"op": "detect"})
        for op in ("lines", "steps"):
            reply, _ = ask(handler, {"op": op})
            assert (reply["steps"], reply["repeatable"]) == ([], ["Keep"])

        reply, arrays = ask(handler, {"op": "repeat_steps"})

        assert (reply["lines"], reply["steps"]) == (2, ["Keep"])
        assert reply["repeatable"] == []
        np.testing.assert_array_equal(arrays["lines"], detected["lines"][:2])
        np.testing.assert_array_equal(arrays["lines"], session.lines)
        refused, _ = answer(handler, {"op": "repeat_steps"})
        assert "no tool step to repeat" in refused["error"]
        reply, _ = ask(handler, {"op": "undo"})
        assert reply["repeatable"] == ["Keep"]

    def test_the_tools_are_listed(self) -> None:
        handler, session = loaded()
        session.add_tool(Keep)
        reply, arrays = ask(handler, {"op": "tools"})
        assert not arrays
        assert [entry["name"] for entry in reply["tools"]] == [
            "Flip normals",
            "Flip direction",
            "Optimize position",
            "Join broken lines",
            "Filter by significance",
            "Keep",
        ]
        assert reply["tools"][0]["tab"] == "lines"
        assert reply["tools"][-1] == {
            "name": "Keep",
            "tab": "tools",
            "description": "Keep the first lines.",
            "parameters": [
                {
                    "name": "count",
                    "type": "float",
                    "default": 2.0,
                    "description": "How many.",
                    "minimum": 0.0,
                    "maximum": None,
                    "choices": None,
                }
            ],
            "follows": False,
        }

    def test_a_tool_is_run(self) -> None:
        handler, session = loaded()
        session.add_tool(Keep)
        _, detected = ask(handler, {"op": "detect"})

        reply, arrays = ask(handler, {"op": "run_tool", "name": "Flip normals"})
        assert reply["steps"] == ["Flip normals"]
        assert reply["lines"] == len(detected["lines"])
        np.testing.assert_array_equal(arrays["lines"], session.lines)
        np.testing.assert_array_equal(arrays["lines"][:, 4:], -detected["lines"][:, 4:])

        header = {"op": "run_tool", "name": "Keep", "selected": 0}
        reply, arrays = ask(handler, {**header, "values": {"count": 3}})
        assert (reply["lines"], reply["steps"]) == (3, ["Flip normals", "Keep"])
        reply, _ = ask(handler, {**header, "values": None, "selected": None})
        assert reply["lines"] == 2
        reply, _ = ask(handler, {"op": "script"})
        assert "session.run_tool('Keep', {'count': 3.0}, selected=0)" in reply["script"]

    def test_the_profile_of_a_move_is_sampled(self) -> None:
        handler, session = loaded()
        ask(handler, {"op": "detect"})
        header = {"op": "profile", "line": 0, "offsets": [-2, 0, 2]}
        _, arrays = ask(handler, {**header, "move": {"shift": 1.0}})
        mean, deviation = session.profile(0, [-2, 0, 2], move={"shift": 1.0})
        np.testing.assert_array_equal(arrays["mean"], mean)
        np.testing.assert_array_equal(arrays["deviation"], deviation)
        _, arrays = ask(handler, {**header, "move": None})
        np.testing.assert_array_equal(arrays["mean"], session.profile(0, [-2, 0, 2])[0])

    def test_an_id_is_repeated(self) -> None:
        handler, _ = loaded()
        for given in (7, "seven"):
            assert ask(handler, {"op": "detector", "id": given})[0]["id"] == given
            reply, _ = answer(handler, {"op": "nothing", "id": given})
            assert reply["id"] == given

    def test_an_array_is_not_copied(self, monkeypatch: pytest.MonkeyPatch) -> None:
        handler, session = loaded()
        lines = np.arange(12, dtype=np.float64).reshape(2, 6)
        monkeypatch.setattr(session, "detect", lambda: lines)
        _, data = answer(handler, {"op": "detect"})
        assert np.shares_memory(np.frombuffer(data[0], dtype=np.float64), lines)

    @pytest.mark.parametrize(
        ("header", "buffers", "message"),
        [
            (None, [], "dict"),
            ([("op", "detect")], [], "dict"),
            ("detect", [], "dict"),
            ({}, [], "unknown op"),
            ({"op": "open"}, [], "unknown op"),
            ({"op": ["detect"]}, [], "unknown op"),
            ({"op": "detect", "id": [1]}, [], "id is"),
            ({"op": "detect", "id": True}, [], "id is"),
            ({"op": "detect", "id": 10**5000}, [], "id is"),
            ({"op": "detect", "fast": True}, [], "no field 'fast'"),
            ({"op": "detect", 3: True}, [], "no field 3"),
            ({"op": "detect", "layers": "mag"}, [], "layers"),
            ({"op": "detect", "layers": [["mag"]]}, [], "layers"),
            ({"op": "detect", "layers": ["mag", "mag"]}, [], "layers"),
            ({"op": "detect", "layers": ["nms"]}, [], "no layer 'nms'"),
            ({"op": "detect"}, [b"x"], "0 buffers"),
            ({"op": "detect"}, None, "0 buffers"),
            ({"op": "load_image"}, [], "1 buffers"),
            ({"op": "load_image"}, b"x", "1 buffers"),
            ({"op": "load_image"}, ["picture.png"], "bytes-like"),
            ({"op": "load_image"}, [12], "bytes-like"),
            ({"op": "load_image"}, [None], "bytes-like"),
            (
                {"op": "load_image"},
                [memoryview(np.zeros((4, 4), np.uint8)[:, ::2])],
                "bytes-like",
            ),
            ({"op": "load_image"}, [b""], "cannot be decoded"),
            ({"op": "load_image"}, [b"no image"], "cannot be decoded"),
            ({"op": "load_image", "path": "a.png"}, [b""], "no field 'path'"),
            ({"op": "load_image", "array": None}, [b""], "dict of dtype"),
            ({"op": "load_image", "array": {"shape": [1, 1]}}, [b"1"], "dtype"),
            (
                {"op": "load_image", "array": {"dtype": "float64", "shape": [1, 1]}},
                [b"12345678"],
                "uint8",
            ),
            (
                {"op": "load_image", "array": {"dtype": "uint8", "shape": [2, 2]}},
                [b"123"],
                "3 bytes",
            ),
            (
                {"op": "load_image", "array": {"dtype": "uint8", "shape": [-2, -2]}},
                [b"1234"],
                "shape is",
            ),
            (
                {"op": "load_image", "array": {"dtype": "uint8", "shape": [2.0, 2]}},
                [b"1234"],
                "shape is",
            ),
            (
                {"op": "load_image", "array": {"dtype": "uint8", "shape": [4]}},
                [b"1234"],
                "shape is",
            ),
            (
                {"op": "load_image", "array": {"dtype": "uint8", "shape": [2, 2, 1]}},
                [b"1234"],
                "of shape",
            ),
            (
                {
                    "op": "load_image",
                    "array": {"dtype": "uint8", "shape": [0, 10**30]},
                },
                [b""],
                "failed",
            ),
            ({"op": "set_detector"}, [], "needs the field detector"),
            ({"op": "set_detector", "detector": 3}, [], "unknown detector"),
            ({"op": "set_preprocessing", "blur": "1"}, [], "blur"),
            ({"op": "set_preprocessing", "blurr": 1}, [], "no field 'blurr'"),
            ({"op": "set_parameters"}, [], "needs the field values"),
            ({"op": "set_parameters", "values": [1]}, [], "mapping"),
            ({"op": "set_parameters", "values": {"none": 1}}, [], "no parameter"),
            ({"op": "apply_preset", "preset": {}}, [], "unknown preset"),
            ({"op": "layer_image"}, [], "needs the field layer"),
            ({"op": "layer_image", "layer": 1}, [], "no layer"),
            ({"op": "layer_value", "layer": "mag", "x": 0}, [], "needs the field y"),
            ({"op": "layer_value", "layer": "mag", "x": 0.5, "y": 0}, [], "no pixel"),
            ({"op": "profile", "line": 0}, [], "needs the field offsets"),
            ({"op": "profile", "line": "0", "offsets": [0]}, [], "no line"),
            ({"op": "profile", "line": 0, "offsets": None}, [], "offsets"),
            (
                {"op": "profile", "line": 0, "offsets": [0], "move": [1]},
                [],
                "mapping",
            ),
            (
                {"op": "profile", "line": 0, "offsets": [0], "move": {"up": 1}},
                [],
                "no value 'up'",
            ),
            ({"op": "surface"}, [], "needs the field line"),
            ({"op": "surface", "line": "0"}, [], "no line"),
            ({"op": "surface", "line": 0, "samples": 1001}, [], "samples"),
            ({"op": "surface", "line": 0, "shift": None}, [], "shift"),
            ({"op": "surface", "line": 0, "move": {"up": 1}}, [], "no value 'up'"),
            ({"op": "surface", "line": 0, "rotate": 1}, [], "no field 'rotate'"),
            ({"op": "arrows", "cell": 0}, [], "cell"),
            ({"op": "arrows", "threshold": None}, [], "threshold"),
            ({"op": "arrows", "scaled": "no"}, [], "scaled"),
            ({"op": "arrows", "line": 0}, [], "no field 'line'"),
            ({"op": "profile", "line": 0, "offsets": [0], "step": 0}, [], "step"),
            (
                {"op": "profile", "line": 0, "offsets": [0], "interpolation": 1},
                [],
                "interpolation",
            ),
            (
                {"op": "line_samples", "line": 0, "positions": [0]},
                [],
                "needs the field offsets",
            ),
            (
                {"op": "line_samples", "line": 0, "offsets": [0]},
                [],
                "needs the field positions",
            ),
            (
                {"op": "line_samples", "line": 0, "positions": "0", "offsets": [0]},
                [],
                "positions",
            ),
            (
                {
                    "op": "line_samples",
                    "line": 0,
                    "positions": [0] * 10_001,
                    "offsets": [0] * 1000,
                },
                [],
                "ten million",
            ),
            ({"op": "preview_line"}, [], "needs the field line"),
            ({"op": "preview_line", "line": 0, "shift": None}, [], "shift"),
            ({"op": "move_line", "line": "0"}, [], "no line"),
            ({"op": "move_line", "line": 0, "rotate": "NaN"}, [], "rotate"),
            ({"op": "move_line", "line": 0, "start": 1e6}, [], "length"),
            ({"op": "move_line", "line": 0, "up": 1}, [], "no field 'up'"),
            ({"op": "set_line", "line": 0}, [], "needs the field endpoints"),
            ({"op": "set_line", "line": 0, "endpoints": 4}, [], "endpoints"),
            ({"op": "set_line", "line": 0, "endpoints": [1, 2, 3]}, [], "endpoints"),
            ({"op": "set_line", "line": 0, "endpoints": [1, 2, 1, 2]}, [], "length"),
            ({"op": "undo"}, [], "no step to undo"),
            ({"op": "undo", "line": 0}, [], "no field 'line'"),
            ({"op": "tools", "name": "x"}, [], "no field 'name'"),
            ({"op": "run_tool"}, [], "needs the field name"),
            ({"op": "before", "line": 1}, [], "no field 'line'"),
            ({"op": "repeat_steps", "name": "Keep"}, [], "no field 'name'"),
            ({"op": "repeat_steps"}, [], "no tool step to repeat"),
            ({"op": "run_tool", "name": "Draw"}, [], "unknown tool 'Draw'"),
            ({"op": "run_tool", "name": ["Flip normals"]}, [], "unknown tool"),
            ({"op": "run_tool", "name": "Flip normals", "code": "1"}, [], "no field"),
            (
                {"op": "run_tool", "name": "Flip normals", "values": [1]},
                [],
                "mapping",
            ),
            (
                {"op": "run_tool", "name": "Flip normals", "values": {"a": 1}},
                [],
                "no value 'a'",
            ),
            (
                {"op": "run_tool", "name": "Flip normals", "selected": 10**6},
                [],
                "no line",
            ),
        ],
    )
    def test_a_faulty_request_is_answered(
        self, header: object, buffers: object, message: str
    ) -> None:
        handler, session = loaded()
        ask(handler, {"op": "detect"})
        before = (session.image, session.lines, session.parameters())
        reply, data = answer(handler, header, buffers)
        assert reply["status"] == "error"
        assert message in reply["error"]
        assert not data
        after = (session.image, session.lines, session.parameters())
        np.testing.assert_array_equal(after[0], before[0])
        np.testing.assert_array_equal(after[1], before[1])
        assert after[2] == before[2]
        ask(handler, {"op": "detect"})

    def test_an_unexpected_failure_is_answered(
        self, monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
    ) -> None:
        handler, session = loaded()

        def broken() -> None:
            raise RuntimeError("out of luck")

        monkeypatch.setattr(session, "detect", broken)
        reply, _ = answer(handler, {"op": "detect"})
        assert reply["status"] == "error"
        assert "RuntimeError: out of luck" in reply["error"]
        assert "out of luck" in caplog.text
        ask(handler, {"op": "detector"})


#: How long a test waits for a thread before it gives up, in seconds. It only
#: ends a test that would hang; nothing is timed by it.
_TIMEOUT = 30.0


class Arrivals(threading.Condition):
    """A condition that tells a test when a request has joined the queue."""

    def __init__(self) -> None:
        super().__init__()
        self.joined = threading.Semaphore(0)

    def wait_for(
        self, predicate: Callable[[], Any], timeout: float | None = None
    ) -> Any:
        # a request waits for its turn only once it has its place in the order
        self.joined.release()
        return super().wait_for(predicate, timeout)


class Held:
    """A handler whose first detection runs until the test lets it go."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch) -> None:
        self.handler, self.session = loaded()
        #: The parameter ``edge_min_pixels`` of every detection that ran.
        self.ran: list[object] = []
        self.answers: dict[str, dict[str, Any]] = {}
        self.order: list[str] = []
        self._threads: list[threading.Thread] = []
        self._running = threading.Event()
        self._release = threading.Event()
        self._arrivals = Arrivals()
        monkeypatch.setattr(self.handler._turns, "_changed", self._arrivals)
        detect = self.session.detect

        def held() -> NDArray[np.float64]:
            self.ran.append(values_of(self.session)["edge_min_pixels"])
            if len(self.ran) == 1:
                self._running.set()
                assert self._release.wait(_TIMEOUT)
            return detect()

        monkeypatch.setattr(self.session, "detect", held)
        #: ``edge_min_pixels`` before any request; reading it later would wait
        #: for the session's lock, which the running request holds.
        self.before = values_of(self.session)["edge_min_pixels"]
        self.send("first", {"op": "detect"})
        assert self._running.wait(_TIMEOUT)

    def send(self, key: str, header: dict[str, Any]) -> None:
        """Send a request from a thread and return once it is in the queue.

        :param key: What the answer is kept under.
        :param header: The request's header.
        """

        def run() -> None:
            self.answers[key], _ = self.handler.handle(header)
            self.order.append(key)

        thread = threading.Thread(target=run, daemon=True)
        self._threads.append(thread)
        thread.start()
        assert self._arrivals.joined.acquire(timeout=_TIMEOUT)

    def finish(self) -> dict[str, str]:
        """Let the first detection end and wait for every answer.

        :return: The status of each answer.
        """
        self._release.set()
        for thread in self._threads:
            thread.join(_TIMEOUT)
            assert not thread.is_alive()
        return {key: reply["status"] for key, reply in self.answers.items()}


def values_of(session: Session) -> dict[str, object]:
    return {parameter.name: parameter.value for parameter in session.parameters()}


def set_pixels(value: int) -> dict[str, Any]:
    return {"op": "set_parameters", "values": {"edge_min_pixels": value}}


class TestSuperseded:
    """One request at a time, and the newest detection wins."""

    def test_only_the_newest_of_three_detections_runs(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        held = Held(monkeypatch)
        held.send("second", {"op": "detect", "id": 2})
        held.send("third", {"op": "detect", "id": 3})
        held.send("fourth", {"op": "detect", "id": 4})
        assert held.finish() == {
            "first": "ok",
            "second": "superseded",
            "third": "superseded",
            "fourth": "ok",
        }
        assert len(held.ran) == 2
        assert held.answers["second"] == {
            "id": 2,
            "status": "superseded",
            "arrays": [],
        }

    def test_the_other_requests_run_in_the_order_of_arrival(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        held = Held(monkeypatch)
        sent = [f"set {value}" for value in range(11, 31)]
        for value in range(11, 31):
            held.send(f"set {value}", set_pixels(value))
        assert not held.answers  # one request at a time
        held.finish()
        assert held.order == ["first", *sent]
        assert values_of(held.session)["edge_min_pixels"] == 30

    def test_the_newer_detection_runs_with_the_changes_before_it(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        held = Held(monkeypatch)
        held.send("set", set_pixels(21))
        held.send("older", {"op": "detect"})
        held.send("change", set_pixels(22))
        held.send("newer", {"op": "detect"})
        statuses = held.finish()
        assert statuses["older"] == "superseded"
        assert statuses["newer"] == "ok"
        assert held.ran == [held.before, 22]

    def test_a_read_after_a_superseded_detection_gets_no_stale_lines(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        held = Held(monkeypatch)
        held.send("set", set_pixels(21))
        held.send("older", {"op": "detect"})
        held.send("lines", {"op": "lines"})
        held.send("newer", {"op": "detect"})
        held.finish()
        assert held.answers["lines"]["lines"] is None

    @pytest.mark.parametrize(
        "faulty",
        [
            {"op": "detect", "fast": True},
            {"op": "detect", "layers": "mag"},
            {"op": "detect", "id": []},
        ],
    )
    def test_a_faulty_detection_replaces_none(
        self, faulty: dict[str, Any], monkeypatch: pytest.MonkeyPatch
    ) -> None:
        held = Held(monkeypatch)
        held.send("waiting", {"op": "detect"})
        reply, _ = held.handler.handle(faulty)
        assert reply["status"] == "error"
        assert held.finish()["waiting"] == "ok"

    def test_an_error_message_stays_short(self) -> None:
        handler, _ = loaded()
        reply, _buffers = handler.handle({"op": "x" * 100_000})
        assert reply["status"] == "error"
        assert len(reply["error"]) <= 503

    def test_an_interrupted_request_gives_up_its_place(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        handler, _ = loaded()

        def interrupted(*_: object) -> bool:
            raise KeyboardInterrupt

        with monkeypatch.context() as patch:
            patch.setattr(handler._turns._changed, "wait_for", interrupted)
            with pytest.raises(KeyboardInterrupt):
                handler.handle({"op": "detect"})
        done = threading.Thread(
            target=handler.handle, args=({"op": "detect"},), daemon=True
        )
        done.start()
        done.join(_TIMEOUT)
        assert not done.is_alive()


#: Ground truth of two images.
TRUTH_FILE = b"a.png,40,30,119,30\nb.png,40,89,119,89\nb.png,40,30,40,89\n"


def measured() -> tuple[RequestHandler, Session]:
    """Make a handler with lines and the ground truth of one image.

    :return: The handler and its session.
    """
    handler, session = loaded()
    session.detect()
    session.load_ground_truth(TRUTH_FILE)
    session.select_ground_truth("b.png")
    return handler, session


class TestGroundTruth:
    """The evaluation is asked for as requests with arrays."""

    def test_a_file_is_one_buffer_and_the_answer_holds_its_images(self) -> None:
        handler, session = loaded()
        reply, arrays = ask(handler, {"op": "load_ground_truth"}, [TRUTH_FILE])
        assert reply["images"] == ["a.png", "b.png"]
        assert (reply["image"], reply["truth_count"]) == (None, None)
        assert arrays == {}
        reply, arrays = ask(handler, {"op": "select_ground_truth", "name": "b.png"})
        assert (reply["image"], reply["truth_count"]) == ("b.png", 2)
        assert reply["arrays"] == [
            {"name": "truth", "dtype": "float64", "shape": [2, 4]}
        ]
        np.testing.assert_array_equal(arrays["truth"], session.ground_truth)
        again, _ = ask(handler, {"op": "ground_truth"})
        assert again == reply
        cleared, arrays = ask(handler, {"op": "clear_ground_truth"})
        assert (cleared["images"], cleared["image"], arrays) == ([], None, {})
        assert session.ground_truth_images == []

    def test_normalized_coordinates(self) -> None:
        handler, session = loaded()  # 120 rows
        header = {"op": "load_ground_truth", "normalized": {}}
        _, arrays = ask(handler, header, [b"0.03125,0.03125,0.0625,0.03125\n"])
        np.testing.assert_allclose(
            arrays["truth"], [[31.96875, 87.96875, 63.96875, 87.96875]]
        )
        pixels = {"op": "load_ground_truth", "normalized": None}
        _, arrays = ask(handler, pixels, [b"1,2,3,4\n"])
        np.testing.assert_allclose(arrays["truth"], [[1, 2, 3, 4]])

    def test_the_scores_come_with_the_partners_as_arrays(self) -> None:
        handler, session = measured()
        reply, arrays = ask(handler, {"op": "evaluate"})
        expected = session.evaluate()
        assert expected.true_positives == 2
        for name in (
            "precision",
            "recall",
            "f1",
            "sap",
            "true_positives",
            "false_positives",
            "false_negatives",
            "truth_count",
        ):
            assert reply[name] == getattr(expected, name)
        assert [(a["name"], a["dtype"]) for a in reply["arrays"]] == [
            ("line_truth", "int32"),
            ("truth_line", "int32"),
        ]
        np.testing.assert_array_equal(arrays["line_truth"], expected.line_truth)
        np.testing.assert_array_equal(arrays["truth_line"], expected.truth_line)
        strict, _ = ask(handler, {"op": "evaluate", "threshold": 0.5})
        assert strict["true_positives"] < 2

    def test_the_matches_come_with_their_lines(self) -> None:
        handler, session = measured()
        reply, arrays = ask(handler, {"op": "match_ground_truth", "distance": 3})
        expected = session.match_ground_truth(distance=3)
        assert reply["matches"] == len(expected.pairs) >= 2
        assert [a["shape"] for a in reply["arrays"]] == [
            [reply["matches"], 2],
            [reply["matches"], 5],
            [reply["matches"], 6],
        ]
        np.testing.assert_array_equal(arrays["pairs"], expected.pairs)
        np.testing.assert_array_equal(arrays["values"], expected.values)
        np.testing.assert_array_equal(arrays["lines"], expected.lines)

    def test_null_leaves_a_check_out(self) -> None:
        handler, session = measured()
        header = {"op": "match_ground_truth", "distance": None, "error": None}
        reply, _ = ask(handler, header)
        expected = session.match_ground_truth(distance=None, error=None)
        assert reply["matches"] == len(expected.pairs)

    def test_no_match_gives_empty_arrays(self) -> None:
        handler, _ = loaded()
        ask(handler, {"op": "detect"})
        ask(handler, {"op": "load_ground_truth"}, [b"0,0,9,0\n"])
        reply, arrays = ask(handler, {"op": "match_ground_truth"})
        assert reply["matches"] == 0
        assert arrays["pairs"].shape == (0, 2)
        assert arrays["values"].shape == (0, 5)

    def test_a_pair_is_compared(self) -> None:
        handler, session = measured()
        header = {"op": "compare_to_truth", "truth": 1, "line": 0}
        reply, arrays = ask(handler, header)
        assert reply["arrays"] == [{"name": "values", "dtype": "float64", "shape": [5]}]
        np.testing.assert_array_equal(arrays["values"], session.compare_to_truth(1, 0))

    def test_a_value_that_is_no_number_stays_in_the_buffer(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        handler, _ = measured()
        values = np.array([np.nan, 90, 0, 1, -1])
        monkeypatch.setattr(le_algorithm, "compare_to_truth", lambda *_: values)
        # answer() writes the header as strict JSON
        header = {"op": "compare_to_truth", "truth": 0, "line": 0}
        _, arrays = ask(handler, header)
        assert np.isnan(arrays["values"][0])

    @pytest.mark.parametrize(
        ("header", "buffers", "message"),
        [
            ({"op": "load_ground_truth"}, [], "1 buffers"),
            ({"op": "load_ground_truth"}, [b"0,0,1,0", b""], "1 buffers"),
            ({"op": "load_ground_truth"}, ["truth.csv"], "bytes-like"),
            ({"op": "load_ground_truth", "path": "t.csv"}, [b""], "no field 'path'"),
            ({"op": "load_ground_truth"}, [__file__.encode()], "line 1"),
            ({"op": "load_ground_truth"}, [b"\xff,0,0,1,0"], "UTF-8"),
            ({"op": "load_ground_truth", "normalized": 1}, [b"0,0,1,0"], "normalized"),
            (
                {"op": "load_ground_truth", "normalized": {"offset": "0"}},
                [b"0,0,1,0"],
                "offset",
            ),
            ({"op": "select_ground_truth"}, [], "needs the field name"),
            ({"op": "select_ground_truth", "name": 1}, [], "no image"),
            ({"op": "select_ground_truth", "name": ["a.png"]}, [], "no image"),
            ({"op": "ground_truth", "name": "a.png"}, [], "no field"),
            ({"op": "evaluate", "threshold": "5"}, [], "threshold"),
            ({"op": "evaluate", "threshold": None}, [], "threshold"),
            ({"op": "match_ground_truth", "angle": "4"}, [], "angle"),
            ({"op": "match_ground_truth", "max_distance": 1}, [], "no field"),
            ({"op": "compare_to_truth", "truth": 0}, [], "needs the field line"),
            ({"op": "compare_to_truth", "truth": "0", "line": 0}, [], "truth line"),
            ({"op": "compare_to_truth", "truth": 0, "line": 1.5}, [], "no line"),
        ],
    )
    def test_a_faulty_request_is_refused_and_changes_nothing(
        self, header: dict[str, Any], buffers: list[Any], message: str
    ) -> None:
        handler, session = measured()
        reply, _ = answer(handler, header, buffers)
        assert reply["status"] == "error"
        assert message in reply["error"]
        assert session.ground_truth_images == ["a.png", "b.png"]
        assert session.ground_truth_image == "b.png"


def text_of(arrays: dict[str, NDArray[Any]]) -> str:
    return arrays["text"].tobytes().decode()


class TestExports:
    """The files the page saves are written by the session."""

    def test_csv_is_the_sessions(self) -> None:
        handler, session = measured()
        _, arrays = ask(handler, {"op": "csv"})
        assert text_of(arrays) == session.csv()

    def test_latex_takes_both_sets_of_matches(self) -> None:
        handler, session = measured()
        before = session.match_ground_truth(distance=500.0, angle=None, error=None)
        buffers = [before.values, before.lines, before.values, before.lines]
        _, arrays = ask(handler, {"op": "latex"}, buffers)
        assert text_of(arrays) == session.latex(before, before)

    @pytest.mark.parametrize(
        ("sizes", "message"),
        [
            ((7, 48, 40, 48), "before_values is rows of 5"),
            ((40, 48, 40, 47), "after_lines is rows of 6"),
            ((80, 48, 40, 48), "before_values and before_lines differ"),
        ],
    )
    def test_buffers_that_are_no_matches_are_refused(
        self, sizes: tuple[int, ...], message: str
    ) -> None:
        handler, _ = loaded()
        reply, _ = answer(handler, {"op": "latex"}, [bytes(size) for size in sizes])
        assert reply["status"] == "error"
        assert message in reply["error"]


class TestSharedSessions:
    """A request holds the session, so nothing changes it in between."""

    def test_a_request_waits_for_the_lock(self) -> None:
        handler, session = loaded()
        replies: list[dict[str, Any]] = []
        asking = threading.Thread(
            target=lambda: replies.append(handler.handle({"op": "lines"})[0]),
            daemon=True,
        )
        with session.lock:
            asking.start()
            asking.join(0.2)
            assert asking.is_alive()
        asking.join(10)
        assert replies[0]["status"] == "ok"


def shifted_image(shift: int) -> NDArray[np.uint8]:
    """Draw three rectangles of different shapes, ``shift`` pixels to the left."""
    image = np.zeros((200, 320), dtype=np.uint8)
    for left, top, width, height, gray in (
        (60, 30, 90, 60, 220),
        (190, 50, 50, 110, 160),
        (80, 120, 70, 40, 100),
    ):
        image[top : top + height, left - shift : left - shift + width] = gray
    return image


#: The calibration of a pair of :func:`shifted_image` with a shift of 16.
RECTIFIED = {"focal": 400.0, "cx": 160.0, "cy": 100.0, "baseline": 1.0}


def paired() -> tuple[RequestHandler, Pair]:
    """Make a handler whose pair holds two pictures with their lines.

    :return: The handler and its pair.
    """
    pair = Pair("LsdCC")
    handler = RequestHandler(pair.left, pair)
    for side, shift in (("left", 0), ("right", 16)):
        image = png(shifted_image(shift))
        ask(handler, {"op": "load_image", "side": side}, [image])
        ask(handler, {"op": "detect", "side": side})
    return handler, pair


class TestPairRequests:
    """Both pictures of a pair and what lies between them, as requests."""

    def test_a_side_names_the_picture_of_a_request(self) -> None:
        handler, pair = paired()

        _, left = ask(handler, {"op": "lines", "side": "left"})
        _, right = ask(handler, {"op": "lines", "side": "right"})
        _, default = ask(handler, {"op": "lines"})

        assert pair.left.lines is not None and pair.right.lines is not None
        np.testing.assert_array_equal(left["lines"], pair.left.lines)
        np.testing.assert_array_equal(right["lines"], pair.right.lines)
        # without a side, the handler's session, the left picture
        np.testing.assert_array_equal(default["lines"], left["lines"])

    def test_the_pictures_are_matched_and_reconstructed(self) -> None:
        handler, pair = paired()
        header, arrays = ask(handler, {"op": "matches"})
        assert (header["matcher"], header["matches"], header["lines3d"]) == (
            None,
            None,
            None,
        )
        assert header["calibration"] is None and arrays == {}
        assert header["size"] == [320, 200]
        assert [m["name"] for m in header["matchers"]] == [
            m.name for m in pair.matchers()
        ]

        header, arrays = ask(
            handler,
            {"op": "match", "matcher": "stereo", "values": {"max_disparity": 40}},
        )
        assert header["matcher"] == "stereo"
        assert header["matches"] == len(arrays["pairs"]) >= 4
        assert len(arrays["distances"]) == len(arrays["pairs"])

        header, _ = ask(handler, {"op": "set_calibration", "rectified": RECTIFIED})
        assert header["calibration"]["focal"] == [400.0, 400.0]
        assert header["calibration"]["baseline"] == 1.0
        assert len(header["calibration"]["origins"]) == 2

        header, arrays = ask(handler, {"op": "reconstruct"})
        assert header["lines3d"] == len(arrays["segments"]) > 0
        assert len(arrays["segment_matches"]) == header["lines3d"]
        # a match has a 3D line or a reason why it has none
        assert header["lines3d"] + len(header["skipped"]) == header["matches"]
        # the depth of the pictures: focal length times baseline by the shift
        np.testing.assert_allclose(np.median(arrays["segments"][:, 2]), 25, rtol=0.05)

        for what, start in (
            ("matches_csv", "left,right"),
            ("lines3d_csv", "left,right"),
            ("lines3d_obj", "v "),
        ):
            _, text = ask(handler, {"op": "export", "what": what})
            assert text_of(text).startswith(start), what

    def test_a_match_is_set_and_removed_by_hand(self) -> None:
        handler, pair = paired()
        _, arrays = ask(handler, {"op": "match"})
        left, right = (int(value) for value in arrays["pairs"][0])

        header, arrays = ask(handler, {"op": "set_matches", "remove": left})
        assert left not in arrays["pairs"][:, 0]

        header, arrays = ask(handler, {"op": "set_matches", "add": [left, right]})
        assert [left, right] in arrays["pairs"].tolist()

        header, arrays = ask(handler, {"op": "set_matches", "pairs": [[0, 1]]})
        assert (header["matches"], arrays["pairs"].tolist()) == (1, [[0, 1]])

    def test_a_calibration_is_read_from_a_calib_file_and_removed(self) -> None:
        handler, _ = paired()
        text = (
            "cam0=[400 0 160; 0 400 100; 0 0 1]\n"
            "cam1=[400 0 170; 0 400 100; 0 0 1]\n"
            "doffs=10\nbaseline=2\nwidth=320\nheight=200\n"
        )

        header, _ = ask(handler, {"op": "set_calibration", "middlebury": text})
        assert header["calibration"]["center_right"] == [170.0, 100.0]
        header, _ = ask(handler, {"op": "set_calibration", "clear": True})
        assert header["calibration"] is None

    @pytest.mark.parametrize(
        ("request_header", "message"),
        [
            ({"op": "lines", "side": "middle"}, "side is left or right"),
            ({"op": "matches", "side": "left"}, "no field 'side'"),
            ({"op": "match", "matcher": "sift"}, "unknown matcher"),
            ({"op": "match", "values": [1]}, "values is a dict"),
            ({"op": "match", "values": {"matcher": "lbd"}}, "values is a dict"),
            ({"op": "set_matches"}, "takes one of"),
            ({"op": "set_matches", "add": [1]}, "add is"),
            ({"op": "set_matches", "remove": 1.5}, "whole number"),
            ({"op": "set_matches", "pairs": [[0], [0, 1]]}, "pairs"),
            ({"op": "set_calibration", "rectified": {"focal": 1}}, "holds"),
            ({"op": "set_calibration", "middlebury": 3}, "calib.txt"),
            ({"op": "reconstruct"}, "calibration"),
            ({"op": "export"}, "needs the field what"),
            ({"op": "export", "what": "lines"}, "what is one of"),
        ],
    )
    def test_a_faulty_request_on_a_pair_is_refused(
        self, request_header: dict[str, Any], message: str
    ) -> None:
        handler, _ = paired()
        ask(handler, {"op": "match"})

        reply, data = answer(handler, request_header)

        assert reply["status"] == "error" and data == []
        assert message in reply["error"]

    @pytest.mark.parametrize(
        "request_header",
        [{"op": "matches"}, {"op": "lines", "side": "right"}],
    )
    def test_a_session_without_a_pair_refuses_what_needs_one(
        self, request_header: dict[str, Any]
    ) -> None:
        handler, _ = loaded()

        reply, _data = answer(handler, request_header)

        assert reply["status"] == "error"
        assert "no pair" in reply["error"]

    def test_the_pair_is_made_when_it_is_first_asked_for(self) -> None:
        made: list[Pair] = []

        def make() -> Pair:
            made.append(Pair())
            return made[-1]

        handler = RequestHandler(Session(), make)
        ask(handler, {"op": "lines"})
        assert made == []
        ask(handler, {"op": "matches"})
        ask(handler, {"op": "lines", "side": "right"})
        assert len(made) == 1

    def test_a_detection_replaces_only_one_of_its_picture(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        handler, pair = paired()
        running, release = threading.Event(), threading.Event()
        detect = Session.detect

        def held(session: Session) -> Any:
            running.set()
            assert release.wait(_TIMEOUT)
            return detect(session)

        monkeypatch.setattr(Session, "detect", held)
        statuses: dict[str, str] = {}

        def send(name: str, side: str) -> threading.Thread:
            queued = len(handler._turns._waiting)
            thread = threading.Thread(
                target=lambda: statuses.update(
                    {name: handler.handle({"op": "detect", "side": side})[0]["status"]}
                ),
                daemon=True,
            )
            thread.start()
            deadline = time.monotonic() + _TIMEOUT
            while len(handler._turns._waiting) == queued:
                assert time.monotonic() < deadline
                time.sleep(0.001)
            return thread

        threads = [send("first", "left")]
        assert running.wait(_TIMEOUT)
        threads += [
            send("left", "left"),
            send("right", "right"),
            send("newer", "left"),
        ]
        release.set()
        for thread in threads:
            thread.join(_TIMEOUT)

        assert statuses == {
            "first": "ok",
            "left": "superseded",
            "right": "ok",
            "newer": "ok",
        }


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
