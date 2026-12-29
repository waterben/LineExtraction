"""Tests of comparisons and searches that run beside a front end's requests, and
of the edge segments and the line graph of a session."""

from __future__ import annotations

import io
import json
import sys
import threading
import time
from collections.abc import Iterator
from typing import Any

import numpy as np
import pytest
from numpy.typing import NDArray
from PIL import Image

from lsfm_analyzer import (
    AnalyzerError,
    Range,
    RequestHandler,
    Session,
    compare,
    comparison,
    search_parameters,
)


def square_image() -> NDArray[np.uint8]:
    """Draw a bright square on black: 120 rows and 160 columns."""
    image = np.zeros((120, 160), dtype=np.uint8)
    image[30:90, 40:120] = 200
    return image


def png(image: NDArray[np.uint8]) -> bytes:
    buffer = io.BytesIO()
    Image.fromarray(image).save(buffer, format="PNG")
    return buffer.getvalue()


#: The sides of the square, as a ground truth file states them.
TRUTH = b"""image_name,x1,y1,x2,y2
square.png,39.5,30,39.5,89
square.png,40,29.5,119,29.5
square.png,119.5,30,119.5,89
square.png,40,89.5,119,89.5
"""


def loaded(
    detector: str = "LsdCC", *, truth: bool = True
) -> tuple[RequestHandler, Session]:
    session = Session(detector)
    session.load_image(square_image())
    if truth:
        session.load_ground_truth(TRUTH)
    return RequestHandler(session), session


def ask(
    handler: RequestHandler, header: dict[str, Any]
) -> tuple[dict[str, Any], dict[str, NDArray[Any]]]:
    """Handle a request that is expected to succeed."""
    reply, data = handler.handle(header)
    json.dumps(reply, allow_nan=False)
    assert reply["status"] == "ok", reply.get("error")
    arrays = {
        described["name"]: np.frombuffer(buffer, described["dtype"]).reshape(
            described["shape"]
        )
        for described, buffer in zip(reply["arrays"], data)
    }
    return reply, arrays


def refused(handler: RequestHandler, header: dict[str, Any]) -> str:
    reply, data = handler.handle(header)
    assert reply["status"] == "error"
    assert not data
    return str(reply["error"])


def ended(
    handler: RequestHandler, have: int = 0
) -> tuple[dict[str, Any], dict[str, NDArray[Any]]]:
    """Ask for the job until it has ended."""
    deadline = time.monotonic() + 60
    while True:
        reply, arrays = ask(handler, {"op": "job", "have": have})
        if reply["state"] != "running":
            return reply, arrays
        assert time.monotonic() < deadline, "the job did not end"
        time.sleep(0.01)


@pytest.fixture
def held(monkeypatch: pytest.MonkeyPatch) -> Iterator[threading.Event]:
    """Let every detection wait until the event is set."""
    release = threading.Event()
    detect = Session.detect

    def waiting(session: Session) -> NDArray[np.float64]:
        assert release.wait(30)
        return detect(session)

    monkeypatch.setattr(Session, "detect", waiting)
    yield release
    release.set()


class TestComparison:
    def test_the_entries_are_those_of_compare(self) -> None:
        handler, session = loaded()
        reply, _ = ask(
            handler,
            {
                "op": "start_comparison",
                "candidates": [
                    {"detector": "LsdCC"},
                    {"detector": "LsdEL", "preset": "fast"},
                ],
            },
        )
        assert reply["total"] == 2
        status, arrays = ended(handler)
        assert status["job"] == reply["job"]
        assert status["state"] == "done"
        assert status["done"] == 2
        assert status["current_image"] is True
        direct = compare(session, ["LsdCC", "LsdEL"])
        assert [entry["detector"] for entry in status["entries"]] == ["LsdCC", "LsdEL"]
        assert status["entries"][1]["preset"] == "fast"
        first = status["entries"][0]
        assert first["count"] == len(direct[0].lines)
        assert direct[0].evaluation is not None and direct[0].coverage is not None
        assert first["evaluation"]["f1"] == direct[0].evaluation.f1
        assert first["coverage"]["f1"] == direct[0].coverage.f1
        np.testing.assert_array_equal(arrays["lines0"], direct[0].lines)
        assert session.lines is None

    def test_lines_a_front_end_has_are_not_sent_again(self) -> None:
        handler, _ = loaded(truth=False)
        ask(
            handler,
            {
                "op": "start_comparison",
                "candidates": [{"detector": "LsdCC"}, {"detector": "LsdEL"}],
            },
        )
        ended(handler)
        status, arrays = ask(handler, {"op": "job", "have": 1})
        assert list(arrays) == ["lines1"]
        assert status["first"] == 1
        assert status["entries"][0]["evaluation"] is None

    def test_a_detector_that_fails_says_why(self) -> None:
        handler, _ = loaded()
        ask(
            handler,
            {
                "op": "start_comparison",
                "candidates": [{"detector": "LsdEL RCMG"}, {"detector": "LsdCC"}],
            },
        )
        status, _ = ended(handler)
        assert "color" in status["entries"][0]["error"]
        assert status["entries"][1]["error"] is None

    def test_it_reads_the_session_of_the_request(self, held: threading.Event) -> None:
        handler, session = loaded()
        session.set_parameters({"edge_min_pixels": 500})
        ask(handler, {"op": "start_comparison", "candidates": [{"detector": "LsdCC"}]})
        session.set_parameters({"edge_min_pixels": 10})
        session.set_preprocessing(blur=1.5)
        held.set()
        status, _ = ended(handler)
        assert status["entries"][0]["parameters"]["edge_min_pixels"] == 500
        assert status["current_image"] is False

    def test_a_detection_is_answered_while_it_runs(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        handler, session = loaded()
        release = threading.Event()
        detect = Session.detect

        def waiting(other: Session) -> NDArray[np.float64]:
            if other is not session:  # the forks a job detects on
                assert release.wait(30)
            return detect(other)

        monkeypatch.setattr(Session, "detect", waiting)
        ask(handler, {"op": "start_comparison", "candidates": [{"detector": "LsdCC"}]})
        reply, _ = ask(handler, {"op": "detect"})
        assert reply["lines"] > 0
        assert ask(handler, {"op": "job"})[0]["state"] == "running"
        release.set()
        status, _ = ended(handler)
        assert status["entries"][0]["count"] == reply["lines"]

    def test_it_is_cancelled(self, held: threading.Event) -> None:
        handler, _ = loaded()
        ask(
            handler,
            {
                "op": "start_comparison",
                "candidates": [{"detector": "LsdCC"}, {"detector": "LsdEL"}],
            },
        )
        ask(handler, {"op": "cancel_job"})
        held.set()
        status, _ = ended(handler)
        assert status["state"] == "cancelled"
        assert status["done"] < 2

    @pytest.mark.parametrize("end", ["another", "close"])
    def test_the_job_before_ends(self, end: str, held: threading.Event) -> None:
        handler, _ = loaded()
        request = {"op": "start_comparison", "candidates": [{"detector": "LsdCC"}]}
        ask(handler, request)
        first = handler._jobs.current
        assert first is not None
        if end == "close":
            handler.close()
        else:
            reply, _ = ask(handler, request)
            assert reply["job"] != first.id
        assert first.stop.is_set()
        held.set()
        assert first.thread is not None
        first.thread.join(30)
        assert not first.thread.is_alive()

    def test_a_fault_of_the_job_is_reported(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        def broken(*_: object) -> None:
            raise RuntimeError("out of luck")

        monkeypatch.setattr(comparison, "_run", broken)
        handler, _ = loaded()
        ask(handler, {"op": "start_comparison", "candidates": [{"detector": "LsdCC"}]})
        status, _ = ended(handler)
        assert status["state"] == "failed"
        assert "out of luck" in status["failure"]

    @pytest.mark.parametrize(
        ("fields", "words"),
        [
            ({"candidates": []}, "candidates"),
            ({"candidates": [{"preset": "fast"}]}, "a candidate"),
            ({"candidates": [{"detector": "LsdNone"}]}, "unknown detector"),
            ({"candidates": [{"detector": "LsdCC"}], "repeats": 0}, "repeats"),
        ],
    )
    def test_a_faulty_request_starts_nothing(
        self, fields: dict[str, Any], words: str
    ) -> None:
        handler, _ = loaded()
        assert words in refused(handler, {"op": "start_comparison", **fields})
        reply, _ = ask(handler, {"op": "job"})
        assert reply["job"] is None

    def test_an_image_is_needed(self) -> None:
        handler = RequestHandler(Session())
        request = {"op": "start_comparison", "candidates": [{"detector": "LsdCC"}]}
        assert "image" in refused(handler, request)


class TestSearch:
    #: Two values, of which the large one leaves no line.
    SPACE = {"edge_min_pixels": {"low": 10, "high": 510, "step": 500}}

    def test_the_default_space_is_given(self) -> None:
        handler, _ = loaded()
        reply, _ = ask(handler, {"op": "search_space"})
        assert reply["detector"] == "LsdCC"
        assert set(reply["space"]["edge_min_pixels"]) == {"low", "high", "step"}

    def test_the_result_is_that_of_the_search(self) -> None:
        handler, session = loaded()
        reply, _ = ask(
            handler,
            {"op": "start_search", "space": self.SPACE, "strategy": "grid"},
        )
        assert reply["total"] == 2
        status, _ = ended(handler)
        assert status["state"] == "done"
        assert status["done"] == 2
        direct = search_parameters(
            session,
            {"edge_min_pixels": Range(10, 510, 500)},
            strategy="grid",
        )
        result = status["result"]
        assert result["detector"] == "LsdCC"
        assert [t["values"] for t in result["trials"]] == [
            dict(trial.values) for trial in direct.trials
        ]
        assert direct.best is not None and direct.baseline is not None
        assert result["trials"][0]["score"] == direct.best.score
        assert status["best"] == direct.best.score
        assert result["baseline"]["score"] == direct.baseline.score

    def test_it_is_cancelled(self, held: threading.Event) -> None:
        handler, _ = loaded()
        ask(handler, {"op": "start_search", "space": self.SPACE, "strategy": "grid"})
        ask(handler, {"op": "cancel_job"})
        held.set()
        status, _ = ended(handler)
        assert status["state"] == "cancelled"
        assert status["result"]["trials"] == []

    @pytest.mark.parametrize(
        ("fields", "words"),
        [
            ({"space": {"edge_min_pixels": {"least": 1}}}, "space holds"),
            ({"space": {"none": {}}}, "no parameter"),
            ({"space": {"edge_min_pixels": {"low": "a"}}}, "range"),
            ({"samples": 0}, "samples"),
            ({"metric": "best"}, "metric"),
        ],
    )
    def test_a_faulty_request_starts_nothing(
        self, fields: dict[str, Any], words: str
    ) -> None:
        handler, _ = loaded()
        assert words in refused(handler, {"op": "start_search", **fields})

    def test_ground_truth_is_needed(self) -> None:
        handler, _ = loaded(truth=False)
        assert "ground truth" in refused(handler, {"op": "start_search"})


class TestEdgeSegments:
    def test_a_linking_detector_offers_them(self) -> None:
        session = Session("LsdEL")
        session.load_image(square_image())
        assert "edge_segments" in [layer.name for layer in session.layers()]
        session.detect()
        shown = session.layer_image("edge_segments")
        assert shown.pixels.shape == (120, 160)
        assert shown.lowest == -1
        assert shown.pixels[0, 0] == 0
        assert session.layer_value("edge_segments", 0, 0) == -1
        on = np.argwhere(shown.pixels > 0)
        assert len(on) > 100
        y, x = on[0]
        assert 0 <= session.layer_value("edge_segments", x, y) <= shown.highest

    def test_a_detector_without_them_does_not(self) -> None:
        assert "edge_segments" not in [layer.name for layer in Session().layers()]


class TestLineGraph:
    def test_the_corners_of_a_square_are_nodes(self) -> None:
        handler, session = loaded()
        lines = session.detect()
        graph = session.line_graph()
        assert len(graph.types) == len(graph.positions)
        joined = [p for p, t in zip(graph.positions, graph.types) if t != "Endpoint"]
        assert len(joined) >= 4
        assert len(graph.links) >= 2 * len(lines)
        # a link runs from a node to a point of a line at it
        away = np.hypot(*(graph.links[:, :2] - graph.links[:, 2:]).T)
        assert away.max() < 5
        reply, arrays = ask(handler, {"op": "line_graph"})
        assert reply["types"] == list(graph.types)
        np.testing.assert_array_equal(arrays["positions"], graph.positions)
        np.testing.assert_array_equal(arrays["links"], graph.links)

    def test_changed_lines_give_their_own_graph(self) -> None:
        _, session = loaded()
        lines = session.detect()
        session.set_line(0, 2.0, 2.0, 30.0, 2.0)
        changed = session.lines
        assert changed is not None
        graph = session.line_graph()
        assert len(graph.links) > 0
        ends = graph.links[:, 2:]
        on_new = (np.abs(ends[:, 1] - 2.0) < 1e-6) & (ends[:, 0] <= 30.0)
        assert on_new.any()
        assert len(lines) == len(changed)

    def test_lines_are_needed(self) -> None:
        with pytest.raises(AnalyzerError, match="detect"):
            Session().line_graph()


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
