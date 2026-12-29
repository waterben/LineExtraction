"""Tests of the views on their own, without a browser.

The messages of a view's front end are handed to the widget the way a kernel
hands them on, and what it sends is collected from its comm.
"""

from __future__ import annotations

import base64
import io
import sys
from typing import Any

import numpy as np
import pytest
from numpy.typing import NDArray
from PIL import Image

from lsfm_analyzer import Pair, Session
from lsfm_analyzer.views import (
    DetectorPanel,
    EvaluationView,
    Lines3DView,
    LineTable,
    LineView,
    MatchesView,
    ProfileView,
    SurfaceView,
    ToolPanel,
)


def _pixels() -> NDArray[np.uint8]:
    """A gray image with two rectangles, so that there are lines to find."""
    pixels = np.full((240, 320), 40, dtype=np.uint8)
    pixels[30:150, 40:160] = 200
    pixels[60:120, 200:280] = 130
    return pixels


def _session() -> Session:
    session = Session()
    session.load_image(_pixels())
    return session


def _rows(view: LineView) -> list[list[float]]:
    assert view.lines is not None
    rows: list[list[float]] = view.lines.tolist()
    return rows


def _ask(view: LineView, header: dict[str, Any]) -> dict[str, Any]:
    """Send a request of a view's front end and return the answer's header."""
    sent: list[Any] = []
    view.comm.send = lambda data=None, metadata=None, buffers=None: sent.append(data)
    view._handle_msg(
        {"content": {"data": {"method": "custom", "content": header}}, "buffers": []}
    )
    (answer,) = [
        d["content"]
        for d in sent
        if d["method"] == "custom" and "status" in d["content"]
    ]
    result: dict[str, Any] = answer
    return result


class TestSessionViews:
    def test_views_of_a_session_detect_once(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        session = _session()
        detections: list[None] = []
        detect = Session.detect

        def counted(self: Session) -> Any:
            detections.append(None)
            return detect(self)

        monkeypatch.setattr(Session, "detect", counted)

        lines = LineView(session)
        SurfaceView(session, follow=lines)

        assert len(detections) == 1
        assert lines.session is session
        found = lines.lines
        assert found is not None and len(found) > 0

    def test_a_view_answers_its_front_end(self) -> None:
        view = LineView(_session())

        header = _ask(view, {"op": "lines", "id": "a:1"})

        assert header["status"] == "ok" and header["lines"] == len(_rows(view))

    def test_a_follower_shows_the_line_selected_in_the_other(self) -> None:
        session = _session()
        lines = LineView(session, layer="mag")
        surface = SurfaceView(session, follow=lines)
        assert surface.layer == "mag"

        lines.selected = 2
        assert surface.selected == 2
        surface.selected = 3
        assert lines.selected == 3

        session.set_parameters({"edge_min_pixels": 40})  # drops the lines
        assert (lines.selected, surface.selected) == (-1, -1)

        surface.close()
        lines.selected = 1
        assert surface.selected == -1
        surface.close()  # ipywidgets closes a view again when it is collected

    def test_follow_takes_a_view_of_the_same_session(self) -> None:
        lines = LineView(_session())

        with pytest.raises(ValueError, match="same session"):
            SurfaceView(_session(), follow=lines)
        with pytest.raises(ValueError, match="same session"):
            SurfaceView(np.zeros((3, 3)), follow=lines)

    def test_a_session_has_its_own_lines(self) -> None:
        with pytest.raises(ValueError, match="own lines"):
            LineView(_session(), np.zeros((1, 4)))
        view = LineView(_session())
        with pytest.raises(ValueError, match="own lines"):
            view.lines = np.zeros((1, 4))

    def test_a_saved_output_holds_a_picture(self) -> None:
        bundle = LineView(_session())._repr_mimebundle_()
        assert bundle is not None
        picture = Image.open(io.BytesIO(base64.b64decode(bundle[0]["image/png"])))
        assert picture.size == (320, 240)


class TestViewsOfNumbers:
    def test_lines_get_the_normal_of_their_direction(self) -> None:
        view = LineView(_pixels(), [[10.0, 20.0, 110.0, 20.0]])

        assert _rows(view) == [[10.0, 20.0, 110.0, 20.0, 0.0, 1.0]]
        assert (view.data["image"]["width"], view.data["image"]["height"]) == (
            320,
            240,
        )
        assert view.data["image"]["pixels"] == _pixels().tobytes()

    def test_lines_can_be_set(self) -> None:
        view = LineView(_pixels(), np.zeros((0, 4)))
        view.selected = 0

        view.lines = [[0.0, 0.0, 0.0, 5.0, -1.0, 0.0]]

        assert view.selected == -1
        assert _rows(view) == [[0.0, 0.0, 0.0, 5.0, -1.0, 0.0]]

    def test_the_picture_is_of_the_given_lines(self) -> None:
        bundle = LineView(_pixels(), [[10, 10, 100, 10]])._repr_mimebundle_()
        assert bundle is not None and "image/png" in bundle[0]

    @pytest.mark.parametrize("lines", [np.zeros((2, 3)), np.zeros(4)])
    def test_other_lines_are_refused(self, lines: NDArray[np.float64]) -> None:
        with pytest.raises(ValueError, match="lines are"):
            LineView(_pixels(), lines)

    def test_an_image_comes_with_its_lines(self) -> None:
        with pytest.raises(ValueError, match="with its lines"):
            LineView(_pixels())

    def test_there_is_no_session(self) -> None:
        view = LineView(_pixels(), np.zeros((0, 4)))
        with pytest.raises(ValueError, match="no session"):
            _ = view.session

    def test_a_surface_takes_the_grid_and_its_marks(self) -> None:
        session = _session()
        session.detect()
        surface = session.quality_surface(0, shift=2, samples=5)

        view = SurfaceView(surface, shift=2)

        values = np.frombuffer(view.data["values"], dtype="<f8").reshape(5, 5)
        assert values.tolist() == surface.values.tolist()
        assert (view.data["shift"], view.data["rotation"]) == (2.0, 1.0)
        assert view.data["value"] == surface.value
        assert view.data["bestShift"] == surface.best_shift

    def test_a_surface_of_an_array_has_no_marks(self) -> None:
        view = SurfaceView(np.arange(9.0).reshape(3, 3))
        assert set(view.data) == {"values", "shift", "rotation"}

    @pytest.mark.parametrize("values", [np.zeros((2, 3)), np.zeros(4), [[1.0]]])
    def test_a_grid_that_is_not_square_is_refused(self, values: Any) -> None:
        with pytest.raises(ValueError, match="square"):
            SurfaceView(values)

    def test_a_profile_takes_its_values(self) -> None:
        view = ProfileView([1.0, 3.0, 2.0])

        def of(name: str) -> list[float]:
            values: list[float] = np.frombuffer(view.data[name], dtype="<f8").tolist()
            return values

        assert of("mean") == [1.0, 3.0, 2.0]
        assert of("offsets") == [-1.0, 0.0, 1.0]
        assert of("deviation") == [0.0, 0.0, 0.0]
        assert "along" not in view.data

    def test_a_profile_takes_values_along_the_line(self) -> None:
        view = ProfileView([1.0, 2.0], along=[4.0, 5.0, 6.0], full=True)

        assert view.data["along"]["length"] == 2.0
        assert view.full is True

    def test_a_profile_of_other_lengths_is_refused(self) -> None:
        with pytest.raises(ValueError, match="one value per offset"):
            ProfileView([1.0, 2.0], offsets=[0.0, 1.0, 2.0])

    def test_offsets_that_do_not_increase_are_refused(self) -> None:
        with pytest.raises(ValueError, match="offsets increase"):
            ProfileView([1.0, 2.0], offsets=[1.0, 0.0])


class TestProfileViews:
    def test_a_session_samples_its_own_profile(self) -> None:
        with pytest.raises(ValueError, match="its own profile"):
            ProfileView(_session(), offsets=[0.0, 1.0])

    def test_the_cross_section_is_marked_in_a_followed_view(self) -> None:
        session = _session()
        lines = LineView(session)
        profile = ProfileView(session, follow=lines, full=True)

        profile.mark = [1.0, 2.0, 3.0, 4.0]
        lines.selected = 1

        assert lines.mark == [1.0, 2.0, 3.0, 4.0]
        assert profile.selected == 1


def _pair() -> Pair:
    """A pair whose right picture is the left one, moved to the left."""
    pair = Pair("LsdCC")
    pair.left.load_image(_pixels())
    pair.right.load_image(np.roll(_pixels(), -8, axis=1))
    return pair


def _sent_by(view: MatchesView | Lines3DView) -> list[dict[str, Any]]:
    """Collect the messages of a view's own that it sends from now on."""
    sent: list[dict[str, Any]] = []

    def send(data: Any = None, metadata: Any = None, buffers: Any = None) -> None:
        if data["method"] == "custom":
            sent.append(data["content"])

    view.comm.send = send
    return sent


def _request(view: MatchesView | Lines3DView, header: dict[str, Any]) -> None:
    view._handle_msg(
        {"content": {"data": {"method": "custom", "content": header}}, "buffers": []}
    )


class TestPairViews:
    def test_they_detect_in_both_pictures_and_share_the_selection(self) -> None:
        pair = _pair()

        matches = MatchesView(pair)
        space = Lines3DView(pair, follow=matches)

        assert matches.pair is space.pair is pair
        assert pair.left.lines is not None and pair.right.lines is not None
        matches.selected, matches.selected_right = 2, 1
        assert (space.selected, space.selected_right) == (2, 1)
        space.close()
        matches.selected_right = 0
        assert space.selected_right == 1

    def test_a_request_of_one_view_reaches_the_pair_and_the_others(self) -> None:
        pair = _pair()
        matches = MatchesView(pair)
        space = Lines3DView(pair, follow=matches)
        asked, heard = _sent_by(matches), _sent_by(space)

        _request(matches, {"op": "match", "id": "a:1"})

        assert pair.matches is not None
        (answer, notice) = asked
        assert (answer["id"], answer["status"]) == ("a:1", "ok")
        # the asking view knows its notice by the id, after its answer
        assert notice == {"changed": "a:1", "pair": True}
        assert heard == [{"changed": None, "pair": True}]

    def test_a_change_of_a_picture_drops_the_selection_of_that_side(self) -> None:
        pair = _pair()
        view = MatchesView(pair)
        view.selected, view.selected_right = 1, 2
        sent = _sent_by(view)

        pair.right.move_line(0, shift=1.0)
        assert (view.selected, view.selected_right) == (1, 2)
        assert sent == [{"changed": None, "edited": True, "side": "right"}]

        pair.right.detect()
        pair.right.set_parameters({"edge_min_pixels": 40})
        assert (view.selected, view.selected_right) == (1, -1)
        assert sent[-1] == {"changed": None, "side": "right"}

    def test_a_closed_view_hears_the_pair_no_more(self) -> None:
        pair = _pair()
        view = MatchesView(pair)
        sent = _sent_by(view)

        view.close()
        sent.clear()
        pair.right.move_line(0, shift=1.0)
        pair.match()

        assert sent == []

    def test_a_following_view_closes_twice(self) -> None:
        pair = _pair()
        first = MatchesView(pair)
        second = Lines3DView(pair, follow=first)

        second.close()
        second.close()  # ipywidgets closes a view again when it is collected

        first.selected = 1
        assert second.selected == -1

    def test_they_take_a_pair_and_follow_only_views_of_it(self) -> None:
        with pytest.raises(ValueError, match="shows a Pair"):
            MatchesView(Session())  # type: ignore[arg-type]
        first = MatchesView(_pair())
        with pytest.raises(ValueError, match="same pair"):
            Lines3DView(_pair(), follow=first)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))


class TestPanels:
    def test_the_table_and_panels_follow_the_selection_of_the_lines(self) -> None:
        session = _session()
        lines = LineView(session)
        table = LineTable(session, follow=lines)
        tools = ToolPanel(session, follow=lines)

        lines.selected = 1

        assert table.selected == 1
        assert tools.selected == 1

    def test_a_panel_shows_only_the_tools_it_is_given(self) -> None:
        panel = ToolPanel(_session(), tools=["Optimize position"])

        assert panel.tools == ["Optimize position"]

    def test_an_unknown_tool_is_refused(self) -> None:
        with pytest.raises(ValueError, match="no tool None such"):
            ToolPanel(_session(), tools=["None such"])

    def test_an_evaluation_shares_what_it_draws(self) -> None:
        session = _session()
        lines = LineView(session)
        evaluation = EvaluationView(session, follow=lines)

        evaluation.overlay = {"alone": False}

        assert lines.overlay == {"alone": False}

    def test_a_tool_panel_shares_its_marks(self) -> None:
        session = _session()
        lines = LineView(session)
        tools = ToolPanel(session, follow=lines)

        tools.marks = {"items": []}

        assert lines.marks == {"items": []}

    def test_a_panel_works_on_a_session(self) -> None:
        with pytest.raises(ValueError, match="session"):
            DetectorPanel(np.zeros((2, 4)))  # type: ignore[arg-type]

    def test_a_table_of_numbers_keeps_its_lines(self) -> None:
        table = LineTable([[0.0, 0.0, 10.0, 0.0]])

        assert table.lines is not None
        assert table.lines.tolist() == [[0.0, 0.0, 10.0, 0.0, 0.0, 1.0]]
        with pytest.raises(ValueError, match="session"):
            _ = table.session
