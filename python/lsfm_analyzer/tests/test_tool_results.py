"""Tests of what tools show besides lines, and of installed tools."""

from __future__ import annotations

import json
import sys
from collections.abc import Sequence
from importlib.metadata import EntryPoint
from pathlib import Path
from typing import Any, ClassVar

import numpy as np
import pytest
from numpy.typing import NDArray

from lsfm_analyzer import (
    AnalyzerError,
    Change,
    Integer,
    Lines,
    Marks,
    Picture,
    Plot,
    RequestHandler,
    Series,
    Session,
    Table,
    Tool,
    ToolResult,
    ToolView,
    add_installed_tools,
    installed,
    results,
)
from lsfm_analyzer.tools import MAX_RESULT_BYTES, MAX_RESULTS, ToolReturn, split


def square_image() -> NDArray[np.uint8]:
    """A bright square on black, which gives lines."""
    image = np.zeros((64, 64), dtype=np.uint8)
    image[16:48, 16:48] = 255
    return image


def detected() -> Session:
    """A session with the lines of the square."""
    session = Session()
    session.load_image(square_image())
    session.detect()
    return session


class Report(Tool):
    """Show one result of every kind."""

    name = "Report"

    def run(self, view: ToolView) -> list[ToolResult]:
        lines = view.lines
        count = len(lines)
        return [
            Table({"line": np.arange(count), "side": ["left"] * count}, title="Lines"),
            Plot(
                Series(range(count), lines[:, 0], name="x1", style="bars"),
                title="Starts",
                x_label="line",
                y_label="x",
            ),
            Picture(view.image, title="Image"),
            Marks(
                points=lines[:, :2],
                segments=lines[:, :4],
                labels=[(1.0, 2.0, "first")],
                color="#ff0000",
                title="Ends",
            ),
        ]


class CountAndCut(Tool):
    """Keep the first lines and say how many there were."""

    name = "Count and cut"
    keep = Integer(1, "How many lines stay.", minimum=0)

    def run(self, view: ToolView) -> ToolReturn:
        lines = view.lines
        return [Lines(lines[: self.keep]), Table({"before": [len(lines)]})]


class Selection(Tool):
    """Mark the selected line."""

    name = "Mark selection"
    follows: ClassVar[bool] = True

    def run(self, view: ToolView) -> Marks:
        row = view.selected
        lines = view.lines
        return Marks(segments=None if row is None else lines[row : row + 1, :4])


class FollowingFilter(Tool):
    """A following tool that wrongly returns lines."""

    name = "Following filter"
    follows: ClassVar[bool] = True

    def run(self, view: ToolView) -> Lines:
        return Lines(view.lines[:1])


class Returns(Tool):
    """Return what the test set."""

    name = "Returns"
    value: ClassVar[object] = None

    def run(self, view: ToolView) -> Any:
        return type(self).value


class TestTable:
    def test_columns_keep_their_order_and_kind(self) -> None:
        table = Table({"b": [1, 2], "a": ["x", "y"]}, title="T")

        columns = table.columns
        assert list(columns) == ["b", "a"]
        assert columns["b"].dtype == np.float64  # type: ignore[union-attr]
        assert columns["a"] == ["x", "y"]

    def test_it_hands_out_copies_of_copies(self) -> None:
        values = np.array([1.0, 2.0])
        table = Table({"v": values})
        values[0] = 5.0
        column = table.columns["v"]
        assert isinstance(column, np.ndarray)
        column[1] = 7.0

        np.testing.assert_array_equal(table.columns["v"], [1.0, 2.0])

    @pytest.mark.parametrize(
        "columns",
        [
            {},
            {"a": [1], "b": [1, 2]},
            {"a": [1, "x"]},
            {"a": [[1]]},
            {"a": [True]},
            {1: [1]},
            {"a" * 201: [1]},
        ],
    )
    def test_what_is_no_table_is_refused(self, columns: Any) -> None:
        with pytest.raises(ValueError):
            Table(columns)

    def test_its_size_is_limited(self, monkeypatch: pytest.MonkeyPatch) -> None:
        monkeypatch.setattr(results, "MAX_TABLE_ROWS", 2)
        monkeypatch.setattr(results, "MAX_TABLE_COLUMNS", 2)
        monkeypatch.setattr(results, "MAX_TABLE_TEXT", 3)
        Table({"a": [1, 2], "b": ["x", "yz"]})
        with pytest.raises(ValueError, match="rows"):
            Table({"a": [1, 2, 3]})
        with pytest.raises(ValueError, match="columns"):
            Table({"a": [1], "b": [1], "c": [1]})
        with pytest.raises(ValueError, match="characters"):
            Table({"a": ["ab"], "b": ["cd"]})


class TestPlot:
    def test_nan_leaves_a_gap(self) -> None:
        series = Series([0, 1], [np.nan, 1.0], style="points")

        np.testing.assert_array_equal(Plot([series]).series[0].y, [np.nan, 1.0])

    @pytest.mark.parametrize(
        ("x", "y", "style"),
        [
            ([0], [0, 1], "line"),
            ([0], ["a"], "line"),
            ([np.inf], [0], "line"),
            ([[0]], [0], "line"),
            ([0], [0], "pie"),
        ],
    )
    def test_what_is_no_series_is_refused(self, x: Any, y: Any, style: str) -> None:
        with pytest.raises(ValueError):
            Series(x, y, style=style)

    def test_its_size_is_limited(self, monkeypatch: pytest.MonkeyPatch) -> None:
        monkeypatch.setattr(results, "MAX_PLOT_SERIES", 2)
        monkeypatch.setattr(results, "MAX_PLOT_POINTS", 3)
        one = Series([0], [0])
        two = Series([0, 1], [0, 1])
        Plot([one, two])
        with pytest.raises(ValueError, match="series"):
            Plot([one, one, one])
        with pytest.raises(ValueError, match="points"):
            Plot([two, two])
        with pytest.raises(ValueError, match="at least one"):
            Plot([])


class TestPicture:
    def test_it_takes_gray_and_color(self) -> None:
        assert Picture(np.zeros((2, 3), np.uint8)).pixels.shape == (2, 3)
        assert Picture(np.zeros((2, 3, 3), np.uint8)).nbytes == 18

    @pytest.mark.parametrize(
        "pixels",
        [
            np.zeros((2, 3)),
            np.zeros((2, 3, 4), np.uint8),
            np.zeros(3, np.uint8),
            np.zeros((0, 3), np.uint8),
        ],
    )
    def test_what_is_no_picture_is_refused(self, pixels: Any) -> None:
        with pytest.raises(ValueError):
            Picture(pixels)

    def test_its_size_is_limited(self, monkeypatch: pytest.MonkeyPatch) -> None:
        monkeypatch.setattr(results, "MAX_PICTURE_BYTES", 6)
        Picture(np.zeros((2, 3), np.uint8))
        with pytest.raises(ValueError, match="bytes"):
            Picture(np.zeros((2, 4), np.uint8))


class TestMarks:
    def test_without_values_nothing_is_marked(self) -> None:
        marks = Marks()

        assert marks.points.shape == (0, 2)
        assert marks.segments.shape == (0, 4)
        assert marks.labels == ()
        assert marks.color is None

    @pytest.mark.parametrize(
        "values",
        [
            {"points": [[1, 2, 3]]},
            {"points": [[1, np.nan]]},
            {"segments": [[1, 2]]},
            {"labels": [(1, 2)]},
            {"labels": [(1, np.inf, "a")]},
            {"labels": [(1, 2, 3)]},
            {"color": "red"},
        ],
    )
    def test_what_is_no_mark_is_refused(self, values: dict[str, Any]) -> None:
        with pytest.raises(ValueError):
            Marks(**values)

    def test_its_size_is_limited(self, monkeypatch: pytest.MonkeyPatch) -> None:
        monkeypatch.setattr(results, "MAX_MARKS", 2)
        monkeypatch.setattr(results, "MAX_LABELS", 1)
        Marks(points=[[0, 0]], segments=[[0, 0, 1, 1]])
        with pytest.raises(ValueError, match="points and segments"):
            Marks(points=[[0, 0], [1, 1]], segments=[[0, 0, 1, 1]])
        with pytest.raises(ValueError, match="labels"):
            Marks(labels=[(0, 0, "a"), (1, 1, "b")])


class TestSplit:
    def test_lines_are_parted_from_the_rest(self) -> None:
        lines, table = Lines(np.zeros((0, 4))), Table({"a": [1]})

        assert split(None) == (None, ())
        assert split(table) == (None, (table,))
        assert split((table, lines)) == (lines, (table,))

    @pytest.mark.parametrize("returned", [3, [None], [[Table({"a": [1]})]], "x"])
    def test_something_else_is_refused(self, returned: object) -> None:
        with pytest.raises(TypeError, match="a tool returns"):
            split(returned)

    def test_the_number_of_results_is_limited(self) -> None:
        table = Table({"a": [1]})
        split([table] * MAX_RESULTS)
        with pytest.raises(ValueError, match="at most"):
            split([table] * (MAX_RESULTS + 1))
        with pytest.raises(ValueError, match="once"):
            split([Lines(np.zeros((0, 4)))] * 2)

    def test_the_bytes_of_all_results_are_limited(
        self, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        monkeypatch.setattr("lsfm_analyzer.tools.MAX_RESULT_BYTES", 8)
        table = Table({"a": [1]})
        split(table)
        with pytest.raises(ValueError, match="bytes"):
            split([table, table])


class TestSession:
    def test_a_run_returns_and_keeps_what_the_tool_shows(self) -> None:
        session = detected()
        session.add_tool(Report)

        shown = session.run_tool("Report")

        assert [one.kind for one in shown] == ["table", "plot", "picture", "marks"]
        assert session.tool_results == {"Report": shown}
        assert session.steps == []

    def test_lines_and_results_come_from_one_run(self) -> None:
        session = detected()
        session.add_tool(Report)
        session.add_tool(CountAndCut)
        session.run_tool("Report")

        shown = session.run_tool("Count and cut")

        assert session.steps == ["Count and cut"]
        assert session.tool_results == {"Count and cut": shown}
        assert len(session.lines) == 1  # type: ignore[arg-type]

    def test_a_run_of_the_same_lines_keeps_the_other_results(self) -> None:
        session = detected()
        session.add_tool(Report)
        session.add_tool(CountAndCut)
        report = session.run_tool("Report")

        session.run_tool("Count and cut", {"keep": 1000})

        assert session.steps == []
        assert session.tool_results["Report"] == report

    @pytest.mark.parametrize(
        "change",
        [
            lambda session: session.undo(),
            lambda session: session.detect(),
            lambda session: session.move_line(0, shift=1.0),
            lambda session: session.set_preprocessing(blur=1.0),
            lambda session: session.load_image(square_image()),
        ],
    )
    def test_changed_lines_drop_the_results(self, change: Any) -> None:
        session = detected()
        session.add_tool(CountAndCut)
        session.run_tool("Count and cut")
        assert session.tool_results

        change(session)

        assert session.tool_results == {}

    def test_a_run_without_results_removes_those_of_its_tool(self) -> None:
        session = detected()
        session.add_tool(Returns)
        Returns.value = Table({"a": [1]})
        session.run_tool("Returns")
        Returns.value = None

        assert session.run_tool("Returns") == ()

        assert session.tool_results == {}

    def test_a_tool_added_again_has_no_results(self) -> None:
        session = detected()
        session.add_tool(Report)
        session.run_tool("Report")

        session.add_tool(Report)

        assert session.tool_results == {}

    def test_a_following_tool_shows_the_selected_line_and_keeps_nothing(
        self,
    ) -> None:
        session = detected()
        session.add_tool(Selection)
        revision = session.revision

        (marks,) = session.run_tool("Mark selection", selected=1)

        np.testing.assert_array_equal(
            marks.segments,  # type: ignore[union-attr]
            session.lines[1:2, :4],  # type: ignore[index]
        )
        assert session.tool_results == {}
        assert session.steps == []
        assert session.repeatable == []
        assert session.revision == revision

    def test_a_following_tool_cannot_change_lines(self) -> None:
        session = detected()
        session.add_tool(FollowingFilter)
        lines = session.lines

        with pytest.raises(AnalyzerError, match="follows the selection"):
            session.run_tool("Following filter")

        np.testing.assert_array_equal(session.lines, lines)

    def test_a_tool_is_listed_as_following(self) -> None:
        session = Session()
        session.add_tool(Selection)

        listed = {info.name: info.follows for info in session.tools()}

        assert listed["Mark selection"]
        assert not listed["Flip normals"]

    def test_a_wrong_result_names_the_tool_and_changes_nothing(self) -> None:
        session = detected()
        session.add_tool(Returns)
        Returns.value = Table({"a": [1]})
        session.run_tool("Returns")
        kept = session.tool_results
        Returns.value = [Table({"a": [2]}), 3]

        with pytest.raises(AnalyzerError, match="Returns failed: TypeError"):
            session.run_tool("Returns")

        assert session.tool_results == kept

    def test_new_results_are_reported(self) -> None:
        session = detected()
        session.add_tool(Report)
        changes: list[Change] = []
        session.subscribe(changes.append)

        session.run_tool("Report")

        assert [(c.parts, c.keeps_selection) for c in changes] == [
            (frozenset({"results"}), True)
        ]

    def test_a_repeated_step_shows_its_results_again(self) -> None:
        session = detected()
        session.add_tool(CountAndCut)
        session.run_tool("Count and cut")
        session.detect()

        session.repeat_steps()

        assert list(session.tool_results) == ["Count and cut"]


def ask(
    handler: RequestHandler, op: str, **fields: object
) -> tuple[dict[str, Any], dict[str, NDArray[Any]]]:
    """Ask the handler, and read the answer's arrays by name."""
    header, buffers = handler.handle({"op": op, **fields})
    arrays = {
        described["name"]: np.frombuffer(data, described["dtype"]).reshape(
            described["shape"]
        )
        for described, data in zip(header["arrays"], buffers)
    }
    json.dumps(header, allow_nan=False)  # a host can write it
    return header, arrays


class TestRequests:
    def test_a_run_answers_the_lines_and_the_results(self) -> None:
        session = detected()
        session.add_tool(Report)
        lines = session.lines

        header, arrays = ask(RequestHandler(session), "run_tool", name="Report")

        assert header["status"] == "ok"
        assert header["arrays"][0]["name"] == "lines"
        np.testing.assert_array_equal(arrays["lines"], lines)
        table, plot, picture, marks = header["results"]
        assert table["type"] == "table"
        assert table["columns"][1] == {
            "name": "side",
            "texts": ["left"] * len(arrays["lines"]),
        }
        np.testing.assert_array_equal(
            arrays[table["columns"][0]["array"]], np.arange(len(arrays["lines"]))
        )
        assert (plot["x_label"], plot["y_label"]) == ("line", "x")
        assert plot["series"][0]["style"] == "bars"
        np.testing.assert_array_equal(
            arrays[plot["series"][0]["y"]], arrays["lines"][:, 0]
        )
        np.testing.assert_array_equal(arrays[picture["array"]], square_image())
        assert marks["color"] == "#ff0000"
        assert marks["labels"] == [{"x": 1.0, "y": 2.0, "text": "first"}]
        np.testing.assert_array_equal(arrays[marks["points"]], arrays["lines"][:, :2])

    def test_the_kept_results_are_asked_for(self) -> None:
        session = detected()
        session.add_tool(Report)
        session.add_tool(CountAndCut)
        session.run_tool("Report")
        session.run_tool("Count and cut", {"keep": 1000})
        handler = RequestHandler(session)

        header, arrays = ask(handler, "tool_results")

        listed = header["tool_results"]
        assert [one["tool"] for one in listed] == ["Report", "Count and cut"]
        assert len({a["name"] for a in header["arrays"]}) == len(header["arrays"])
        before = listed[1]["results"][0]["columns"][0]["array"]
        np.testing.assert_array_equal(arrays[before], [len(session.lines)])  # type: ignore[arg-type]

    def test_without_results_there_are_none(self) -> None:
        header, arrays = ask(RequestHandler(Session()), "tool_results")

        assert header["tool_results"] == []
        assert arrays == {}

    def test_a_tool_is_listed_with_follows(self) -> None:
        session = Session()
        session.add_tool(Selection)

        header, _ = ask(RequestHandler(session), "tools")

        assert header["tools"][-1]["follows"] is True


class TestReadme:
    def test_it_states_the_limits_of_the_code(self) -> None:
        text = (Path(__file__).parents[1] / "README.md").read_text(encoding="utf-8")
        start = text.index("### What a tool shows")
        section = " ".join(text[start : text.index("### Built-in tools")].split())
        mib = 1024 * 1024
        styles = [f"`{style}`" for style in results.PLOT_STYLES]
        for stated in (
            f"| {results.MAX_TABLE_COLUMNS} columns, {results.MAX_TABLE_ROWS:,} rows, "
            f"{results.MAX_TABLE_TEXT:,} characters of text |",
            f"| {results.MAX_PLOT_SERIES} series, {results.MAX_PLOT_POINTS:,} points |",
            f"| {results.MAX_PICTURE_BYTES // mib} MiB |",
            f"| {results.MAX_MARKS:,} points and segments, "
            f"{results.MAX_LABELS:,} labels |",
            f"have at most {results.MAX_NAME} characters",
            f"at most {MAX_RESULTS} results of at most {MAX_RESULT_BYTES // mib} MiB",
            f"`style` is {', '.join(styles[:-1])} or {styles[-1]}",
        ):
            assert stated in section


def declare(monkeypatch: pytest.MonkeyPatch, *tools: str) -> None:
    """Declare tools of this module, as installed packages do."""
    found = [
        EntryPoint(tool, f"{__name__}:{tool}", installed.TOOL_GROUP) for tool in tools
    ]

    def entry_points(*, group: str) -> Sequence[EntryPoint]:
        return [entry for entry in found if entry.group == group]

    monkeypatch.setattr(installed, "entry_points", entry_points)


class TestInstalledTools:
    def test_a_script_adds_them(self, monkeypatch: pytest.MonkeyPatch) -> None:
        declare(monkeypatch, "Report")
        session = Session()

        add_installed_tools(session)

        assert session.tools()[-1].name == "Report"

    def test_a_tool_of_the_script_stays(self, monkeypatch: pytest.MonkeyPatch) -> None:
        declare(monkeypatch, "Report")
        session = detected()

        class Own(Tool):
            """The script's own."""

            name = "Report"

            def run(self, view: ToolView) -> None:
                return None

        session.add_tool(Own)

        add_installed_tools(session)

        assert session.tools()[-1].description == "The script's own."


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
