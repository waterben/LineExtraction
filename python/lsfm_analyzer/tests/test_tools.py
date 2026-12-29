"""Tests of the tools that work on a session's lines."""

from __future__ import annotations

import copy
import sys
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from numpy.typing import NDArray

import le_algorithm
import le_geometry
from lsfm_analyzer import (
    DETECTORS,
    AnalyzerError,
    Choice,
    Flag,
    Integer,
    Lines,
    Number,
    Session,
    Tool,
    ToolInfo,
    ToolParameter,
    ToolView,
)


#: The detectors that find lines beside a square's sides too, some of them not
#: significant.
FAINT = tuple(
    f"LsdEL {name}"
    for name in ("SQ Odd", "SQF Odd", "SQLGF Odd", "SQLGF Even", "PCSQ", "PCLSqf")
)


def read_by(detector: str, image: NDArray[np.uint8]) -> NDArray[np.uint8]:
    """Give a gray image the form a detector reads: color for the color one."""
    return np.dstack([image] * 3) if detector == "LsdEL RCMG" else image


def square_image() -> NDArray[np.uint8]:
    """Draw a bright rectangle on black.

    :return: A gray image of 120 rows and 160 columns.
    """
    image = np.zeros((120, 160), dtype=np.uint8)
    image[30:60, 20:140] = 200
    return image


def detected() -> Session:
    """Open a session on the rectangle and detect its lines."""
    session = Session()
    session.load_image(square_image())
    session.detect()
    return session


def lines_of(session: Session) -> NDArray[np.float64]:
    """Get the lines of a session that has some."""
    lines = session.lines
    assert lines is not None
    return lines


def lengths(lines: NDArray[np.float64]) -> NDArray[np.float64]:
    return np.hypot(lines[:, 2] - lines[:, 0], lines[:, 3] - lines[:, 1])


class Longer(Tool):
    """Keep the lines longer than a value."""

    name = "Keep longer lines"
    length = Number(10.0, "The length a line has to exceed.", minimum=0.0)

    def run(self, view: ToolView) -> Lines:
        lines = view.lines
        return Lines(lines[lengths(lines) > self.length])


class Echo(Tool):
    """Hand on what the test put in, and note what it was given."""

    name = "Echo"
    number = Number(1.5, "A number.", minimum=-2.0, maximum=2.0)
    count = Integer(3, "A whole number.", minimum=1)
    switch = Flag(False, "A switch.")
    kind = Choice("a", ["a", "b"], "A choice.")

    def __init__(self) -> None:
        self.seen: list[tuple[float, int, bool, str]] = []

    def run(self, view: ToolView) -> None:
        self.seen.append((self.number, self.count, self.switch, self.kind))


class Returns(Tool):
    """Return what a function makes of the view."""

    name = "Returns"

    def __init__(self, make: Any) -> None:
        self.make = make

    def run(self, view: ToolView) -> Any:
        return self.make(view)


def tool_names(session: Session) -> list[str]:
    return [info.name for info in session.tools()]


BUILT_IN = [
    "Flip normals",
    "Flip direction",
    "Optimize position",
    "Join broken lines",
    "Filter by significance",
]


class TestBuiltIn:
    """Every session offers the built-in tools."""

    def test_they_are_listed(self) -> None:
        listed = Session().tools()
        assert [(info.name, info.tab) for info in listed] == [
            (name, "lines") for name in BUILT_IN
        ]
        assert all(info.description for info in listed)
        assert [len(info.parameters) for info in listed[:2]] == [0, 0]

    @pytest.mark.parametrize(
        ("name", "defaults"),
        [
            (
                "Optimize position",
                {
                    "shift": 1.0,
                    "rotation": 1.0,
                    "interpolation": "bilinear",
                    "search": (
                        "bfgs"
                        if le_algorithm.line_optimizer_has_cppoptlib
                        else "l-bfgs-b"
                    ),
                    "selected_only": False,
                    "source": "sobel",
                    "auto_rotation": False,
                    "step": 1.0,
                    "points": 0,
                    "fast": False,
                    "stop": "delta",
                    "stop_delta": 1e-7,
                    "max_iterations": 0,
                },
            ),
            (
                "Join broken lines",
                {
                    "max_dist": 20.0,
                    "angle_error": 5.0,
                    "distance_error": 3.0,
                    "parallel_error": 10.0,
                    "merge": "endpoints",
                    "use_gradient": False,
                    "accuracy": 2.0,
                    "threshold": 50.0,
                },
            ),
            (
                "Filter by significance",
                {
                    "measure": "contrast",
                    "mode": "threshold",
                    "threshold": 0.0,
                    "count": 50,
                    "tau": 22.5,
                    "p": 0.125,
                },
            ),
        ],
    )
    def test_their_values(self, name: str, defaults: dict[str, object]) -> None:
        (info,) = [one for one in Session().tools() if one.name == name]
        assert {p.name: p.default for p in info.parameters} == defaults
        assert all(p.description for p in info.parameters)
        for parameter in info.parameters:
            if parameter.type in ("float", "int"):
                assert parameter.minimum is not None
                assert parameter.maximum is not None

    def test_the_normals_are_flipped(self) -> None:
        session = detected()
        before = lines_of(session)
        session.run_tool("Flip normals")
        after = lines_of(session)
        np.testing.assert_array_equal(after[:, :4], before[:, [2, 3, 0, 1]])
        np.testing.assert_array_equal(after[:, 4:], -before[:, 4:])
        assert session.steps == ["Flip normals"]
        session.undo()
        np.testing.assert_array_equal(session.lines, before)

    def test_the_direction_is_flipped(self) -> None:
        session = detected()
        before = lines_of(session)
        session.run_tool("Flip direction")
        after = lines_of(session)
        np.testing.assert_array_equal(after[:, :4], before[:, [2, 3, 0, 1]])
        np.testing.assert_array_equal(after[:, 4:], before[:, 4:])
        assert session.steps == ["Flip direction"]

    def test_the_flips_are_in_the_script(self) -> None:
        session = detected()
        session.run_tool("Flip normals")
        source = session.script()
        assert "\nsession.run_tool('Flip normals')\n" in source
        assert "add_tool" not in source
        source = source.replace("Path(IMAGE).read_bytes()", "IMAGE")
        source = source.replace('IMAGE = "path/to/image"', "IMAGE = image")
        scope: dict[str, Any] = {"image": square_image()}
        exec(compile(source, "script", "exec"), scope)
        np.testing.assert_array_equal(scope["session"].lines, session.lines)


class TestAdd:
    """Further tools are added at run time."""

    def test_an_added_tool_is_listed_with_its_values(self) -> None:
        session = Session()
        session.add_tool(Echo)
        info = session.tools()[-1]
        assert info == ToolInfo(
            "Echo",
            "tools",
            "Hand on what the test put in, and note what it was given.",
            [
                ToolParameter("number", "float", 1.5, "A number.", -2.0, 2.0, None),
                ToolParameter("count", "int", 3, "A whole number.", 1, None, None),
                ToolParameter("switch", "bool", False, "A switch.", None, None, None),
                ToolParameter("kind", "str", "a", "A choice.", None, None, ["a", "b"]),
            ],
        )

    def test_a_given_description_and_tab_are_listed(self) -> None:
        class Named(Tool):
            """Not this."""

            name = "Named"
            tab = "lines"
            description = "But this."

            def run(self, view: ToolView) -> None:
                pass

        session = Session()
        session.add_tool(Named())
        assert session.tools()[-1] == ToolInfo("Named", "lines", "But this.", [])

    def test_values_are_inherited_and_overridden(self) -> None:
        class Base(Echo):
            name = "Derived"
            count = Integer(7, "Another default.")
            switch = None  # type: ignore[assignment]

        session = Session()
        session.add_tool(Base)
        info = session.tools()[-1]
        assert [p.name for p in info.parameters] == ["number", "count", "kind"]
        assert info.parameters[1].default == 7
        assert info.description == ""

    def test_a_tool_added_again_replaces_the_first(self) -> None:
        session = Session()
        session.add_tool(Longer)

        class Changed(Longer):
            description = "Changed."

        session.add_tool(Changed)
        assert tool_names(session).count(Longer.name) == 1
        assert session.tools()[-1].description == "Changed."

    @pytest.mark.parametrize("name", ["Flip normals", "Flip direction"])
    def test_a_built_in_is_not_replaced(self, name: str) -> None:
        session = Session()
        before = session.tools()

        class Taken(Longer):
            pass

        Taken.name = name
        with pytest.raises(AnalyzerError, match=name):
            session.add_tool(Taken)
        assert session.tools() == before

    @pytest.mark.parametrize(
        "faulty", [None, "Longer", 5, object(), object, Lines, Tool]
    )
    def test_what_is_no_tool_is_refused(self, faulty: object) -> None:
        session = Session()
        before = session.tools()
        with pytest.raises(AnalyzerError, match="tool"):
            session.add_tool(faulty)  # type: ignore[arg-type]
        assert session.tools() == before

    @pytest.mark.parametrize(
        ("attribute", "value"),
        [("name", ""), ("name", "  "), ("name", 5), ("tab", ""), ("description", 5)],
    )
    def test_a_tool_without_a_text_it_needs_is_refused(
        self, attribute: str, value: object
    ) -> None:
        tool = Longer()
        setattr(tool, attribute, value)
        with pytest.raises(AnalyzerError, match=attribute):
            Session().add_tool(tool)

    def test_a_tool_that_cannot_be_made_is_refused(self) -> None:
        class Needs(Longer):
            def __init__(self, what: str) -> None:
                self.what = what

        with pytest.raises(AnalyzerError, match="Needs"):
            Session().add_tool(Needs)

    @pytest.mark.parametrize(
        "make",
        [
            lambda: Number(1.0, "", minimum=2.0),
            lambda: Number(float("nan"), ""),
            lambda: Number(1.0, "", maximum=float("inf")),
            lambda: Integer(1, "", minimum=3, maximum=2),
            lambda: Integer(1.5, ""),  # type: ignore[arg-type]
            lambda: Flag(1, ""),  # type: ignore[arg-type]
            lambda: Choice("c", ["a", "b"], ""),
            lambda: Choice("a", "abc", ""),
        ],
    )
    def test_a_faulty_description_of_a_value_is_refused(self, make: Any) -> None:
        with pytest.raises(ValueError):
            make()

    def test_a_value_cannot_take_the_place_of_a_tools_text(self) -> None:
        with pytest.raises(ValueError, match="description"):

            class Faulty(Tool):
                name = "Faulty"
                description = Flag(False, "")  # type: ignore[assignment]

                def run(self, view: ToolView) -> None:
                    pass


class TestRun:
    """A tool reads a view of the session and returns lines, as one step."""

    def test_a_tool_filters_the_lines(self) -> None:
        session = detected()
        before = lines_of(session)
        session.add_tool(Longer)
        session.run_tool(Longer.name, {"length": 30})
        np.testing.assert_array_equal(session.lines, before[lengths(before) > 30.0])
        assert 0 < len(lines_of(session)) < len(before)
        assert session.steps == [Longer.name]
        session.undo()
        np.testing.assert_array_equal(session.lines, before)

    def test_values_are_the_runs_own(self) -> None:
        session = detected()
        tool = Echo()
        session.add_tool(tool)
        session.run_tool("Echo", {"number": 2, "count": np.int64(5), "kind": "b"})
        session.run_tool("Echo", {"switch": np.True_})
        session.run_tool("Echo")
        # the runs are copies, which share the list they note into
        assert tool.seen == [
            (2.0, 5, False, "b"),
            (1.5, 3, True, "a"),
            (1.5, 3, False, "a"),
        ]
        assert [type(value) for value in tool.seen[0]] == [float, int, bool, str]
        assert set(vars(tool)) == {"seen"}
        assert session.steps == []

    def test_an_attribute_a_run_sets_does_not_stay(self) -> None:
        class Counts(Tool):
            name = "Counts"
            calls = 0

            def run(self, view: ToolView) -> None:
                self.calls += 1
                assert self.calls == 1

        tool = Counts()
        session = detected()
        session.add_tool(tool)
        session.run_tool("Counts")
        session.run_tool("Counts")
        assert "calls" not in vars(tool)

    @pytest.mark.parametrize(
        "values",
        [
            {"number": "1"},
            {"number": True},
            {"number": float("nan")},
            {"number": 2.5},
            {"number": -3},
            {"number": 10**400},
            {"count": 1.0},
            {"count": 0},
            {"switch": 1},
            {"kind": "c"},
            {"kind": 0},
            {"unknown": 1},
            [("count", 2)],
        ],
    )
    def test_a_faulty_value_is_refused(self, values: Any) -> None:
        session = detected()
        tool = Echo()
        session.add_tool(tool)
        with pytest.raises(AnalyzerError, match="Echo"):
            session.run_tool("Echo", values)
        assert tool.seen == []
        assert session.steps == []

    @pytest.mark.parametrize("name", ["Unknown", "", None, 3, ["Echo"]])
    def test_an_unknown_tool_is_refused(self, name: object) -> None:
        with pytest.raises(AnalyzerError, match="tool"):
            detected().run_tool(name)  # type: ignore[arg-type]

    def test_there_are_no_lines_before_a_detection(self) -> None:
        session = Session()
        session.load_image(square_image())
        with pytest.raises(AnalyzerError, match="Flip normals.*detect"):
            session.run_tool("Flip normals")

    def test_the_view_holds_the_session(self) -> None:
        seen: dict[str, Any] = {}

        def look(view: ToolView) -> None:
            seen.update(
                lines=view.lines,
                image=view.image,
                selected=view.selected,
                layer=view.layer("mag"),
            )

        session = detected()
        session.add_tool(Returns(look))
        session.run_tool("Returns", selected=1)
        np.testing.assert_array_equal(seen["lines"], session.lines)
        np.testing.assert_array_equal(seen["image"], session.prepared_image)
        assert seen["selected"] == 1
        layer = session._layer("mag")
        np.testing.assert_array_equal(seen["layer"], layer)
        assert not np.shares_memory(seen["layer"], layer)

    @pytest.mark.parametrize("selected", [None, -1])
    def test_no_line_is_selected(self, selected: int | None) -> None:
        session = detected()
        session.add_tool(Returns(lambda view: seen.append(view.selected)))
        seen: list[int | None] = []
        session.run_tool("Returns", selected=selected)
        assert seen == [None]

    @pytest.mark.parametrize("selected", [-2, 10**6, 1.0, True, "1"])
    def test_a_selected_line_that_is_not_there_is_refused(
        self, selected: object
    ) -> None:
        with pytest.raises(AnalyzerError, match="Flip normals.*line"):
            detected().run_tool("Flip normals", selected=selected)  # type: ignore[arg-type]

    def test_writing_into_the_view_changes_nothing(self) -> None:
        def scribble(view: ToolView) -> None:
            view.lines[:] = 0.0
            view.image[:] = 7
            view.layer("mag")[:] = 0

        session = detected()
        lines, image = lines_of(session), session.prepared_image
        layer = session.layer_image("mag").pixels
        session.add_tool(Returns(scribble))
        session.run_tool("Returns")
        np.testing.assert_array_equal(session.lines, lines)
        np.testing.assert_array_equal(session.prepared_image, image)
        np.testing.assert_array_equal(session.layer_image("mag").pixels, layer)
        assert session.steps == []

    def test_end_points_alone_get_their_normal(self) -> None:
        points = [[1.0, 2.0, 4.0, 6.0], [9.0, 3.0, 2.0, 3.0], [5.0, 5.0, 5.0, 1.0]]
        session = detected()
        session.add_tool(Returns(lambda view: Lines(points)))
        session.run_tool("Returns")
        expected = [le_geometry.LineSegment_f64.from_endpoints(*row) for row in points]
        after = lines_of(session)
        np.testing.assert_array_equal(after[:, :4], points)
        np.testing.assert_allclose(
            after[:, 4:], [[s.normal_x, s.normal_y] for s in expected]
        )

    def test_a_normal_is_brought_to_length_one(self) -> None:
        session = detected()
        session.add_tool(Returns(lambda view: Lines([[0, 0, 5, 0, 0, 4]])))
        session.run_tool("Returns")
        np.testing.assert_array_equal(session.lines, [[0, 0, 5, 0, 0, 1]])

    @pytest.mark.parametrize("width", [4, 6])
    def test_a_tool_may_leave_no_line(self, width: int) -> None:
        session = detected()
        session.add_tool(Returns(lambda view: Lines(np.zeros((0, width)))))
        session.run_tool("Returns")
        assert lines_of(session).shape == (0, 6)

    def test_the_returned_lines_are_copied(self) -> None:
        kept = np.array([[0.0, 0.0, 5.0, 0.0, 0.0, 1.0]])
        result = Lines(kept)
        kept[:] = 3.0
        result.lines[:] = 4.0
        np.testing.assert_array_equal(result.lines, [[0, 0, 5, 0, 0, 1]])

    @pytest.mark.parametrize(
        "make",
        [
            lambda view: 1 / 0,
            lambda view: view.layer("no such layer"),
            lambda view: view.lines,  # an array, not Lines
            lambda view: "lines",
            lambda view: Lines(view.lines[:, :5]),
            lambda view: Lines(view.lines[0]),
            lambda view: Lines([[0.0, 1.0], [2.0]]),
            lambda view: Lines([["0", "0", "1", "1"]]),
            lambda view: Lines([[True, False, True, True]]),
            lambda view: Lines([[0.0, 0.0, np.nan, 1.0]]),
            lambda view: Lines([[0.0, 0.0, 1.0, 1.0, np.inf, 0.0]]),
            lambda view: Lines([[0.0, 0.0, 1.0, 1.0, 0.0, 0.0]]),
            # a normal that does not belong to the end points
            lambda view: Lines([[0.0, 0.0, 10.0, 0.0, 0.6, 0.8]]),
            lambda view: Lines([[2.0, 3.0, 2.0, 3.0]]),
            lambda view: Lines([[-1e308, 0.0, 1e308, 0.0]]),
        ],
    )
    def test_a_tool_that_fails_changes_nothing(self, make: Any) -> None:
        session = detected()
        before = session.lines
        session.add_tool(Returns(make))
        with pytest.raises(AnalyzerError, match="Returns"):
            session.run_tool("Returns")
        np.testing.assert_array_equal(session.lines, before)
        assert session.steps == []

    @pytest.mark.parametrize("detector", DETECTORS)
    def test_every_detected_line_passes_through_a_tool(self, detector: str) -> None:
        session = detected()
        session.load_image(read_by(detector, square_image()))
        session.set_detector(detector)
        session.detect()
        session.run_tool("Flip normals")
        session.run_tool("Flip direction")
        # a detector that finds nothing here leaves the flips nothing to change
        flips = ["Flip normals", "Flip direction"]
        assert session.steps == (flips if len(lines_of(session)) else [])

    def test_the_script_says_that_the_tool_has_to_be_added(self) -> None:
        session = detected()
        session.add_tool(Echo)
        session.add_tool(Longer)
        session.run_tool(Longer.name, {"length": 30}, selected=0)
        source = session.script().splitlines()
        statement = (
            "session.run_tool('Keep longer lines', {'length': 30.0}, selected=0)"
        )
        at = source.index(statement)
        assert source[at - 1].startswith("#")
        assert "add_tool" in source[at - 1]
        assert "'Keep longer lines'" in source[at - 1]
        compile("\n".join(source), "script", "exec")


def edge_image() -> NDArray[np.uint8]:
    """Draw a step edge with a half-bright row, so its gradient peaks at y = 30.

    :return: A gray image of 120 rows and 160 columns.
    """
    image = np.zeros((120, 160), dtype=np.uint8)
    image[30] = 100
    image[31:] = 200
    return image


def noisy_image() -> NDArray[np.uint8]:
    """Draw two bars on black above a field of faint noise.

    :return: A gray image; the bars' upper edges are at y = 19.5 and y = 39.5.
    """
    image = np.zeros((120, 160), dtype=np.uint8)
    image[20:30, 20:140] = 200
    image[40:50, 20:140] = 100
    noise = np.random.default_rng(1).integers(0, 20, (50, 160))
    image[60:110] = noise.astype(np.uint8)
    return image


def placed(
    image: NDArray[np.uint8], rows: list[list[float]], detector: str = "LsdCC"
) -> Session:
    """Open a session on an image that holds just these lines.

    :param image: The image.
    :param rows: x1, y1, x2, y2, normal_x and normal_y per line.
    :param detector: The session's detector.
    """
    session = Session(detector)
    session.load_image(image)
    session.detect()

    class Place(Returns):
        name = "Place"

    session.add_tool(Place(lambda view: Lines(np.reshape(rows, (-1, 6)))))
    session.run_tool("Place")
    return session


def no_layer(name: str) -> NDArray[np.generic]:
    """Fail a tool that reads a layer of the detector."""
    raise AssertionError(name)


class TestOptimizePosition:
    """Lines are moved to the highest gradient near them."""

    NAME = "Optimize position"

    def test_a_line_beside_an_edge_comes_to_lie_on_it(self) -> None:
        session = placed(edge_image(), [[40, 31, 120, 31, 0, 1]])
        session.run_tool(self.NAME, {"shift": 2.0})
        (line,) = lines_of(session)
        np.testing.assert_allclose(line, [40, 30, 120, 30, 0, 1], atol=0.1)
        assert session.steps[-1] == self.NAME

    def test_the_direction_and_the_side_of_a_line_stay(self) -> None:
        session = placed(edge_image(), [[120, 29, 40, 29, 0, 1]])
        session.run_tool(self.NAME, {"shift": 2.0})
        (line,) = lines_of(session)
        np.testing.assert_allclose(line, [120, 30, 40, 30, 0, 1], atol=0.1)

    def test_the_search_methods_are_those_of_the_build(self) -> None:
        (info,) = [one for one in Session().tools() if one.name == self.NAME]
        (search,) = [one for one in info.parameters if one.name == "search"]
        if le_algorithm.line_optimizer_has_cppoptlib:
            assert list(search.choices or ()) == ["bfgs", "l-bfgs-b", "cg"]
        else:
            assert list(search.choices or ()) == ["l-bfgs-b"]
        for method in search.choices or ():
            session = placed(edge_image(), [[40, 31, 120, 31, 0, 1]])
            session.run_tool(self.NAME, {"shift": 2.0, "search": method})
            np.testing.assert_allclose(lines_of(session)[0, [1, 3]], 30, atol=0.1)

    def test_a_search_the_build_has_not_is_refused(self) -> None:
        if le_algorithm.line_optimizer_has_cppoptlib:
            pytest.skip("this build has every search method")
        session = placed(edge_image(), [[40, 31, 120, 31, 0, 1]])
        with pytest.raises(AnalyzerError, match="search is one of l-bfgs-b"):
            session.run_tool(self.NAME, {"search": "cg"})

    def test_a_tilted_line_is_turned(self) -> None:
        slope = np.radians(1.0)
        rows = [[40, 30 - 40 * slope, 120, 30 + 40 * slope]]
        session = placed(edge_image(), Lines(rows).lines.tolist())
        session.run_tool(self.NAME, {"shift": 2.0, "rotation": 3.0})
        (line,) = lines_of(session)
        np.testing.assert_allclose(line[[1, 3]], [30, 30], atol=0.1)

    def test_a_range_of_nothing_is_no_step(self) -> None:
        slope = np.radians(17.0)
        rows = [[40.3, 31.7, 40.3 + 70 * np.cos(slope), 31.7 + 70 * np.sin(slope)]]
        session = placed(edge_image(), Lines(rows).lines.tolist())
        session.run_tool(self.NAME, {"shift": 0.0, "rotation": 0.0})
        assert session.steps == ["Place"]

    def test_only_the_selected_line_changes(self) -> None:
        rows = [[40.0, 31, 70, 31, 0, 1], [80.0, 31, 120, 31, 0, 1]]
        session = placed(edge_image(), rows)
        session.run_tool(self.NAME, {"shift": 2.0, "selected_only": True}, selected=1)
        lines = lines_of(session)
        np.testing.assert_array_equal(lines[0], rows[0])
        np.testing.assert_allclose(lines[1], [80, 30, 120, 30, 0, 1], atol=0.1)

    def test_all_lines_change_without_selected_only(self) -> None:
        rows = [[40.0, 31, 70, 31, 0, 1], [80.0, 31, 120, 31, 0, 1]]
        session = placed(edge_image(), rows)
        session.run_tool(self.NAME, {"shift": 2.0}, selected=1)
        np.testing.assert_allclose(lines_of(session)[:, [1, 3]], 30, atol=0.1)

    def test_selected_only_needs_a_selected_line(self) -> None:
        session = placed(edge_image(), [[40, 31, 120, 31, 0, 1]])
        with pytest.raises(AnalyzerError, match="Optimize position.*selected"):
            session.run_tool(self.NAME, {"selected_only": True})

    def test_bicubic_finds_the_edge_too(self) -> None:
        session = placed(edge_image(), [[40, 31, 120, 31, 0, 1]])
        session.run_tool(self.NAME, {"shift": 2.0, "interpolation": "bicubic"})
        np.testing.assert_allclose(lines_of(session)[0, [1, 3]], 30, atol=0.1)

    @pytest.mark.parametrize("interpolation", ["nearest", "nearest_round"])
    def test_the_nearest_interpolations_keep_within_the_shift(
        self, interpolation: str
    ) -> None:
        session = placed(edge_image(), [[40, 31, 120, 31, 0, 1]])
        session.run_tool(self.NAME, {"shift": 2.0, "interpolation": interpolation})
        assert (np.abs(lines_of(session)[0, [1, 3]] - 31) <= 2).all()

    def test_the_linear_magnitude_is_maximized(self) -> None:
        # along the line, 48 pixels of a step of 200 at y 29.5 and 72 of one
        # of 150 at y 33.5: the longer one wins by the magnitude, the higher one
        # by its square
        image = np.zeros((120, 160), dtype=np.uint8)
        image[30:, 40:88] = 200
        image[34:, 88:] = 150
        session = placed(image, [[40, 32, 159, 32, 0, -1]])
        session.run_tool(self.NAME, {"shift": 3.0, "rotation": 0.0})
        np.testing.assert_allclose(lines_of(session)[0, [1, 3]], 33.5, atol=0.6)

    @pytest.mark.parametrize(
        "values",
        [
            {"points": 20},
            {"step": 3.0},
            {"fast": True},
            {"stop": "gradient", "stop_delta": 1e-9, "max_iterations": 50},
        ],
    )
    def test_each_setting_still_finds_the_edge(self, values: dict[str, object]) -> None:
        session = placed(edge_image(), [[40, 31, 120, 31, 0, 1]])
        session.run_tool(self.NAME, {"shift": 2.0, **values})
        np.testing.assert_allclose(lines_of(session)[0, [1, 3]], 30, atol=0.1)

    def test_the_detectors_magnitude_is_read_on_request(self) -> None:
        session = detected()
        before = lines_of(session)
        session.run_tool(self.NAME, {"source": "mag", "shift": 2.0})
        assert lines_of(session).shape == before.shape

    @pytest.mark.parametrize(("size", "reach"), [(3, 45.0), (5, 26.56505117707799)])
    def test_the_rotation_follows_the_gradient_kernel(
        self, size: int, reach: float
    ) -> None:
        slope = np.radians(30.0)
        rows = Lines([[60, 30 - 20 * slope, 100, 30 + 20 * slope]]).lines
        (tool,) = [t for t in Session()._tools.values() if t.name == self.NAME]
        results = []
        for values in ({"auto_rotation": True}, {"rotation": reach}):
            run = copy.copy(tool)
            vars(run).update(shift=2.0, **values)
            kernel = {"grad_kernel_size": size}
            view = ToolView(rows, edge_image(), None, no_layer, parameters=kernel)
            result = run.run(view)
            assert isinstance(result, Lines)
            results.append(result.lines)
        np.testing.assert_array_equal(results[0], results[1])

    def test_the_rotation_needs_a_gradient_kernel(self) -> None:
        session = placed(edge_image(), [[40, 31, 120, 31, 0, 1]], "LsdEL SQF Odd")
        with pytest.raises(AnalyzerError, match="no gradient kernel size"):
            session.run_tool(self.NAME, {"auto_rotation": True})

    def test_no_layer_of_the_detector_is_read(self) -> None:
        rows = np.array([[40.0, 31, 120, 31, 0, 1]])
        view = ToolView(rows, edge_image(), None, no_layer, ("mag",))
        (tool,) = [t for t in Session()._tools.values() if t.name == self.NAME]
        run = copy.copy(tool)
        vars(run)["shift"] = 2.0
        result = run.run(view)
        assert isinstance(result, Lines)
        np.testing.assert_allclose(result.lines[0, [1, 3]], 30, atol=0.1)


class TestJoinBrokenLines:
    """Pieces of one line become one."""

    NAME = "Join broken lines"

    def test_two_pieces_of_one_edge(self) -> None:
        # the last line runs against its normal's direction and stays as it is
        other = [100.0, 80, 20, 80, 0, 1]
        rows = [[20.0, 30, 60, 30, 0, 1], [63.0, 30, 100, 30, 0, 1], other]
        session = placed(edge_image(), rows)
        session.run_tool(self.NAME)
        lines = lines_of(session)
        assert len(lines) == 2
        assert sorted(lines[0, [0, 2]]) == [20, 100]
        np.testing.assert_allclose(lines[0, [1, 3]], 30)
        np.testing.assert_allclose(lines[0, 4:], [0, 1], atol=1e-12)
        np.testing.assert_array_equal(lines[1], other)

    def test_nothing_to_join_is_no_step(self) -> None:
        rows = [[100.0, 30, 20, 30, 0, 1], [20.0, 80, 100, 80, 0, 1]]
        session = placed(edge_image(), rows)
        session.run_tool(self.NAME)
        assert session.steps == ["Place"]

    def test_the_pieces_may_be_averaged(self) -> None:
        rows = [[20.0, 30, 100, 30, 0, 1], [20.0, 32, 100, 32, 0, 1]]
        session = placed(edge_image(), rows)
        session.run_tool(self.NAME, {"merge": "average"})
        (line,) = lines_of(session)
        np.testing.assert_allclose(line[[1, 3]], [31, 31])

    @pytest.mark.parametrize(("y", "bridged"), [(30, True), (100, False)])
    def test_the_gradient_bridges_a_larger_gap(self, y: int, bridged: bool) -> None:
        rows = [[20.0, y, 50, y, 0, 1], [90.0, y, 130, y, 0, 1]]
        session = placed(edge_image(), rows)
        session.run_tool(self.NAME, {"max_dist": 50})
        assert len(lines_of(session)) == 2
        session.run_tool(self.NAME, {"max_dist": 50, "use_gradient": True})
        assert len(lines_of(session)) == (1 if bridged else 2)

    @pytest.mark.parametrize(
        ("step", "values", "bridged"),
        [
            # a step of one gray value has the magnitude 4
            (10, {}, False),
            (20, {}, True),
            (200, {"threshold": 790.0}, True),
            (200, {"threshold": 810.0}, False),
        ],
    )
    @pytest.mark.parametrize("detector", ["LsdCC", "LsdHoughP"])
    def test_the_threshold_is_a_sobel_magnitude(
        self, detector: str, step: int, values: dict[str, float], bridged: bool
    ) -> None:
        image = np.zeros((120, 160), dtype=np.uint8)
        image[30:] = step
        rows = [[20.0, 30, 50, 30, 0, 1], [90.0, 30, 130, 30, 0, 1]]
        session = placed(image, rows, detector)
        session.run_tool(self.NAME, {"max_dist": 50, "use_gradient": True, **values})
        assert len(lines_of(session)) == (1 if bridged else 2)


class TestFilterBySignificance:
    """Lines that noise would give as well go."""

    NAME = "Filter by significance"

    @pytest.mark.parametrize("measure", ["contrast", "orientation"])
    def test_the_noise_line_goes(self, measure: str) -> None:
        edge = [30.0, 20, 130, 20, 0, -1]
        noise = [30.0, 85, 130, 85, 0, -1]
        session = placed(noisy_image(), [noise, edge])
        session.run_tool(self.NAME, {"measure": measure})
        np.testing.assert_array_equal(lines_of(session), [edge])

    @pytest.mark.parametrize("measure", ["contrast", "orientation"])
    def test_the_best_ones_are_kept_in_their_order(self, measure: str) -> None:
        rows = [
            [30.0, 70, 130, 70, 0, -1],
            [30.0, 40, 130, 40, 0, -1],
            [30.0, 85, 130, 85, 0, -1],
            [30.0, 20, 130, 20, 0, -1],
            [30.0, 100, 130, 100, 0, -1],
        ]
        session = placed(noisy_image(), rows)
        session.run_tool(self.NAME, {"measure": measure, "mode": "best", "count": 2})
        np.testing.assert_array_equal(lines_of(session), [rows[1], rows[3]])

    @pytest.mark.parametrize("detector", DETECTORS)
    def test_the_side_of_the_normal_does_not_count(self, detector: str) -> None:
        image = np.zeros((240, 240), dtype=np.uint8)
        image[30:210, 30:210] = 200
        session = Session(detector)
        session.load_image(read_by(detector, image))
        found = session.detect()
        session.run_tool(self.NAME, {"measure": "orientation"})
        if detector not in FAINT:
            np.testing.assert_array_equal(lines_of(session), found)
        session.run_tool("Flip normals")
        flipped = lines_of(session)
        session.run_tool(self.NAME, {"measure": "orientation"})
        np.testing.assert_array_equal(lines_of(session), flipped)
        # every side of the square is there
        middles = (flipped[:, :2] + flipped[:, 2:4]) / 2
        for side in ([30, 120], [210, 120], [120, 30], [120, 210]):
            assert (np.abs(middles - side).max(axis=1) < 5).any()

    def test_more_than_there_are_keeps_all(self) -> None:
        session = placed(noisy_image(), [[30, 85, 130, 85, 0, -1]])
        session.run_tool(self.NAME, {"mode": "best", "count": 9})
        assert session.steps == ["Place"]

    def test_a_high_threshold_leaves_no_line(self) -> None:
        session = placed(noisy_image(), [[30, 20, 130, 20, 0, -1]])
        session.run_tool(self.NAME, {"threshold": 100000.0})
        assert lines_of(session).shape == (0, 6)

    @pytest.mark.parametrize("measure", ["contrast", "orientation"])
    def test_without_the_layers_the_gradient_is_computed(self, measure: str) -> None:
        def unused(name: str) -> NDArray[np.generic]:
            raise AssertionError(name)

        rows = np.array([[30.0, 85, 130, 85, 0, -1], [30.0, 20, 130, 20, 0, -1]])
        view = ToolView(rows, noisy_image(), None, unused)
        (tool,) = [t for t in Session()._tools.values() if t.name == self.NAME]
        run = copy.copy(tool)
        vars(run)["measure"] = measure
        result = run.run(view)
        assert isinstance(result, Lines)
        np.testing.assert_array_equal(result.lines, rows[1:])


class TestBuiltInRuns:
    """What holds for all the built-in optimizers and the filter."""

    @pytest.mark.parametrize("detector", DETECTORS)
    def test_they_run_on_what_every_detector_finds(self, detector: str) -> None:
        session = detected()
        session.load_image(read_by(detector, square_image()))
        session.set_detector(detector)
        session.detect()
        session.run_tool("Optimize position")
        session.run_tool("Join broken lines", {"use_gradient": True})
        session.run_tool("Filter by significance", {"measure": "orientation"})
        session.run_tool("Filter by significance")
        assert np.isfinite(lines_of(session)).all()

    @pytest.mark.parametrize("name", BUILT_IN[2:])
    def test_they_take_no_lines(self, name: str) -> None:
        session = placed(edge_image(), [])
        session.run_tool(name)
        assert lines_of(session).shape == (0, 6)

    @pytest.mark.parametrize(
        ("name", "values"),
        [
            ("Optimize position", {"shift": -1.0}),
            ("Optimize position", {"rotation": 100.0}),
            ("Optimize position", {"interpolation": "cubic"}),
            ("Join broken lines", {"max_dist": 0.0}),
            ("Join broken lines", {"angle_error": 91.0}),
            ("Join broken lines", {"merge": "both"}),
            ("Join broken lines", {"accuracy": 0.0}),
            ("Join broken lines", {"threshold": -1.0}),
            ("Filter by significance", {"count": 0}),
            ("Filter by significance", {"tau": 0.0}),
            ("Filter by significance", {"p": 1.0}),
            ("Filter by significance", {"p": 0.0}),
            ("Filter by significance", {"mode": "worst"}),
        ],
    )
    def test_an_odd_value_is_refused(
        self, name: str, values: dict[str, object]
    ) -> None:
        session = detected()
        (key,) = values
        with pytest.raises(AnalyzerError, match=f"{name}: {key}"):
            session.run_tool(name, values)
        assert session.steps == []

    def test_the_script_repeats_them(self) -> None:
        session = detected()
        session.run_tool("Optimize position")
        session.run_tool("Filter by significance", {"mode": "best", "count": 2})
        source = session.script()
        assert "add_tool" not in source
        source = source.replace("Path(IMAGE).read_bytes()", "IMAGE")
        source = source.replace('IMAGE = "path/to/image"', "IMAGE = image")
        scope: dict[str, Any] = {"image": square_image()}
        exec(compile(source, "script", "exec"), scope)
        np.testing.assert_array_equal(scope["session"].lines, session.lines)


#: The guide of the page for each built-in tool that has values.
_GUIDES = {
    "Optimize position": "optimize-position",
    "Join broken lines": "join-lines",
    "Filter by significance": "significance",
}


def _stated(value: object) -> str:
    """Write a default as the guides do."""
    if isinstance(value, bool):
        return "on" if value else "off"
    if isinstance(value, str):
        return f"`{value}`"
    if value == 1e-7:
        return "1e-7"
    return f"{value:g}"


class TestGuides:
    @pytest.mark.parametrize(("name", "guide"), _GUIDES.items())
    def test_it_states_every_value_and_its_default(self, name: str, guide: str) -> None:
        path = Path(__file__).parents[1] / "web" / "guides" / f"{guide}.md"
        text = path.read_text(encoding="utf-8")
        tool = next(tool for tool in Session().tools() if tool.name == name)
        rows = [
            [cell.strip() for cell in line.strip("|").split("|")]
            for line in text[text.index("## Values") :].splitlines()
            if line.startswith("| `")
        ]

        stated = {row[0].strip("`"): row[1] for row in rows}

        assert stated == {
            value.name: _stated(value.default) for value in tool.parameters
        }


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
