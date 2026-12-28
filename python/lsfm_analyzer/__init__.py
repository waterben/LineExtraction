"""State of one Line Analyzer session, usable from a script.

The package needs ``numpy``, ``Pillow`` and the ``lsfm`` bindings alone.

Usage::

    from lsfm_analyzer import Session

    session = Session()
    session.load_image(image_file_bytes)
    session.apply_preset("balanced")
    session.apply_profile(detail=70)  # or the values suggest_profile() gives
    session.set_parameters({"edge_min_pixels": 20})
    lines = session.detect()  # (n, 6): x1, y1, x2, y2, normal_x, normal_y
    shown = session.layer_image("mag")  # 8 bit, shown.lowest to shown.highest
    session.move_line(0, shift=1.5, rotate=2.0)  # a step that undo() takes back
    session.set_line(1, 10.0, 10.0, 90.0, 12.0)
    session.undo()
    session.run_tool("Flip normals")  # a Tool, built in or added with add_tool
    add_installed_tools(session)  # those of installed packages
    session.tool_results  # tables, plots, pictures and marks the tools show
    print(session.script())  # Python that repeats the session
    session.load_ground_truth(csv_file_bytes)  # to measure the lines against
    scores = session.evaluate()  # precision, recall, and each line's partner
    found = session.match_ground_truth()  # found.pairs and found.values

A front end asks the same through :class:`RequestHandler`, a header and binary
buffers in and out.
"""

from __future__ import annotations

from lsfm_analyzer.installed import add_installed_tools
from lsfm_analyzer.protocol import RequestHandler
from lsfm_analyzer.results import Marks, Picture, Plot, Series, Table, ToolResult
from lsfm_analyzer.session import (
    DETECTORS,
    PRESETS,
    AnalyzerError,
    Change,
    Evaluation,
    Layer,
    LayerImage,
    Matches,
    Parameter,
    Preprocessing,
    ProfileSuggestion,
    QualitySurface,
    Session,
)
from lsfm_analyzer.tools import (
    Choice,
    Flag,
    Integer,
    Lines,
    Number,
    Tool,
    ToolInfo,
    ToolParameter,
    ToolView,
)

__all__ = [
    "DETECTORS",
    "PRESETS",
    "AnalyzerError",
    "Change",
    "Choice",
    "Evaluation",
    "Flag",
    "Integer",
    "Layer",
    "LayerImage",
    "Lines",
    "Marks",
    "Matches",
    "Number",
    "Parameter",
    "Picture",
    "Plot",
    "Preprocessing",
    "ProfileSuggestion",
    "QualitySurface",
    "RequestHandler",
    "Series",
    "Session",
    "Table",
    "Tool",
    "ToolInfo",
    "ToolParameter",
    "ToolResult",
    "ToolView",
    "add_installed_tools",
]
