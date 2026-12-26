"""State of one Line Analyzer session, usable from a script.

The package needs ``numpy``, ``Pillow`` and the ``lsfm`` bindings alone.

Usage::

    from lsfm_analyzer import Session

    session = Session()
    session.load_image(image_file_bytes)
    session.apply_preset("balanced")
    session.set_parameters({"edge_min_pixels": 20})
    lines = session.detect()  # (n, 6): x1, y1, x2, y2, normal_x, normal_y
    shown = session.layer_image("mag")  # 8 bit, shown.lowest to shown.highest

A front end asks the same through :class:`RequestHandler`, a header and binary
buffers in and out.
"""

from __future__ import annotations

from lsfm_analyzer.protocol import RequestHandler
from lsfm_analyzer.session import (
    DETECTORS,
    PRESETS,
    AnalyzerError,
    Layer,
    LayerImage,
    Parameter,
    Preprocessing,
    Session,
)

__all__ = [
    "DETECTORS",
    "PRESETS",
    "AnalyzerError",
    "Layer",
    "LayerImage",
    "Parameter",
    "Preprocessing",
    "RequestHandler",
    "Session",
]
