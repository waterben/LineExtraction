"""State of one Line Analyzer session, usable from a script.

The package needs ``numpy``, ``Pillow`` and the ``lsfm`` bindings alone.

Usage::

    from lsfm_analyzer import Session

    session = Session()
    session.load_image(image_file_bytes)
    session.apply_preset("balanced")
    session.set_parameters({"edge_min_pixels": 20})
    lines = session.detect()  # (n, 6): x1, y1, x2, y2, normal_x, normal_y
"""

from __future__ import annotations

from lsfm_analyzer.session import (
    DETECTORS,
    PRESETS,
    AnalyzerError,
    Parameter,
    Preprocessing,
    Session,
)

__all__ = [
    "DETECTORS",
    "PRESETS",
    "AnalyzerError",
    "Parameter",
    "Preprocessing",
    "Session",
]
