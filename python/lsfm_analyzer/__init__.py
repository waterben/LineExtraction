"""State of one Line Analyzer session, usable from a script.

The package needs ``numpy``, ``Pillow`` and the ``lsfm`` bindings alone.

Usage::

    from lsfm_analyzer import Session

    session = Session()
    session.load_image(image_file_bytes)
    lines = session.detect()  # (n, 6): x1, y1, x2, y2, normal_x, normal_y
"""

from __future__ import annotations

from lsfm_analyzer.session import (
    DETECTORS,
    AnalyzerError,
    Preprocessing,
    Session,
)

__all__ = ["DETECTORS", "AnalyzerError", "Preprocessing", "Session"]
