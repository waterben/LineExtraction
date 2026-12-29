"""Tests of the stereo report on a drawn pair with a known disparity."""

from __future__ import annotations

import sys
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest

from PIL import Image, ImageDraw

from evaluation.python.tools import stereo_lines_report as report

#: The disparity of the whole drawn scene in pixels.
_SHIFT = 12


@pytest.fixture(scope="module")
def scenes(tmp_path_factory: pytest.TempPathFactory) -> list[Path]:
    """One scene folder: quadrilaterals seen by a rectified pair."""
    root = tmp_path_factory.mktemp("mdb")
    scene = root / "Drawn"
    scene.mkdir()
    image = Image.new("L", (320, 240), 40)
    draw = ImageDraw.Draw(image)
    draw.polygon([(50, 30), (130, 50), (110, 180), (40, 150)], fill=220)
    draw.polygon([(180, 60), (280, 40), (260, 200), (200, 170)], fill=130)
    image.save(scene / "im0.png")
    # what the right camera sees lies further left by the disparity
    right = np.roll(np.asarray(image), -_SHIFT, axis=1)
    Image.fromarray(right).save(scene / "im1.png")
    camera = "[400 0 160; 0 400 120; 0 0 1]"
    (scene / "calib.txt").write_text(
        f"cam0={camera}\ncam1={camera}\ndoffs=0\nbaseline=100\nwidth=320\nheight=240\n",
        encoding="utf-8",
    )
    with (scene / "disp0GT.pfm").open("wb") as file:
        file.write(b"Pf\n320 240\n-1\n")
        file.write(np.full((240, 320), _SHIFT, "<f4").tobytes())
    return [scene]


def test_the_matchers_find_the_drawn_lines(scenes: list[Path]) -> None:
    """Every match of the drawn pair is right, and its depth is that of the scene."""
    rows, count = report.measure(
        scenes, scenes[0].parent, {"stereo": report.Setting("stereo")}
    )
    row = rows["stereo"]
    assert count == row.scenes == 1
    assert row.matches > 0
    assert row.correct == row.matches
    assert np.median(row.errors) < 0.02
    assert "| `stereo` |" in report.table(rows, count)


@pytest.mark.parametrize(
    ("write", "rows"),
    [
        (report.defaults_table, len(report._VARIATIONS)),
        (report.min_angle_table, len(report._MIN_ANGLES)),
    ],
)
def test_the_tables_of_variations(
    scenes: list[Path], write: Callable[[list[Path], Path, str], str], rows: int
) -> None:
    """Each table has a row per variation under its two header lines."""
    text = write(scenes, scenes[0].parent, "LsdCC")
    assert len(text.strip().splitlines()) == 2 + rows


def test_the_table_of_the_helper(scenes: list[Path]) -> None:
    """``reconstruct_lines_stereo`` is scored like the matchers."""
    header, _, *rows = report.helper_table(scenes, scenes[0].parent).splitlines()
    assert header == "| Ratio test | Matches | Correct | 3D lines |"
    assert len(rows) == 2
    off = [cell.strip() for cell in rows[0].split("|")[1:-1]]
    assert off[0] == "off"
    assert int(off[1]) > 0
    assert off[2] == "100 %"
    assert int(off[3]) > 0


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
