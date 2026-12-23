"""Tests of the converter of photo annotations."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pytest

from tools.scripts import convert_ground_truth as convert


def run(
    monkeypatch: pytest.MonkeyPatch, dataset: str, folder: Path
) -> tuple[str, list[float]]:
    """Convert the annotations in a folder and give the only segment."""
    output = folder / "gt.csv"
    options = {"dataset": dataset, "input-dir": folder, "image-dir": folder}
    args = [str(v) for k, value in options.items() for v in (f"--{k}", value)]
    monkeypatch.setattr(sys, "argv", ["convert", *args, "--output", str(output)])
    convert.main()
    header, row = output.read_text().splitlines()
    assert header == "image_name,x1,y1,x2,y2"
    name, *values = row.split(",")
    return name, [float(v) for v in values]


def test_wireframe_counts_from_the_corner_of_the_image(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """The center of the first pixel moves from 0.5 to 0."""
    entry = {"filename": "a.png", "lines": [0.5, 0.5, 100.5, 20.0]}
    (tmp_path / "valid.json").write_text(json.dumps([entry]))
    assert run(monkeypatch, "wireframe", tmp_path) == ("a.png", [0, 0, 100, 19.5])


def test_york_urban_counts_pixels_from_one(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """The center of the first pixel moves from 1 to 0."""
    io = pytest.importorskip("scipy.io")
    (tmp_path / "a.jpg").touch()
    lines = np.array([[1.0, 1.0], [101.0, 20.5]])
    io.savemat(str(tmp_path / "aLinesAndVP.mat"), {"lines": lines})
    assert run(monkeypatch, "york_urban", tmp_path) == ("a.jpg", [0, 0, 100, 19.5])
