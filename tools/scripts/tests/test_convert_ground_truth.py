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


def test_all_york_urban_lines_follow_the_split_of_the_photos(tmp_path: Path) -> None:
    """Photos count from 1 by name; empty and repeated rows are left out."""
    io = pytest.importorskip("scipy.io")
    for number, name in enumerate("abc", start=1):
        (tmp_path / f"{name}.jpg").touch()
        row = [number, 0.0, 9.0, 9.0]
        lines = np.array([row, row, [0.0, 0.0, 0.0, 0.0]])
        io.savemat(str(tmp_path / f"{name}_GND.mat"), {"line_gnd": lines})
    io.savemat(
        str(tmp_path / "ECCV_TrainingAndTestImageNumbers.mat"),
        {"trainingSetIndex": np.array([[3], [1]]), "testSetIndex": np.array([[2]])},
    )

    def photos(split: str) -> list[tuple[str, float]]:
        lines = convert.convert_york_urban_lines(tmp_path, tmp_path, split)
        return [(line.image_name, line.x1) for line in lines]

    assert photos("all") == [("a.jpg", 1), ("b.jpg", 2), ("c.jpg", 3)]
    assert photos("train") == [("c.jpg", 3), ("a.jpg", 1)]
    assert photos("test") == [("b.jpg", 2)]


def test_all_york_urban_lines_move_by_their_own_offset(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """The center of the first pixel moves from 0.7 to 0."""
    io = pytest.importorskip("scipy.io")
    (tmp_path / "a.jpg").touch()
    lines = np.array([[0.7, 0.7, 100.7, 20.2]])
    io.savemat(str(tmp_path / "a_GND.mat"), {"line_gnd": lines})
    assert run(monkeypatch, "york_urban_lines", tmp_path) == (
        "a.jpg",
        [0, 0, 100, 19.5],
    )
