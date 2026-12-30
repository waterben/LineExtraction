"""Tests for the run time summary of ``eval_performance``'s CSV files."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
from evaluation.python.tools.runtime_summary import (
    builds,
    main,
    read,
    report,
    summarize,
)

ROOT = Path(__file__).parents[3]
TABLES = ROOT / "evaluation" / "performance" / "tables"
REPORT = ROOT / "docs" / "results" / "thesis-runtime.md"

CSV = (
    "Method;total:a.jpg;mean:a.jpg (0.2 MP);mean:MDB-Q_x.png (0.4 MP);mean:TOTAL\n"
    "Sobel;9;1.0;4.0;2.5\n"
    "Scharr;9;2.0;;2.0\n"
)


@pytest.fixture
def folder(tmp_path: Path) -> Path:
    (tmp_path / "Gradient.csv").write_text(CSV)
    return tmp_path


def test_the_images_are_averaged_per_data_set(folder: Path) -> None:
    table = summarize(folder)
    assert table["Gradient", "Sobel"] == {"BSDS500": 1.0, "MDB-Q": 4.0}
    assert table["Gradient", "Scharr"] == {"BSDS500": 2.0}


def test_a_single_value_can_be_left_out(folder: Path) -> None:
    table = summarize(folder, frozenset({("Gradient", "Sobel", "a.jpg")}))
    assert table["Gradient", "Sobel"] == {"MDB-Q": 4.0}


def test_the_written_table_reads_back(folder: Path, tmp_path: Path) -> None:
    out = tmp_path / "out" / "per-dataset.csv"
    out.parent.mkdir()
    assert main(["summarize", str(folder), "--out", str(out)]) == 0
    assert read(out) == summarize(folder)


def test_the_report_lists_only_what_differs() -> None:
    before = {("LSD", "a"): {"BSDS500": 1.0}, ("LSD", "b"): {"BSDS500": 1.0}}
    after = {("LSD", "a"): {"BSDS500": 1.1}, ("LSD", "b"): {"BSDS500": 3.0}}
    text = report(before, after)
    assert "| LSD | 2 | 2.05 | 1.10 | 3.00 |" in text
    assert "| LSD | b | 1.000 → 3.000 |" in text
    assert "| LSD | a |" not in text


def test_the_report_holds_the_measured_tables() -> None:
    text = REPORT.read_text(encoding="utf-8")
    now = read(TABLES / "zbook-2026-12-30" / "runtime-per-dataset.csv") | read(
        TABLES / "zbook-2026-12-30-release" / "runtime-per-dataset.csv"
    )
    for table in report(read(TABLES / "thesis-runtime.csv"), now).split("\n\n"):
        assert table in text
    assert builds(TABLES / "zbook-2026-12-30-release" / "runtime-per-build.csv") in text


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
