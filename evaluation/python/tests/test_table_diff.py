"""Tests for the comparison of two tables of the thesis programs."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
from evaluation.python.tools.table_diff import compare, read


def test_rows_are_matched_by_their_keys_and_values_by_column(tmp_path: Path) -> None:
    (tmp_path / "a.csv").write_text("Sigma;Low;Gain\n0.6;0.010;12.5%\n1.0;0.010;1\n")
    (tmp_path / "b.csv").write_text("Sigma;Low;Extra;Gain\n0.6;0.01;7;12.0\n")
    found = compare(
        read(tmp_path / "a.csv", keys=2), read(tmp_path / "b.csv", keys=2), 0.5
    )
    assert (found.values, found.within) == (1, 1)
    assert found.largest == pytest.approx(0.5)
    assert (found.only_first, found.only_second) == (1, 0)


def test_a_cell_that_is_no_number_is_an_error(tmp_path: Path) -> None:
    (tmp_path / "a.csv").write_text("Method;Low;High\nSobel;broken;0.2\n")
    with pytest.raises(ValueError, match="row Sobel, column Low"):
        read(tmp_path / "a.csv")


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
