"""Tests of the texts the results are saved as."""

from __future__ import annotations

import math
import sys

import numpy as np
import pytest

from lsfm_analyzer.export import comparison_latex, lines_csv, number_text


@pytest.mark.parametrize(
    ("value", "text"),
    [
        (0.0, "0"),
        (-0.0, "0"),
        (5.0, "5"),
        (-12.5, "-12.5"),
        (1234567.0, "1234567"),
        (0.1 + 0.2, "0.30000000000000004"),
        (1e-6, "0.000001"),
        (1.5e-7, "1.5e-7"),
        (1e-7, "1e-7"),
        (1e20, "100000000000000000000"),
        (1e21, "1e+21"),
        (-2.5e22, "-2.5e+22"),
        (math.nan, "NaN"),
        (math.inf, "Infinity"),
        (-math.inf, "-Infinity"),
    ],
)
def test_a_number_is_written_as_the_page_always_has(value: float, text: str) -> None:
    assert number_text(value) == text


def test_lines_are_a_header_and_a_row_each() -> None:
    lines = np.array([[1, 2.5, 3, 4, 0, 1], [1e-7, 0, 5, 5, -1, 0]], dtype=np.float64)
    assert lines_csv(lines) == (
        "x1,y1,x2,y2,normal_x,normal_y\n1,2.5,3,4,0,1\n1e-7,0,5,5,-1,0\n"
    )
    assert lines_csv(np.empty((0, 6))) == "x1,y1,x2,y2,normal_x,normal_y\n"


def _matches(errors: list[float]) -> tuple[np.ndarray, np.ndarray]:
    values = np.zeros((len(errors), 5))
    values[:, 0] = errors
    lines = np.tile([0.0, 0.0, 3.0, 4.0, 0.0, 1.0], (len(errors), 1))
    return values, lines


def test_two_sets_of_matches_are_three_tables() -> None:
    text = comparison_latex(*_matches([100000.5]), *_matches([0.25]))
    assert text.startswith(
        "\\begin{table}\n\t\\caption{Previous Line Information}\n"
        "\t\\begin{tabular}{|c|c|c|c|c|c|c||c|}\n\t\\hline\n"
        "\t\t\\textbf{Nr.} & \\textbf{angle}"
    )
    # six digits, a tie away from zero, as the page rounded
    assert "\t\t1\t&\t$0$\t&\t$5$\t&\t$0$\t&\t$0$\t&\t$3$\t&\t$4$\t&\t$100001$" in text
    assert "\\caption{Percentage Variance}" in text
    assert "\t&\t$0.25$\t&\t$99.9998$\t\\\\" in text


def test_sets_of_another_size_have_no_changes_of_the_errors() -> None:
    text = comparison_latex(*_matches([1.0]), *_matches([1.0, 2.0]))
    assert text.count("\\begin{table}") == 2


def test_an_error_of_zero_has_no_change_in_percent() -> None:
    text = comparison_latex(*_matches([0.0]), *_matches([1.0]))
    assert "\t&\t--\t\\\\" in text


def test_a_name_with_markup_is_printed_and_reads_nothing() -> None:
    text = comparison_latex(*_matches([]), *_matches([]), "\\input{x}_%\n")
    assert "Information: \\textbackslash{}input\\{x\\}\\_\\% }" in text


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
