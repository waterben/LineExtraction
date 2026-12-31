"""The files a session's results are saved as, CSV and LaTeX.

The front ends save what these write, so a script writes the same files.

Usage::

    Path("lines.csv").write_text(session.csv())
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from decimal import ROUND_HALF_UP, Context, Decimal

import numpy as np
from numpy.typing import NDArray

#: The characters that LaTeX does not print as they are, and what does.
_LATEX_ESCAPES = {
    "\\": "\\textbackslash{}",
    "{": "\\{",
    "}": "\\}",
    "$": "\\$",
    "&": "\\&",
    "#": "\\#",
    "%": "\\%",
    "_": "\\_",
    "^": "\\textasciicircum{}",
    "~": "\\textasciitilde{}",
    "<": "\\textless{}",
    ">": "\\textgreater{}",
    "|": "\\textbar{}",
}

#: Six significant digits, a tie rounded away from zero.
_SIX_DIGITS = Context(prec=6, rounding=ROUND_HALF_UP)


def number_text(value: float) -> str:
    """Write a number with all of its digits, as short as it reads back.

    The form is the one the front end has always saved, JavaScript's: ``5``
    rather than ``5.0``, ``NaN``, ``Infinity``, and an exponent only below
    1e-6 or from 1e21 on.

    :param value: The number.
    :return: The text.
    """
    if math.isnan(value):
        return "NaN"
    if value == 0:
        return "0"
    sign = "-" if value < 0 else ""
    if math.isinf(value):
        return f"{sign}Infinity"
    # repr has the shortest digits that read back as the value
    parts = Decimal(repr(abs(float(value)))).as_tuple()
    exponent = int(parts.exponent)
    point = len(parts.digits) + exponent  # where the decimal point stands
    digits = "".join(map(str, parts.digits)).rstrip("0")
    count = len(digits)
    if count <= point <= 21:
        return f"{sign}{digits}{'0' * (point - count)}"
    if 0 < point <= 21:
        return f"{sign}{digits[:point]}.{digits[point:]}"
    if -6 < point <= 0:
        return f"{sign}0.{'0' * -point}{digits}"
    mantissa = digits if count == 1 else f"{digits[0]}.{digits[1:]}"
    return f"{sign}{mantissa}e{point - 1:+d}"


def lines_csv(lines: NDArray[np.float64]) -> str:
    """Write lines as CSV.

    :param lines: Rows of x1, y1, x2, y2, normal_x and normal_y.
    :return: A header and one row per line.
    """
    rows = ["x1,y1,x2,y2,normal_x,normal_y"]
    rows.extend(",".join(map(number_text, row)) for row in lines.tolist())
    return "".join(f"{row}\n" for row in rows)


def _latex_text(text: str) -> str:
    """Escape a text from a file, so that LaTeX prints it and reads nothing into it."""
    return "".join(
        _LATEX_ESCAPES.get(
            character,
            " " if ord(character) < 32 or ord(character) == 127 else character,
        )
        for character in text
    )


def _latex_number(value: float) -> str:
    """Write a number of six digits for a table."""
    if not math.isfinite(value):
        return "--"
    return f"${number_text(float(_SIX_DIGITS.plus(Decimal(value))))}$"


def _latex_table(
    caption: str,
    columns: str,
    titles: Sequence[str],
    rows: Sequence[Sequence[str]],
) -> str:
    """Write one table of a caption, a specification of columns, titles and rows."""
    head = " & ".join(f"\\textbf{{{title}}}" for title in titles)
    joined = "\t&\t"
    body = "".join(f"\t\t{joined.join(row)}\t\\\\\n\t\t\\hline\n" for row in rows)
    return (
        f"\\begin{{table}}\n\t\\caption{{{caption}}}\n\t\\begin{{tabular}}{{{columns}}}\n"
        f"\t\\hline\n\t\t{head}\t\\\\\n\t\t\\hline\n\t\t\\hline\n"
        f"{body}\t\\end{{tabular}}\n\\end{{table}}\n"
    )


def comparison_latex(
    before_values: NDArray[np.float64],
    before_lines: NDArray[np.float64],
    after_values: NDArray[np.float64],
    after_lines: NDArray[np.float64],
    image: str = "",
) -> str:
    """Write two sets of matches as the Ground Truth Inspector writes them.

    :param before_values: (k, 5), the values of the earlier matches.
    :param before_lines: (k, 6), the line of each of them.
    :param after_values: (m, 5), those of the later matches.
    :param after_lines: (m, 6), their lines.
    :param image: The image's name for the captions, ``""`` for none.
    :return: The table of the earlier matches, that of the later ones and,
        where k is m, the changes of the errors.
    """

    def named(caption: str) -> str:
        return caption if image == "" else f"{caption}: {_latex_text(image)}"

    def rows(
        values: NDArray[np.float64], lines: NDArray[np.float64]
    ) -> list[list[str]]:
        written = []
        pairs = zip(values.tolist(), lines.tolist(), strict=True)
        for at, (value, (x1, y1, x2, y2, normal_x, normal_y)) in enumerate(pairs):
            angle = math.atan2(-normal_x, normal_y) * 180 / math.pi
            length = math.hypot(x2 - x1, y2 - y1)
            numbers = (angle, length, x1, y1, x2, y2, value[0])
            written.append([str(at + 1), *map(_latex_number, numbers)])
        return written

    titles = ["Nr.", "angle", "length", "start\\_x", "start\\_y"]
    titles += ["end\\_x", "end\\_y", "error"]
    tables = [
        _latex_table(named(caption), "|c|c|c|c|c|c|c||c|", titles, rows(*matches))
        for caption, matches in (
            ("Previous Line Information", (before_values, before_lines)),
            ("Optimized Line Information", (after_values, after_lines)),
        )
    ]
    if len(before_values) == len(after_values):
        changes = []
        for at, (old, now) in enumerate(
            zip(before_values[:, 0].tolist(), after_values[:, 0].tolist(), strict=True)
        ):
            gain = (old - now) / old * 100 if old != 0 else math.nan
            changes.append([str(at + 1), *map(_latex_number, (old, now, gain))])
        tables.append(
            _latex_table(
                named("Percentage Variance"),
                "|c|c|c|c|",
                ["Nr.", "Error Prev.", "Error Opti.", "Percent"],
                changes,
            )
        )
    return "".join(tables)
