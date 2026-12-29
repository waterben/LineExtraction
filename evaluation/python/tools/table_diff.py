#!/usr/bin/env python3
"""Say how far two tables of the thesis programs are apart.

The programs of ``evaluation/thesis`` write tables with a row per method or
setting, separated by ``;``. Rows are matched by their leading key columns and
values by their column's name, so the order of neither matters.

Usage::

    bazel run //evaluation/python:table_diff -- \\
        thesis/phase_error.csv zbook-2026-12-29/phase_error.csv --within 0.001

Output: how many values the two tables share, how many of them are within the
tolerance, the largest difference, and the rows only one table has.
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

#: A row's key to its values by column name.
Table = dict[tuple[str, ...], dict[str, float]]


@dataclass(frozen=True)
class Difference:
    """What two tables have in common, and how far apart it is."""

    values: int
    within: int
    largest: float
    where: str
    only_first: int
    only_second: int


def _number(text: str) -> float | None:
    try:
        return float(text.strip().rstrip("%").removesuffix("ms"))
    except ValueError:
        return None


def read(path: Path, keys: int = 1) -> Table:
    """Read a ``;`` separated table, its first ``keys`` columns naming a row.

    Raises ``ValueError`` for a cell of a named column that is neither empty nor
    a number, so that a broken table is not compared as if it were complete.
    """
    with path.open(newline="", encoding="utf-8-sig") as handle:
        rows = [row for row in csv.reader(handle, delimiter=";") if row]
    header = [name.strip() for name in rows[0]]
    table: Table = {}
    for row in rows[1:]:
        key = tuple(
            str(number) if (number := _number(cell)) is not None else cell.strip()
            for cell in row[:keys]
        )
        values: dict[str, float] = {}
        for name, cell in zip(header[keys:], row[keys:]):
            if not name or not cell.strip():
                continue
            value = _number(cell)
            if value is None:
                raise ValueError(
                    f"{path}: row {' '.join(key)}, column {name}: "
                    f"{cell.strip()!r} is not a number"
                )
            values[name] = value
        table[key] = values
    return table


def compare(first: Table, second: Table, within: float) -> Difference:
    """Compare the values that both tables have."""
    values = close = 0
    largest, where = 0.0, ""
    for key, row in first.items():
        for name, value in row.items():
            if name not in second.get(key, {}):
                continue
            values += 1
            distance = abs(value - second[key][name])
            # the slack keeps a difference of exactly the tolerance within it
            close += distance <= within + 1e-9
            if distance > largest:
                largest, where = distance, f"{' '.join(key)}, {name}"
    return Difference(
        values,
        close,
        largest,
        where,
        len(first.keys() - second.keys()),
        len(second.keys() - first.keys()),
    )


def main(argv: Sequence[str] | None = None) -> int:
    """Print the comparison of two tables."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("first", type=Path)
    parser.add_argument("second", type=Path)
    parser.add_argument("--keys", type=int, default=1, help="columns naming a row")
    parser.add_argument("--within", type=float, default=0.01)
    args = parser.parse_args(argv)

    # bazel run starts in the runfiles; relative paths are the caller's
    base = Path(os.environ.get("BUILD_WORKING_DIRECTORY", "."))
    found = compare(
        read(base / args.first, args.keys),
        read(base / args.second, args.keys),
        args.within,
    )
    print(
        f"{found.within} of {found.values} values within {args.within:g}; "
        f"largest difference {found.largest:.4g} ({found.where}); "
        f"rows only in the first {found.only_first}, "
        f"only in the second {found.only_second}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
