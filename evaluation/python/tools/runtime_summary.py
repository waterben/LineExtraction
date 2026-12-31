#!/usr/bin/env python3
"""Average the run times of ``eval_performance`` and set them beside other ones.

``eval_performance`` writes one CSV file per benchmark, with a row per method and
the mean time of every image. ``summarize`` averages those means per data set.
``compare`` sets such tables beside an earlier one and prints what differs, and
``builds`` prints the times of several builds side by side, both for
``docs/results/thesis-runtime.md``. ``test_runtime_summary.py`` holds the report to
the tables these print.

Usage::

    bazel run //evaluation/python:runtime_summary -- \\
        summarize results/performance --out runtime-per-dataset.csv
    bazel run //evaluation/python:runtime_summary -- \\
        compare thesis-runtime.csv runtime-per-dataset.csv
    bazel run //evaluation/python:runtime_summary -- builds runtime-per-build.csv
"""

from __future__ import annotations

import argparse
import csv
import os
import re
import statistics
import sys
from collections.abc import Mapping, Sequence
from pathlib import Path

#: The data sets a table has a column of. Every image outside Middlebury counts
#: as BSDS500.
SETS = ("BSDS500", "MDB-Q", "MDB-H", "MDB-F")

#: A ratio of the two times outside these bounds is listed by ``compare``.
SAME = (0.75, 1.33)

#: The columns ``builds`` prints: a build of the CSV file and its title.
BUILDS = {
    "thesis CMake": "Thesis code, CMake",
    "thesis Bazel": "Thesis code, Bazel",
    "thesis with fixes": "Thesis code with the fix",
    "today release": "Today, release",
    "today safe": "Today, safe",
    "before": "Before",
    "after": "After",
}

#: The methods ``builds`` prints.
BUILD_METHODS = (
    "LSqr",
    "ALSqr",
    "PLSqr",
    "PALSqr",
    "Ramer",
    "RegressionFit",
    "EigenFit",
    "NFA Binom",
)

#: (benchmark, method) to the mean time in ms of each data set.
Table = dict[tuple[str, str], dict[str, float]]


def _image(title: str) -> str:
    """The image of a column title such as ``mean:MDB-Q_Adirondack.png (0.4 MP)``."""
    return re.sub(r"^mean:| \([\d.]+ MP\)$", "", title)


def summarize(
    folder: Path, skip: frozenset[tuple[str, str, str]] = frozenset()
) -> Table:
    """Average the images' means of every CSV file of ``eval_performance``.

    :param folder: The folder with one CSV file per benchmark.
    :param skip: ``(benchmark, method, image)`` of single values to leave out.
    """
    table: Table = {}
    for path in sorted(folder.glob("*.csv")):
        with path.open(newline="") as handle:
            rows = list(csv.reader(handle, delimiter=";"))
        columns = [
            (index, _image(title))
            for index, title in enumerate(rows[0])
            if title.startswith("mean:") and _image(title) != "TOTAL"
        ]
        for row in rows[1:]:
            values: dict[str, list[float]] = {}
            for index, image in columns:
                if index >= len(row) or not row[index]:
                    continue
                if (path.stem, row[0], image) in skip:
                    continue
                data_set = image[:5] if image.startswith("MDB-") else "BSDS500"
                values.setdefault(data_set, []).append(float(row[index]))
            table[path.stem, row[0]] = {
                name: statistics.fmean(found) for name, found in values.items()
            }
    return table


def write(table: Table, path: Path) -> None:
    """Write a table as CSV, a row per method."""
    with path.open("w", newline="") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(["benchmark", "method", *SETS])
        for (benchmark, method), values in table.items():
            cells = [f"{values[s]:.3f}" if s in values else "" for s in SETS]
            writer.writerow([benchmark, method, *cells])


def read(path: Path) -> Table:
    """Read a table that :func:`write` wrote."""
    with path.open(newline="") as handle:
        return {
            (row["benchmark"], row["method"]): {
                name: float(row[name]) for name in SETS if row.get(name)
            }
            for row in csv.DictReader(handle)
        }


def ratios(before: Table, after: Table) -> Mapping[tuple[str, str], float]:
    """The median over the data sets of ``after / before``, for shared methods."""
    out = {}
    for key, old in before.items():
        new = after.get(key, {})
        found = [new[s] / old[s] for s in SETS if old.get(s) and s in new]
        if found:
            out[key] = statistics.median(found)
    return out


def report(before: Table, after: Table) -> str:
    """The two Markdown tables of the report: per benchmark, then what differs."""
    found = ratios(before, after)
    groups: dict[str, list[float]] = {}
    for (benchmark, _), ratio in found.items():
        groups.setdefault(benchmark, []).append(ratio)
    lines = [
        "| Benchmark | Methods | Median now / thesis | Least | Most |",
        "|---|---:|---:|---:|---:|",
    ]
    lines += [
        f"| {name} | {len(all_)} | {statistics.median(all_):.2f} "
        f"| {min(all_):.2f} | {max(all_):.2f} |"
        for name, all_ in groups.items()
    ]
    lines += [
        "",
        "| Benchmark | Method | "
        + " | ".join(f"{s} thesis → now" for s in SETS)
        + " |",
        "|---|---|" + "---:|" * len(SETS),
    ]
    for (benchmark, method), ratio in found.items():
        if SAME[0] <= ratio <= SAME[1]:
            continue
        old, new = before[benchmark, method], after[benchmark, method]
        cells = [
            f"{old[s]:.3f} → {new[s]:.3f}" if s in old and s in new else ""
            for s in SETS
        ]
        lines.append(f"| {benchmark} | {method} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def builds(path: Path) -> str:
    """The Markdown table of the builds in a CSV file, as BSDS500 / MDB-Q.

    It has a column for each build of :data:`BUILDS` in the file, and a row for each
    method of :data:`BUILD_METHODS` in it.
    """
    with path.open(newline="") as handle:
        cells = {
            (row["build"], row["method"]): f"{float(row['BSDS500']):.3f}"
            f" / {float(row['MDB-Q']):.3f}"
            for row in csv.DictReader(handle)
        }
    columns = [build for build in BUILDS if any(build == b for b, _ in cells)]
    lines = [
        "| Method | " + " | ".join(BUILDS[build] for build in columns) + " |",
        "|---|" + "---:|" * len(columns),
    ]
    lines += [
        f"| {method} | "
        + " | ".join(cells.get((build, method), "has none") for build in columns)
        + " |"
        for method in BUILD_METHODS
        if any(method == m for _, m in cells)
    ]
    return "\n".join(lines)


def _skip(text: str) -> tuple[str, str, str]:
    parts = text.split(":")
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("expected benchmark:method:image")
    return parts[0], parts[1], parts[2]


def main(argv: Sequence[str] | None = None) -> int:
    """Run one of the commands."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    one = commands.add_parser("summarize", help="average per data set")
    one.add_argument("folder", type=Path, help="the CSV files of eval_performance")
    one.add_argument("--out", type=Path, required=True)
    one.add_argument(
        "--skip",
        type=_skip,
        action="append",
        default=[],
        help="benchmark:method:image of a single value to leave out",
    )
    two = commands.add_parser("compare", help="set tables beside an earlier one")
    two.add_argument("before", type=Path)
    two.add_argument(
        "after", type=Path, nargs="+", help="a method in several counts from the last"
    )
    three = commands.add_parser("builds", help="set several builds side by side")
    three.add_argument("table", type=Path, help="a CSV file with a build column")
    args = parser.parse_args(argv)

    # bazel run starts in the runfiles; relative paths are the caller's
    base = Path(os.environ.get("BUILD_WORKING_DIRECTORY", "."))
    if args.command == "summarize":
        write(summarize(base / args.folder, frozenset(args.skip)), base / args.out)
    elif args.command == "compare":
        after: Table = {}
        for path in args.after:
            after |= read(base / path)
        print(report(read(base / args.before), after))
    else:
        print(builds(base / args.table))
    return 0


if __name__ == "__main__":
    sys.exit(main())
