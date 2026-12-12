"""The line-coverage gate for the C++ packages under the C++ roots.

Reads the combined LCOV report `bazel coverage --combined_report=lcov`
writes, and holds each package's line coverage to its floor in
tools/cpp/coverage-floors.txt, one `<package directory> <percent>` per line,
such as `native/lineextraction 100`:

- a package below its floor fails;
- a package a whole point or more above it fails too, asking for the floor
  to be raised, so the file keeps meaning something (never at 100);
- a package with sources and no floor fails, and so does a floor with no
  package;
- a source file (`.c`, `.cc`, `.cpp`) the report never mentions fails: a
  file whose tests stopped running must not pass by being absent. A header
  counts where the report has it; one with no executable line may be left
  out of the report, so its absence is not a failure.

What is measured is a package's library: the files under its `src/` and
`include/`, the package being the directory that holds them, wherever it is
under a root (tools/cpp/roots.txt). Its tests, benchmarks and command-line programs are not, since
the unit tests are not what runs them. Only the per-line `DA:` records are
read; a file the report lists twice is merged line by line.

`check` is pure, so every rule above is a plain unit test. The command line
reads the files:

    python3 -m tools.cpp.coverage_check [--report FILE] [--floors FILE]
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

from tools.cpp import roots as cpp_roots
from tools.cpp import sources

REPORT = Path("bazel-out/_coverage/_coverage_report.dat")
FLOORS = Path("tools/cpp/coverage-floors.txt")
MEASURED = ("src", "include")
SOURCE_SUFFIXES = (".c", ".cc", ".cpp")


@dataclass(frozen=True)
class Package:
    name: str
    covered: int
    lines: int

    @property
    def percent(self) -> float:
        return 100.0 if self.lines == 0 else 100.0 * self.covered / self.lines


def parse_lcov(text: str) -> dict[str, dict[int, int]]:
    """Each source's lines and their hit counts, merged across records."""
    report: dict[str, dict[int, int]] = {}
    current: dict[int, int] | None = None
    for raw in text.splitlines():
        line = raw.strip()
        if line.startswith("SF:"):
            current = report.setdefault(line[3:], {})
        elif line.startswith("DA:") and current is not None:
            number, count = line[3:].split(",")[:2]
            current[int(number)] = max(current.get(int(number), 0), int(count))
        elif line == "end_of_record":
            current = None
    return report


def parse_floors(text: str) -> dict[str, int]:
    floors: dict[str, int] = {}
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if line:
            name, floor = line.split()
            floors[name] = int(floor)
    return floors


def package_of(path: str, roots: Sequence[str]) -> str | None:
    """The package directory of a measured source under a root -- the part
    of its path before its first `src/` or `include/` -- None for anything
    else."""
    root = cpp_roots.root_of(path, roots)
    if root is None:
        return None
    parts = path[len(root) + 1 :].split("/")
    for index, part in enumerate(parts[:-1]):
        if part in MEASURED:
            return "/".join([root, *parts[:index]])
    return None


def check(
    report: Mapping[str, Mapping[int, int]],
    floors: Mapping[str, int],
    measured: Iterable[str],
    roots: Sequence[str],
) -> tuple[list[Package], list[str]]:
    """The packages' coverage, and every rule the report breaks."""
    problems: list[str] = []
    expected = {path for path in measured if package_of(path, roots)}
    for path in sorted(
        p for p in expected - set(report) if p.endswith(SOURCE_SUFFIXES)
    ):
        problems.append(f"{path} is in no coverage record; do its tests still run?")
    totals: dict[str, list[int]] = {}
    for path in sorted(expected):
        name = package_of(path, roots)
        assert name is not None
        hits = report.get(path, {})
        total = totals.setdefault(name, [0, 0])
        total[0] += sum(1 for count in hits.values() if count > 0)
        total[1] += len(hits)
    packages = [Package(n, c, t) for n, (c, t) in sorted(totals.items())]
    for package in packages:
        floor = floors.get(package.name)
        if floor is None:
            problems.append(f"{package.name} has no floor in {FLOORS}")
        elif package.percent < floor:
            problems.append(
                f"{package.name} covers {package.percent:.1f}% of its lines, "
                f"below its floor of {floor}%"
            )
        elif floor < 100 and package.percent >= floor + 1:
            problems.append(
                f"{package.name} covers {package.percent:.1f}%; "
                f"raise its floor from {floor} to {int(package.percent)}"
            )
    for name in sorted(set(floors) - set(totals)):
        problems.append(f"{FLOORS} has a floor for {name}, which has no sources")
    return packages, problems


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("--report", type=Path, default=REPORT)
    parser.add_argument("--floors", type=Path, default=FLOORS)
    args = parser.parse_args(argv)
    if not args.report.is_file():
        print(f"coverage_check: no report at {args.report}; run `make coverage-cpp`")
        return 2
    report = parse_lcov(args.report.read_text(encoding="utf-8"))
    floors = parse_floors(args.floors.read_text(encoding="utf-8"))
    roots = cpp_roots.read()
    candidates, exclusions = sources.candidates(), sources.exclusions()
    measured = [
        path
        for root in roots
        for path in sources.files("cpp", candidates, exclusions, root)
    ]
    packages, problems = check(report, floors, measured, roots)
    for package in packages:
        print(
            f"  {package.name:<40} {package.percent:6.1f}%  ({package.covered}/{package.lines})"
        )
    for problem in problems:
        print(f"FAIL: {problem}")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
