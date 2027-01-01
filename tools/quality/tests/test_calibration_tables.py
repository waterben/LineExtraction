"""The calibration tables of the benchmark README and of the GPU speed report state what their sources hold."""

from __future__ import annotations

import fnmatch
import itertools
import json
import re
from collections.abc import Iterator
from pathlib import Path
from typing import Any, NamedTuple

REPOSITORY = Path(__file__).resolve().parents[3]
BENCHMARKS = REPOSITORY / "evaluation" / "performance"
# A table leaves out the kind of an operation where its section names it.
KINDS = ("", "gradient.", "frequency.")


class Cell(NamedTuple):
    """One "CPU / GPU" cell of a table whose first column is the number of pixels."""

    machine: str
    operation: str
    pixels: int
    times: tuple[float, float]


def cells(readme: str) -> Iterator[Cell]:
    """Yield the cells of every calibration table over image sizes."""
    machine, operations = "", list[str]()
    for line in readme.splitlines():
        if heading := re.match(r"### (\w+):", line):
            machine = heading[1].lower()
        row = [cell.strip() for cell in line.strip("|").split("|")]
        if not line.startswith("|"):
            operations = []
        elif row[0] == "Pixels":
            operations = row[1:]
        elif operations and row[0].isdigit():
            for operation, cell in zip(operations, row[1:], strict=True):
                cpu, gpu = cell.split(" / ")
                yield Cell(machine, operation, int(row[0]), (float(cpu), float(gpu)))


def recorded(machine: str) -> dict[tuple[str, int], list[tuple[float, float]]]:
    """Return the CPU and GPU times of a machine's files by operation and pixels."""
    times: dict[tuple[str, int], list[tuple[float, float]]] = {}
    for path in sorted((BENCHMARKS / "calibration").glob(f"{machine}-*.json")):
        for operation, entry in json.loads(path.read_text())["operations"].items():
            for sample in entry["samples"]:
                times.setdefault((operation, sample["pixels"]), []).append(
                    (sample["cpu_ms"], sample["gpu_ms"])
                )
    return times


def test_every_calibration_cell_is_a_recorded_sample() -> None:
    table = list(cells((BENCHMARKS / "README.md").read_text(encoding="utf-8")))
    files = {machine: recorded(machine) for machine in {cell.machine for cell in table}}
    assert {"edges.sobel.3", "sobel.3", "pc_lgf.4"} <= {
        cell.operation for cell in table
    }

    def is_recorded(cell: Cell) -> bool:
        samples = [
            sample
            for kind in KINDS
            for sample in files[cell.machine].get(
                (kind + cell.operation, cell.pixels), []
            )
        ]
        # The tables round to two digits.
        return any(
            all(abs(a - b) < 0.00501 for a, b in zip(sample, cell.times, strict=True))
            for sample in samples
        )

    assert [cell for cell in table if not is_recorded(cell)] == []


def crossover_tables(readme: str) -> Iterator[tuple[str, dict[str, int]]]:
    """Yield the calibration file linked before each crossover table, and its rows."""
    path, rows = "", dict[str, int]()
    in_table = False
    for line in [*readme.splitlines(), ""]:
        if link := re.search(r"\]\(calibration/([\w.-]+\.json)\)", line):
            path = link[1]
        if line.startswith("| Operation | The GPU wins from |"):
            in_table, rows = True, {}
        elif in_table and not line.startswith("|"):
            in_table = False
            yield path, rows
        elif in_table and (row := re.match(r"\| `([^`]+)` \| (\d+) ", line)):
            assert row[1] not in rows, f"{row[1]} has two rows"
            rows[row[1]] = int(row[2])


def test_every_crossover_table_states_its_file() -> None:
    tables = list(crossover_tables((BENCHMARKS / "README.md").read_text("utf-8")))
    assert tables
    for path, rows in tables:
        entries = json.loads((BENCHMARKS / "calibration" / path).read_text("utf-8"))
        assert rows == {
            operation: entry["min_pixels"]
            for operation, entry in entries["operations"].items()
        }, path


def library_defaults() -> tuple[int, dict[str, int]]:
    """Return the library's default threshold and the operations with one of their own."""
    gpu = REPOSITORY / "libs" / "gpu"
    header = (gpu / "include" / "gpu" / "backend.hpp").read_text(encoding="utf-8")
    source = (gpu / "src" / "backend.cpp").read_text(encoding="utf-8")
    common = re.search(r"kDefaultMinPixels = (\d+);", header)
    own = re.search(r"kOwnMinPixels\[\] = \{(.*?)\n\};", source, re.DOTALL)
    assert common
    assert own
    rows = re.findall(r'\{"([^"]+)", (\d+)\}', own[1])
    return int(common[1]), {operation: int(pixels) for operation, pixels in rows}


def test_the_speed_report_states_the_thresholds_of_its_files() -> None:
    report = (REPOSITORY / "docs" / "results" / "gpu-speed.md").read_text("utf-8")
    pattern = re.search(r"`([\w.-]+\*\.json)`", report)
    assert pattern
    entries: dict[str, list[dict[str, Any]]] = {}
    for path in sorted((BENCHMARKS / "calibration").glob(pattern[1])):
        for operation, entry in json.loads(path.read_text("utf-8"))[
            "operations"
        ].items():
            entries.setdefault(operation, []).append(entry)
    common, own = library_defaults()
    lines = report.splitlines()
    start = lines.index("| Operation | Unit | The GPU wins from | Default |") + 2
    stated = set[str]()
    for line in itertools.takewhile(lambda row: row.startswith("|"), lines[start:]):
        names, _, wins, default = (cell.strip() for cell in line.strip("|").split("|"))
        operations = [
            operation
            for name in re.findall(r"`([^`]+)`", names)
            for operation in entries
            if fnmatch.fnmatchcase(operation, name)
        ]
        assert operations, names
        stated.update(operations)
        found = [entry for operation in operations for entry in entries[operation]]
        low = min(entry["min_pixels"] for entry in found)
        high = max(entry["min_pixels"] for entry in found)
        expected = str(low) if low == high else f"{low} - {high}"
        if wins.endswith(", the smallest measured"):
            smallest = min(
                sample["pixels"] for entry in found for sample in entry["samples"]
            )
            expected = f"{smallest}, the smallest measured"
        assert wins == expected, names
        assert {own.get(operation, common) for operation in operations} == {
            int(default)
        }, names
    assert stated == set(entries)
