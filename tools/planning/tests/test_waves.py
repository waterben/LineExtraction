"""Which work packages of a change may run at the same time."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.planning import waves

LEAN = """\
## 1. WP-001 Parse

Depends: none
Covers: Rows are parsed
Touches: `tools/a/`

- [ ] 1.1 Parse a row
  - Test: `tools/a/tests/test_a.py::test_row` -- fails today because nothing parses
  - Change: `tools/a/parse.py`
  - Validate: `uv run pytest tools/a/tests/test_a.py`

## 2. WP-002 Report

Depends: none
Covers: Rows are reported
Touches: `tools/b/`

- [ ] 2.1 Report a row
  - Test: `tools/b/tests/test_b.py::test_row` -- fails today because nothing reports
  - Change: `tools/b/report.py`
  - Validate: `uv run pytest tools/b/tests/test_b.py`
"""


def _change(tmp_path: Path, tasks: str, config: str = "schema: lean\n") -> Path:
    folder = tmp_path / "change"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / ".openspec.yaml").write_text(config, encoding="utf-8")
    (folder / "tasks.md").write_text(tasks, encoding="utf-8")
    return folder


def _next(folder: Path, limit: int = 3) -> list[str]:
    return waves.next_wave(folder, limit)


def test_next(tmp_path: Path) -> None:
    # Two runnable work packages with disjoint footprints run together.
    folder = _change(tmp_path / "disjoint", LEAN)
    assert _next(folder) == ["WP-001", "WP-002"]

    # Overlapping footprints are split, the first alone.
    overlapping = _change(
        tmp_path / "overlap",
        LEAN.replace("Touches: `tools/b/`", "Touches: `tools/a/*.py`"),
    )
    assert _next(overlapping) == ["WP-001"]

    # A work package with no Touches: line declares no footprint and runs
    # in a wave of its own, and so does one whose line is only partly
    # backticked.
    none = _change(tmp_path / "none", LEAN.replace("Touches: `tools/a/`\n", ""))
    assert _next(none) == ["WP-001"]
    partly = _change(
        tmp_path / "partly",
        LEAN.replace("Touches: `tools/a/`", "Touches: `tools/a/`, tools/c/"),
    )
    assert _next(partly) == ["WP-001"]

    # The footprint is read at the position its schema puts it, exactly as
    # the format check reads it: a stray line above the Touches: line means
    # the group declared no footprint, so it runs alone rather than being
    # paired on a line nothing validated.
    stray = _change(
        tmp_path / "stray",
        LEAN.replace(
            "Covers: Rows are parsed\n", "Covers: Rows are parsed\nNotes: anything\n"
        ),
    )
    assert _next(stray) == ["WP-001"]

    # An unmet dependency waits.
    chained = _change(
        tmp_path / "chained",
        LEAN.replace(
            "Depends: none\nCovers: Rows are reported",
            "Depends: WP-001\nCovers: Rows are reported",
        ),
    )
    assert _next(chained) == ["WP-001"]

    # A work package whose tasks are all ticked is not runnable, and its
    # dependent is.
    ticked = _change(
        tmp_path / "ticked",
        LEAN.replace(
            "Depends: none\nCovers: Rows are reported",
            "Depends: WP-001\nCovers: Rows are reported",
        ).replace("- [ ] 1.1", "- [x] 1.1"),
    )
    assert _next(ticked) == ["WP-002"]

    # The limit caps the wave.
    assert _next(folder, 1) == ["WP-001"]

    # A parked work package, and every work package whose Depends: reaches
    # it, are skipped -- including through another work package, which is
    # why the parked one's tasks are ticked here: without the transitive
    # walk WP-002 would be runnable, and WP-003 behind it.
    three = (
        LEAN.replace("- [ ] 1.1", "- [x] 1.1").replace(
            "Depends: none\nCovers: Rows are reported",
            "Depends: WP-001\nCovers: Rows are reported",
        )
        + """
## 3. WP-003 Export

Depends: WP-002
Covers: Rows are exported
Touches: `tools/c/`

- [ ] 3.1 Export a row
  - Test: `tools/c/tests/test_c.py::test_row` -- fails today because nothing exports
  - Change: `tools/c/export.py`
  - Validate: `uv run pytest tools/c/tests/test_c.py`
"""
    )
    parked = _change(tmp_path / "parked", three)
    (parked / "decisions.md").write_text(
        "# Decisions\n\n## D-001 -- 2026-10-11 -- WP-001 Parse -- parked\n\n"
        "What: a missing resource\nWhy: the external service is not reachable\n"
        'Stash: 1a2b3c4 "parked: 1.1 Parse a row"\n',
        encoding="utf-8",
    )
    assert _next(parked) == []

    # Nothing is left to run once every task is ticked.
    finished = _change(
        tmp_path / "finished",
        LEAN.replace("- [ ] 1.1", "- [x] 1.1").replace("- [ ] 2.1", "- [x] 2.1"),
    )
    assert _next(finished) == []

    # A change on another schema is refused, naming the schema.
    strict = _change(tmp_path / "strict", LEAN, config="schema: strict\n")
    with pytest.raises(ValueError) as error:
        _next(strict)
    assert "strict" in str(error.value)


TWO_TASKS = LEAN.replace(
    "  - Validate: `uv run pytest tools/a/tests/test_a.py`\n",
    "  - Validate: `uv run pytest tools/a/tests/test_a.py`\n"
    "- [ ] 1.2 Parse a quoted row\n"
    "  - Test: `tools/a/tests/test_a.py::test_quoted` -- fails today because nothing parses quotes\n"
    "  - Change: `tools/a/parse.py`\n"
    "  - Validate: `uv run pytest tools/a/tests/test_a.py`\n",
    1,
)

# A parking met in task 1.2, scoped to that task, and one scoped to the
# whole work package, as a parking met in a review or fix step is.
PARKED_IN_1_2 = (
    "# Decisions\n\n## D-001 -- 2026-10-11 -- 1.2 Parse a quoted row -- parked\n\n"
    "What: a missing resource\nWhy: the external service is not reachable\n"
    'Stash: 1a2b3c4 "parked: 1.2 Parse a quoted row"\n'
)
PARKED_WP1 = (
    "# Decisions\n\n## D-001 -- 2026-10-11 -- WP-001 Parse -- parked\n\n"
    "What: a missing resource\nWhy: the review's fix failed three times\n"
    'Stash: 1a2b3c4 "parked: review of WP-001 Parse"\n'
)


def _depends(tasks: str, entry: str) -> str:
    return tasks.replace(
        "Depends: none\nCovers: Rows are reported",
        f"Depends: {entry}\nCovers: Rows are reported",
    )


def test_task_dependency(tmp_path: Path) -> None:
    """A dependency on one task needs that work package's tasks up to and
    including it, and nothing after."""
    met = _change(
        tmp_path / "met",
        _depends(TWO_TASKS, "1.1").replace("- [ ] 1.1", "- [x] 1.1"),
    )
    assert _next(met) == ["WP-001", "WP-002"]

    unmet = _change(
        tmp_path / "unmet",
        _depends(TWO_TASKS, "1.2").replace("- [ ] 1.1", "- [x] 1.1"),
    )
    assert _next(unmet) == ["WP-001"]

    # Both forms in one line: each must be met.
    both = _change(
        tmp_path / "both",
        _depends(TWO_TASKS, "WP-001, 1.1").replace("- [ ] 1.1", "- [x] 1.1"),
    )
    assert _next(both) == ["WP-001"]


def test_met_dependency_runs_past_parking(tmp_path: Path) -> None:
    """A parking holds only what still needs the parked work: a task
    dependency met before the task the run parked in runs on, while a
    whole-package dependency, a parking at or before the task needed, or
    one scoped to the whole work package -- met in a review or fix step,
    whose stash may hold fixes to the tasks needed -- holds."""

    def change(name: str, entry: str, log: str, ticked: tuple[str, ...]) -> Path:
        tasks = _depends(TWO_TASKS, entry)
        for task in ticked:
            tasks = tasks.replace(f"- [ ] {task}", f"- [x] {task}")
        folder = _change(tmp_path / name, tasks)
        (folder / "decisions.md").write_text(log, encoding="utf-8")
        return folder

    assert _next(change("past", "1.1", PARKED_IN_1_2, ("1.1",))) == ["WP-002"]
    assert _next(change("at", "1.2", PARKED_IN_1_2, ("1.1",))) == []
    assert _next(change("whole", "WP-001", PARKED_IN_1_2, ("1.1",))) == []
    # Parked in a per-task review of 1.1: 1.1 ticked, 1.2 not, the fixes
    # to 1.1 in the stash.
    assert _next(change("review", "1.1", PARKED_WP1, ("1.1",))) == []
    # Parked in its work package's review, every task ticked.
    assert _next(change("end", "1.1", PARKED_WP1, ("1.1", "1.2"))) == []


def test_held(tmp_path: Path) -> None:
    """Each unfinished work package a parking holds, with the parked
    packages it reaches; a parked one is listed with itself."""
    three = (
        _depends(TWO_TASKS, "WP-001")
        + """
## 3. WP-003 Export

Depends: none
Covers: Rows are exported
Touches: `tools/c/`

- [ ] 3.1 Export a row
  - Test: `tools/c/tests/test_c.py::test_row` -- fails today because nothing exports
  - Change: `tools/c/export.py`
  - Validate: `uv run pytest tools/c/tests/test_c.py`

## 4. WP-004 Archive

Depends: WP-002
Covers: Rows are archived
Touches: `tools/d/`

- [ ] 4.1 Archive a row
  - Test: `tools/d/tests/test_d.py::test_row` -- fails today because nothing archives
  - Change: `tools/d/archive.py`
  - Validate: `uv run pytest tools/d/tests/test_d.py`
"""
    )
    folder = _change(tmp_path / "held", three.replace("- [ ] 1.1", "- [x] 1.1"))
    assert waves.held(folder) == []
    (folder / "decisions.md").write_text(PARKED_WP1, encoding="utf-8")
    assert waves.held(folder) == [
        ("WP-001", ["WP-001"]),
        ("WP-002", ["WP-001"]),
        ("WP-004", ["WP-001"]),
    ]

    met = _change(
        tmp_path / "met",
        _depends(TWO_TASKS, "1.1").replace("- [ ] 1.1", "- [x] 1.1"),
    )
    (met / "decisions.md").write_text(PARKED_IN_1_2, encoding="utf-8")
    assert waves.held(met) == [("WP-001", ["WP-001"])]


def test_deps(tmp_path: Path) -> None:
    """Each dependency, with the paths the two footprints share."""
    disjoint = _change(tmp_path / "disjoint", _depends(LEAN, "WP-001"))
    assert waves.deps(disjoint) == [("WP-002", "WP-001", "disjoint")]

    shared = _change(
        tmp_path / "shared",
        _depends(TWO_TASKS, "1.1").replace(
            "Touches: `tools/b/`", "Touches: `tools/a/x.py`, `tools/b/`"
        ),
    )
    assert waves.deps(shared) == [("WP-002", "1.1", "tools/a/x.py, tools/a/")]

    undeclared = _change(
        tmp_path / "undeclared",
        _depends(LEAN, "WP-001").replace("Touches: `tools/a/`\n", ""),
    )
    assert waves.deps(undeclared) == [("WP-002", "WP-001", "undeclared")]

    # A dependency on a work package the file does not hold, which the
    # format check reports, is named as missing.
    missing = _change(tmp_path / "missing", _depends(LEAN, "WP-007"))
    assert waves.deps(missing) == [("WP-002", "WP-007", "missing")]

    assert waves.deps(_change(tmp_path / "none", LEAN)) == []


def test_cli_held_and_deps(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Both commands print tab-separated lines and refuse a strict change."""
    folder = _change(
        tmp_path / "cli",
        _depends(TWO_TASKS, "WP-001").replace("- [ ] 1.1", "- [x] 1.1"),
    )
    (folder / "decisions.md").write_text(PARKED_WP1, encoding="utf-8")
    assert waves.main(["held", str(folder)]) == 0
    assert capsys.readouterr().out == "WP-001\tWP-001\nWP-002\tWP-001\n"
    assert waves.main(["deps", str(folder)]) == 0
    assert capsys.readouterr().out == "WP-002\tWP-001\tdisjoint\n"

    strict = _change(tmp_path / "strict", LEAN, config="schema: strict\n")
    for command in ("held", "deps"):
        assert waves.main([command, str(strict)]) == 2
        assert "strict" in capsys.readouterr().err


def test_next_command(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """The command prints one work package per line, and exits 2 for a
    change on a schema that never runs a wave."""
    folder = _change(tmp_path / "cli", LEAN)
    assert waves.main(["next", str(folder), "--max=3"]) == 0
    assert capsys.readouterr().out == "WP-001\nWP-002\n"

    assert waves.main(["next", str(folder), "--max=1"]) == 0
    assert capsys.readouterr().out == "WP-001\n"

    strict = _change(tmp_path / "cli-strict", LEAN, config="schema: strict\n")
    assert waves.main(["next", str(strict), "--max=2"]) == 2
    assert "strict" in capsys.readouterr().err


def test_outside(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The paths a sub-branch changed that its work package's footprint does
    not cover. A path is matched against the change folder as it was given,
    so a caller passing repository-relative paths gets repository-relative
    answers."""
    folder = _change(tmp_path / "outside", LEAN)

    # A path under the footprint passes; one outside it is printed.
    assert waves.outside(folder, "WP-001", ["tools/a/x.py"]) == []
    assert waves.outside(folder, "WP-001", ["tools/b/y.py"]) == ["tools/b/y.py"]

    # The change's own tasks.md is the one change-folder path a wave's
    # sub-branch carries, so it is never printed.
    assert waves.outside(folder, "WP-001", [f"{folder.as_posix()}/tasks.md"]) == []

    # review.md and decisions.md are written on the change branch alone, so
    # they are printed even where an entry covers the change's folder. A
    # footprint holds relative paths only, so this case runs from the
    # folder the paths are relative to, as a real run does.
    _change(
        tmp_path / "covering",
        LEAN.replace("Touches: `tools/a/`", "Touches: `tools/a/`, `covering/change/`"),
    )
    monkeypatch.chdir(tmp_path)
    covering = Path("covering/change")
    branch_files = ["covering/change/review.md", "covering/change/decisions.md"]
    assert (
        waves.outside(covering, "WP-001", [*branch_files, "tools/a/x.py"])
        == branch_files
    )
    assert waves.outside(covering, "WP-001", ["covering/change/specs/x.md"]) == []

    # A work package with no footprint covers nothing but its tasks.md.
    none = _change(tmp_path / "no-touches", LEAN.replace("Touches: `tools/a/`\n", ""))
    assert waves.outside(none, "WP-001", ["tools/a/x.py"]) == ["tools/a/x.py"]
    assert waves.outside(none, "WP-001", [f"{none.as_posix()}/tasks.md"]) == []

    # An unknown work package is an error, not an empty answer.
    with pytest.raises(ValueError) as error:
        waves.outside(folder, "WP-009", ["tools/a/x.py"])
    assert "WP-009" in str(error.value)

    # The command prints each uncovered path and exits 1 where it printed
    # any, and 0 where it printed none.
    assert waves.main(["outside", str(folder), "WP-001", "tools/b/y.py"]) == 1
    assert capsys.readouterr().out == "tools/b/y.py\n"
    assert waves.main(["outside", str(folder), "WP-001", "tools/a/x.py"]) == 0
    assert capsys.readouterr().out == ""
