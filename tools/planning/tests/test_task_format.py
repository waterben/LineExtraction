"""The shared task format check.

Each rule is exercised on the smallest text that breaks it, starting from one
well-formed task, and each case asserts the finding that rule produces.
"""

from __future__ import annotations

import shutil
import tomllib
from pathlib import Path

import pytest

from tools.planning import task_format, waves

GOOD_TASK = """\
## 1. Parse

- [ ] 1.1 Reject a row whose width disagrees with its header
  - Test: `python/lineextraction/tests/test_csv.py::test_row_width` -- fails today because the width is not checked
  - Change: `python/lineextraction/csv.py`
  - Validate: `uv run pytest python/lineextraction/tests/test_csv.py`
"""


def _messages(text: str) -> list[str]:
    return [finding.message for finding in task_format.check_tasks_md(text, "tasks.md")]


def test_full_format_rules() -> None:
    assert _messages(GOOD_TASK) == []

    # A task numbered for another group.
    wrong_group = GOOD_TASK.replace("1.1 Reject", "3.1 Reject")
    assert any("3.1" in m and "group" in m for m in _messages(wrong_group))

    # A gap in the numbering.
    second = GOOD_TASK.split("\n", 2)[2].replace("1.1 Reject", "1.3 Reject")
    gap = _messages(GOOD_TASK + second)
    assert any("1.3" in m and "expected 1.2" in m for m in gap)

    # A missing Validate: sub-bullet.
    no_validate = "\n".join(
        line for line in GOOD_TASK.splitlines() if "Validate:" not in line
    )
    assert any("1.1" in m and "Validate:" in m for m in _messages(no_validate))

    # A checkbox one level down.
    boxed = GOOD_TASK.replace("  - Test:", "  - [ ] Test:")
    assert any("checkbox" in m for m in _messages(boxed))

    # A Test: with neither a backticked test nor a reason.
    vague = GOOD_TASK.replace(
        "`python/lineextraction/tests/test_csv.py::test_row_width` -- fails today because the width is not checked",
        "add a test later",
    )
    assert any("1.1" in m and "Test:" in m for m in _messages(vague))

    # none -- <reason> is a Test:, and so is a test that passes on arrival.
    no_test = GOOD_TASK.replace(
        "`python/lineextraction/tests/test_csv.py::test_row_width` -- fails today because the width is not checked",
        "none -- documentation only",
    )
    assert _messages(no_test) == []
    on_arrival = GOOD_TASK.replace(
        "fails today because the width is not checked",
        "will pass on arrival, because 1.0 already checks the width",
    )
    assert _messages(on_arrival) == []

    # Validate: needs a backticked command or none -- <reason>.
    bare = GOOD_TASK.replace(
        "`uv run pytest python/lineextraction/tests/test_csv.py`", "run the tests"
    )
    assert any("1.1" in m and "Validate:" in m for m in _messages(bare))

    # A duplicate task number, and a first task that does not start at 1.
    duplicate = _messages(GOOD_TASK + GOOD_TASK.split("\n", 2)[2])
    assert any("1.1" in m and "duplicate" in m for m in duplicate)
    late_start = GOOD_TASK.replace("1.1 Reject", "1.2 Reject")
    assert any("1.2" in m and "start at 1" in m for m in _messages(late_start))

    # Outcome: at most once, and only after Validate:.
    outcome = "  - Outcome: done as planned\n"
    assert _messages(GOOD_TASK + outcome) == []
    assert any("Outcome:" in m for m in _messages(GOOD_TASK + outcome + outcome))
    early = GOOD_TASK.replace("  - Change:", outcome + "  - Change:")
    assert any("1.1" in m and "Outcome:" in m for m in _messages(early))

    # Any other sub-bullet after Validate:, a misspelled Outcome: included.
    assert any("1.1" in m for m in _messages(GOOD_TASK + "  - Outcom: done\n"))

    # A checkbox line whose number the check cannot read.
    unnumbered = GOOD_TASK.replace("1.1 Reject", "Reject")
    assert any("number" in m for m in _messages(unnumbered))
    dotted = GOOD_TASK.replace("1.1 Reject", "1.1. Reject")
    assert any("number" in m for m in _messages(dotted))

    # Findings carry the file and the task's line.
    finding = task_format.check_tasks_md(wrong_group, "tasks.md")[0]
    assert str(finding).startswith("tasks.md:3: ")


FIXTURES = Path(__file__).resolve().parent / "fixtures"


def test_validate_none_with_reason() -> None:
    command = "`uv run pytest python/lineextraction/tests/test_csv.py`"
    reasoned = GOOD_TASK.replace(command, "none -- prose only, no links changed")
    assert _messages(reasoned) == []

    for value in ("none", "none --", "none -- ", "none, prose only"):
        found = _messages(GOOD_TASK.replace(command, value))
        assert any(
            "1.1" in m and "Validate:" in m and "none -- <reason>" in m for m in found
        ), (value, found)


def test_schema_dispatch() -> None:
    # An open spec-driven change in the full format passes.
    assert task_format.check_change(FIXTURES / "spec-driven-good") == []

    # A schema the check does not know is reported, never read as a default.
    unknown = task_format.check_change(FIXTURES / "unknown-schema")
    assert len(unknown) == 1
    assert unknown[0].file.endswith(".openspec.yaml")
    assert "quick" in unknown[0].message

    # No schema: line is spec-driven, so the full format applies.
    assert task_format.change_schema(FIXTURES / "no-schema-line") == "spec-driven"
    missing = task_format.check_change(FIXTURES / "no-schema-line")
    assert any("Validate:" in f.message for f in missing)

    # A change's tasks.md is checked exactly as its folder is.
    folder = FIXTURES / "no-schema-line"
    assert task_format.check_path(folder / "tasks.md") == task_format.check_path(folder)

    # A folder that is not a change is reported, not passed as clean.
    not_a_change = task_format.check_path(FIXTURES)
    assert len(not_a_change) == 1
    assert "neither a change folder" in not_a_change[0].message


def test_a_deferred_check_is_an_outcome_continuation_line() -> None:
    # An online run records a command the session could not run as a
    # `Deferred:` line indented under `Outcome:`; the format accepts it.
    command = "`uv run pytest python/lineextraction/tests/test_csv.py`"
    deferred = GOOD_TASK.replace("- [ ]", "- [x]", 1).replace(
        f"  - Validate: {command}",
        f"  - Validate: {command}\n"
        "  - Outcome: red observed on the width check.\n"
        "    Deferred: `make images` -- no Docker daemon answers in this session",
        1,
    )
    assert "Deferred:" in deferred
    assert _messages(deferred) == []


def _variant(tmp_path: Path, source: str, config: str, tasks: str) -> Path:
    """A copy of a fixture change with its .openspec.yaml and tasks.md text
    replaced, for the one rule a case breaks."""
    change = tmp_path / source
    shutil.copytree(FIXTURES / source, change)
    (change / ".openspec.yaml").write_text(config, encoding="utf-8")
    (change / "tasks.md").write_text(tasks, encoding="utf-8")
    return change


def test_touches(tmp_path: Path) -> None:
    """A group's optional Touches: line, and the Change: paths it must cover."""
    lean_config = (FIXTURES / "lean-good/.openspec.yaml").read_text(encoding="utf-8")
    lean = (FIXTURES / "lean-good/tasks.md").read_text(encoding="utf-8")

    def messages(tasks: str, config: str = lean_config) -> list[str]:
        change = _variant(
            tmp_path / str(len(list(tmp_path.iterdir()))),
            "lean-good",
            config,
            tasks,
        )
        return [f.message for f in task_format.check_change(change)]

    # A group with no Touches: line at all is valid.
    assert messages(lean) == []

    # A Touches: line that covers every Change: path of its tasks.
    covering = lean.replace(
        "Covers: Rows are parsed\n",
        "Covers: Rows are parsed\nTouches: `python/lineextraction/`, `docs/x.md`\n",
    )
    assert messages(covering) == []

    # A Change: path the line does not cover.
    uncovered = lean.replace(
        "Covers: Rows are parsed\n",
        "Covers: Rows are parsed\nTouches: `python/other_pkg/`\n",
    )
    assert any(
        "group 1" in m and "python/lineextraction/csv.py" in m
        for m in messages(uncovered)
    )

    # A glob entry covers what it matches.
    globbed = lean.replace(
        "Covers: Rows are parsed\n",
        "Covers: Rows are parsed\nTouches: `python/lineextraction/*.py`\n",
    )
    assert messages(globbed) == []

    # An entry without backticks, an absolute entry and one containing .. are
    # each a malformed line.
    for entry in (
        "python/lineextraction/",
        "`/python/lineextraction/`",
        "`../lineextraction/`",
    ):
        bare = lean.replace(
            "Covers: Rows are parsed\n",
            f"Covers: Rows are parsed\nTouches: {entry}\n",
        )
        assert any("group 1" in m and "Touches:" in m for m in messages(bare)), entry

    # A path inside the change's own folder needs no entry -- the change's
    # own folder, not any change folder: a task that edits another change's
    # folder is editing an ordinary tracked path and needs one.
    folder = tmp_path / "own"
    shutil.copytree(FIXTURES / "lean-good", folder)
    (folder / ".openspec.yaml").write_text(lean_config, encoding="utf-8")
    own = lean.replace(
        "Covers: Rows are parsed\n",
        "Covers: Rows are parsed\nTouches: `python/lineextraction/`\n",
    ).replace(
        "  - Change: `python/lineextraction/csv.py`\n",
        f"  - Change: `python/lineextraction/csv.py`, `{folder.as_posix()}/specs/x.md`\n",
        1,
    )
    (folder / "tasks.md").write_text(own, encoding="utf-8")
    assert [f.message for f in task_format.check_change(folder)] == []

    other = own.replace(
        f"{folder.as_posix()}/specs/x.md", "openspec/changes/another/tasks.md"
    )
    (folder / "tasks.md").write_text(other, encoding="utf-8")
    assert any(
        "openspec/changes/another/tasks.md" in f.message
        for f in task_format.check_change(folder)
    )

    # The line is read at the position its schema puts it -- the third
    # non-blank line of the header on lean -- so a stray line above it is a
    # group with no footprint rather than one the check reads loosely.
    stray = lean.replace(
        "Covers: Rows are parsed\n",
        "Covers: Rows are parsed\nNotes: anything\nTouches: `python/other_pkg/`\n",
    )
    assert messages(stray) == []

    # A poc group carries the line after its Depends: line.
    poc_config = (FIXTURES / "poc-good/.openspec.yaml").read_text(encoding="utf-8")
    poc = (FIXTURES / "poc-good/tasks.md").read_text(encoding="utf-8")
    poc_touches = poc.replace(
        "Depends: none\n", "Depends: none\nTouches: `python/other_pkg/`\n", 1
    )
    change = _variant(tmp_path / "poc-touches", "poc-good", poc_config, poc_touches)
    assert any(
        "group 1" in f.message and "python/lineextraction/csv.py" in f.message
        for f in task_format.check_change(change)
    )


def test_parallel_line(tmp_path: Path) -> None:
    """The `parallel:` line holds a positive integer, and nothing else."""
    good = FIXTURES / "lean-good"

    def messages(config: str) -> list[str]:
        change = tmp_path / str(len(list(tmp_path.iterdir())))
        shutil.copytree(good, change)
        (change / ".openspec.yaml").write_text(config, encoding="utf-8")
        return [f.message for f in task_format.check_change(change)]

    base = (good / ".openspec.yaml").read_text(encoding="utf-8")
    assert messages(base + "parallel: 2\n") == []
    for value in ("0", "-1", "two", "2.5", ""):
        found = messages(base + f"parallel: {value}\n")
        assert any("parallel" in m and "positive integer" in m for m in found), value


def test_lean_groups(tmp_path: Path) -> None:
    assert task_format.check_change(FIXTURES / "lean-good") == []
    assert task_format.check_change(FIXTURES / "poc-good") == []

    lean_config = (FIXTURES / "lean-good/.openspec.yaml").read_text(encoding="utf-8")
    lean = (FIXTURES / "lean-good/tasks.md").read_text(encoding="utf-8")

    def lean_messages(tasks: str) -> list[str]:
        change = _variant(
            tmp_path / str(len(list(tmp_path.iterdir()))),
            "lean-good",
            lean_config,
            tasks,
        )
        return [f.message for f in task_format.check_change(change)]

    # A group heading that is not `## N. WP-NNN <title>`, or names another number.
    assert any(
        "WP-NNN" in m
        for m in lean_messages(lean.replace("## 2. WP-002 Report", "## 2. Report"))
    )
    assert any(
        "WP-003" in m
        for m in lean_messages(lean.replace("## 2. WP-002", "## 2. WP-003"))
    )

    # A group without a Depends: line.
    no_depends = lean.replace("Depends: WP-001\n", "")
    assert any("group 2" in m and "Depends:" in m for m in lean_messages(no_depends))

    # A forward dependency.
    forward = lean.replace("Depends: none", "Depends: WP-002")
    assert any("WP-002" in m and "earlier" in m for m in lean_messages(forward))

    # A Depends: entry that is neither none nor WP-NNN.
    named = lean.replace("Depends: WP-001", "Depends: parse")
    assert any("'parse'" in m and "WP-NNN" in m for m in lean_messages(named))

    # A lean group without Covers:.
    no_covers = lean.replace("Covers: Rows are reported\n", "")
    assert any("group 2" in m and "Covers:" in m for m in lean_messages(no_covers))

    # A task in a lean group is still in the full format.
    no_test = lean.replace(
        "  - Test: `python/lineextraction/tests/test_csv.py::test_row_named`",
        "  - Tset: x",
    )
    assert any("2.1" in m for m in lean_messages(no_test))

    # A poc change needs skip_specs: true, and no Covers: line.
    poc = (FIXTURES / "poc-good/tasks.md").read_text(encoding="utf-8")
    no_skip = _variant(tmp_path / "poc", "poc-good", "schema: poc\n", poc)
    assert any("skip_specs" in f.message for f in task_format.check_change(no_skip))


def test_lean_skip_specs_needs_no_covers(tmp_path: Path) -> None:
    """A lean change that sets `skip_specs: true` has no requirement to cover,
    so its groups need no `Covers:` line; without the setting they still do."""
    lean = (FIXTURES / "lean-good/tasks.md").read_text(encoding="utf-8")
    no_covers = "".join(
        line
        for line in lean.splitlines(keepends=True)
        if not line.startswith("Covers:")
    )
    assert no_covers != lean

    skipped = _variant(
        tmp_path / "skipped",
        "lean-good",
        "schema: lean\nskip_specs: true\n",
        no_covers,
    )
    assert task_format.check_change(skipped) == []

    kept = _variant(tmp_path / "kept", "lean-good", "schema: lean\n", no_covers)
    assert any("Covers:" in f.message for f in task_format.check_change(kept))


def test_lean_skip_specs_touches_read_alike(tmp_path: Path) -> None:
    """On a lean change with `skip_specs: true` a group's `Touches:` line is
    the one after `Depends:`, or after a `Covers:` line where one is kept; the
    check and the wave planner read that same line, whichever way the planner
    is told about `Covers:`."""
    lean = (FIXTURES / "lean-good/tasks.md").read_text(encoding="utf-8")
    config = "schema: lean\nskip_specs: true\n"
    touches = "Touches: `python/other_pkg/`\n"
    cases = {
        "after-depends": lean.replace("Covers: Rows are parsed\n", touches, 1),
        "after-covers": lean.replace(
            "Covers: Rows are parsed\n", "Covers: Rows are parsed\n" + touches, 1
        ),
    }
    for name, tasks in cases.items():
        change = _variant(tmp_path / name, "lean-good", config, tasks)
        found = [f.message for f in task_format.check_change(change)]
        assert any(
            "group 1" in m and "python/lineextraction/csv.py" in m for m in found
        ), name
        for covers in (True, False):
            first = waves.work_packages(change, covers=covers)[0]
            assert first.touches == ["python/other_pkg/"], (name, covers)


def test_task_dependency(tmp_path: Path) -> None:
    """A `Depends:` entry may name one task of an earlier work package,
    which must exist there."""
    lean_config = (FIXTURES / "lean-good/.openspec.yaml").read_text(encoding="utf-8")
    lean = (FIXTURES / "lean-good/tasks.md").read_text(encoding="utf-8")

    def lean_messages(tasks: str) -> list[str]:
        change = _variant(
            tmp_path / str(len(list(tmp_path.iterdir()))),
            "lean-good",
            lean_config,
            tasks,
        )
        return [f.message for f in task_format.check_change(change)]

    assert lean_messages(lean.replace("Depends: WP-001", "Depends: 1.1")) == []
    assert lean_messages(lean.replace("Depends: WP-001", "Depends: WP-001, 1.1")) == []

    # A task its work package does not hold.
    missing = lean_messages(lean.replace("Depends: WP-001", "Depends: 1.9"))
    assert any("1.9" in m and "no task" in m for m in missing), missing

    # A task of a work package that is not an earlier one.
    later = lean_messages(lean.replace("Depends: WP-001", "Depends: 2.1"))
    assert any("2.1" in m and "earlier" in m for m in later), later
    forward = lean_messages(lean.replace("Depends: none", "Depends: 3.1"))
    assert any("3.1" in m and "earlier" in m for m in forward), forward

    # A malformed task entry is neither form.
    for bad in ("1.", "1.1.1", "01.1"):
        found = lean_messages(lean.replace("Depends: WP-001", f"Depends: {bad}"))
        assert any(f"'{bad}'" in m and "N.M" in m for m in found), (bad, found)


def test_strict_index_and_work_packages(tmp_path: Path) -> None:
    good = FIXTURES / "strict-good"
    assert task_format.check_change(good) == []
    index = (good / "tasks.md").read_text(encoding="utf-8")
    wp_text = (good / "workpackages/WP-001-parse.md").read_text(encoding="utf-8")

    def messages(
        tasks: str = index, wp: str = wp_text, name: str = "WP-001-parse.md"
    ) -> list[str]:
        change = tmp_path / str(len(list(tmp_path.iterdir())))
        shutil.copytree(good, change)
        (change / "tasks.md").write_text(tasks, encoding="utf-8")
        (change / "workpackages/WP-001-parse.md").unlink()
        (change / "workpackages" / name).write_text(wp, encoding="utf-8")
        return [f.message for f in task_format.check_change(change)]

    # A work package without a section, and one out of order.
    no_ac = wp_text.replace("## Acceptance criteria\n", "")
    assert any("Acceptance criteria" in m for m in messages(wp=no_ac))
    swapped = (
        wp_text.replace("## Goal", "## TMP")
        .replace("## Scope", "## Goal")
        .replace("## TMP", "## Scope")
    )
    assert any("out of order" in m for m in messages(wp=swapped))

    # A checkbox in the Tasks section, and a block numbered for another work package.
    boxed = wp_text.replace(
        "- Test: `python/lineextraction/tests/test_csv.py::test_row_width`",
        "- [ ] Test: `x`",
    )
    assert any("checkbox" in m for m in messages(wp=boxed))
    renumbered = wp_text.replace("### 1.2 Name", "### 3.1 Name")
    assert any("3.1" in m and "WP-001" in m for m in messages(wp=renumbered))

    # A work package is checked before its tasks.md exists.
    early = tmp_path / "early"
    shutil.copytree(good, early)
    (early / "tasks.md").unlink()
    (early / "workpackages/WP-001-parse.md").write_text(no_ac, encoding="utf-8")
    assert any(
        "Acceptance criteria" in f.message for f in task_format.check_change(early)
    )

    # A group with no work package file.
    assert any("no work package" in m for m in messages(name="WP-002-parse.md"))

    # An index task with a sub-bullet.
    sub = index.replace("header\n", "header\n  - Test: `x`\n")
    assert any("sub-bullet" in m for m in messages(tasks=sub))

    # The index and the work package list the same tasks under the same titles.
    extra = index + "- [ ] 1.3 Log the row\n"
    assert any("1.3" in m and "missing from WP-001" in m for m in messages(tasks=extra))
    fewer = index.replace("- [ ] 1.2 Name the row in the error\n", "")
    assert any(
        "1.2" in m and "missing from the index" in m for m in messages(tasks=fewer)
    )
    retitled = index.replace("Name the row in the error", "Name the row")
    assert any("1.2" in m and "different title" in m for m in messages(tasks=retitled))


def test_cli_over_open_changes(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    changes = tmp_path / "openspec/changes"
    shutil.copytree(FIXTURES / "lean-good", changes / "good")
    # The archive is never checked, whatever it holds.
    shutil.copytree(FIXTURES / "no-schema-line", changes / "archive/2026-01-01-old")

    assert task_format.main(["--root", str(tmp_path)]) == 0
    assert "1 change" in capsys.readouterr().out

    shutil.copytree(FIXTURES / "no-schema-line", changes / "bad")
    assert task_format.main(["--root", str(tmp_path)]) == 1
    err = capsys.readouterr().err
    assert "bad/tasks.md:" in err and "Validate:" in err

    # Named paths are checked alone, a tasks.md as its change.
    assert task_format.main([str(changes / "good/tasks.md")]) == 0
    assert task_format.main([str(changes / "bad")]) == 1


def test_unknown_setting_value(tmp_path: Path) -> None:
    good = FIXTURES / "lean-good"
    tasks = (good / "tasks.md").read_text(encoding="utf-8")

    def check(config: str) -> list[task_format.Finding]:
        change = tmp_path / config.split("\n")[-2].replace(":", "").replace(" ", "-")
        shutil.copytree(good, change)
        (change / ".openspec.yaml").write_text(config, encoding="utf-8")
        (change / "tasks.md").write_text(tasks, encoding="utf-8")
        return task_format.check_change(change)

    # A cadence and a level the settings accept are no finding.
    assert check("schema: lean\nloop: batch\nautonomy: workpackage\n") == []

    # A value outside the set is reported at the line it was found on, with
    # the values that setting accepts.
    findings = check("schema: lean\ncreated: 2026-01-01\nloop: weekly\n")
    assert len(findings) == 1
    assert findings[0].line == 3
    assert findings[0].file.endswith(".openspec.yaml")
    assert "loop" in findings[0].message and "'weekly'" in findings[0].message
    assert "per-task, per-wp, batch, none" in findings[0].message

    # The five levels the settings accept are no finding, `full-unattended`
    # among them; a sixth is reported with all five named.
    assert check("schema: lean\nautonomy: full-unattended\n") == []
    level = check("schema: lean\nautonomy: hourly\n")
    assert len(level) == 1
    assert level[0].line == 2
    assert "autonomy" in level[0].message and "'hourly'" in level[0].message
    assert (
        "supervised, task, workpackage, unattended, full-unattended" in level[0].message
    )

    # Both lines are reported, not just the first.
    both = check("schema: lean\nloop: weekly\nautonomy: nightly\n")
    assert [f.line for f in both] == [2, 3]


def test_readiness_settings(tmp_path: Path) -> None:
    good = FIXTURES / "lean-good"

    def check(name: str, config: str) -> list[task_format.Finding]:
        change = tmp_path / name
        shutil.copytree(good, change)
        (change / ".openspec.yaml").write_text(config, encoding="utf-8")
        return task_format.check_change(change)

    # Values the settings accept are no finding.
    assert (
        check(
            "ok",
            "schema: lean\ntesting: test-after\nrefine: required\n"
            "grants: [toolchain, scope]\n",
        )
        == []
    )

    # An unknown mode or setting is reported at its line, with what it takes.
    mode = check("mode", "schema: lean\ntesting: tests-first\n")
    assert [f.line for f in mode] == [2]
    assert "'tests-first'" in mode[0].message and "tdd, test-after" in mode[0].message
    refine = check("refine", "schema: lean\nrefine: always\n")
    assert "required, recommended, off" in refine[0].message

    # A grant naming a class that is never grantable says so; an unknown one
    # names the classes that are.
    credential = check("credential", "schema: lean\ngrants: [credential]\n")
    assert [f.line for f in credential] == [2]
    assert "never grantable" in credential[0].message
    unknown = check("unknown", "schema: lean\ngrants: [everything]\n")
    assert "toolchain, recorded-contract" in unknown[0].message
    malformed = check("malformed", "schema: lean\ngrants: toolchain\n")
    assert "[" in malformed[0].message


def test_workflow_line(tmp_path: Path) -> None:
    """A `workflow:` line is checked against the registry of the repository
    the change sits in: it must name a workflow on the change's schema."""
    root = tmp_path / "repo"
    (root / ".agents").mkdir(parents=True)
    shutil.copy(
        Path(__file__).resolve().parents[3] / ".agents/workflow.toml",
        root / ".agents/workflow.toml",
    )

    def check(name: str, config: str) -> list[task_format.Finding]:
        change = root / "openspec/changes" / name
        shutil.copytree(FIXTURES / "lean-good", change)
        (change / ".openspec.yaml").write_text(config, encoding="utf-8")
        return task_format.check_change(change)

    assert check("planned", "schema: lean\nworkflow: standard\n") == []
    # The old names are aliases of the tiers; `spec` is refused, naming the
    # line that gives a `lean` change per-task review.
    assert check("aliased", "schema: lean\nworkflow: plan\n") == []
    assert check("fast", "schema: poc\nskip_specs: true\nworkflow: poc\n") == []
    refused = check("refused", "schema: lean\nworkflow: spec\n")
    assert [f.line for f in refused] == [2]
    assert "loop: per-task" in refused[0].message
    unknown = check("unknown", "schema: lean\nworkflow: kanban\n")
    assert [f.line for f in unknown] == [2]
    registry = tomllib.loads((root / ".agents/workflow.toml").read_text("utf-8"))
    names = ", ".join(sorted(registry["workflows"]))
    assert "'kanban'" in unknown[0].message and names in unknown[0].message
    other = check("other", "schema: poc\nskip_specs: true\nworkflow: plan\n")
    assert any(
        f.line == 3 and "'lean'" in f.message and "'poc'" in f.message for f in other
    )


def test_decision_log(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    change = tmp_path / "lean-good"
    shutil.copytree(FIXTURES / "lean-good", change)
    log = change / "decisions.md"

    # A well-formed log is no finding.
    log.write_text(
        "## D-001 -- 2026-10-11 -- 1.1 Read the config -- accepted\n"
        "What: kept the old output.\n"
        "Why: a caller parses the first line.\n",
        encoding="utf-8",
    )
    assert task_format.check_change(change) == []

    # A malformed entry is reported against decisions.md and its line, the
    # way a malformed tasks.md is reported.
    log.write_text(
        "# Decisions\n\n"
        "## D-001 -- 2026-10-11 -- 1.1 Read the config -- accepted\n"
        "What: kept the old output.\n",
        encoding="utf-8",
    )
    findings = task_format.check_change(change)
    assert len(findings) == 1
    assert findings[0].file == str(log)
    assert findings[0].line == 3
    assert "D-001: missing a 'Why:' line" in findings[0].message

    # The finding is printed once, even where the folder and its tasks.md
    # are both given.
    assert task_format.main([str(change), str(change / "tasks.md")]) == 1
    err = capsys.readouterr().err
    assert err.count("missing a 'Why:' line") == 1


def test_unknown_decisions_value_is_reported(tmp_path: Path) -> None:
    def check(name: str, config: str) -> list[task_format.Finding]:
        change = tmp_path / name
        shutil.copytree(FIXTURES / "lean-good", change)
        (change / ".openspec.yaml").write_text(config, encoding="utf-8")
        return task_format.check_change(change)

    # The two statuses a run may record are no finding.
    assert check("open", "schema: lean\ndecisions: open\n") == []
    assert check("defaulted", "schema: lean\ndecisions: defaulted\n") == []

    # Another value is reported against the file and its line, with what the
    # line takes.
    maybe = check("maybe", "schema: lean\ncreated: 2026-01-01\ndecisions: maybe\n")
    assert len(maybe) == 1
    assert maybe[0].file.endswith(".openspec.yaml")
    assert maybe[0].line == 3
    assert "decisions" in maybe[0].message and "'maybe'" in maybe[0].message
    assert "open, defaulted" in maybe[0].message
