"""The shared task format check.

docs/development/task-format.md defines the format this enforces: a task is
`- [ ] N.M <title>` under a group `## N. <title>`, with `Test:`, `Change:` and
`Validate:` sub-bullets in that order and an optional trailing `Outcome:`.

A change folder is checked by the schema its own `.openspec.yaml` names
(`check_change`): a `spec-driven` change's `tasks.md` in the full format, a
`lean` or `poc` change's as work-package groups of full-format tasks
(`check_lean_groups`), and a `strict` change's as the one-line index
(`check_index`) of its `workpackages/WP-NNN-*.md` (`check_work_package`).
`check_path` takes a change folder or its `tasks.md`. The `loop:` and
`autonomy:` lines of that same file are checked too: a value outside the set
its setting accepts is reported at the line that names it, and so is a
malformed `decisions.md` beside `tasks.md`, whose format decisions.py holds.

    uv run python -m tools.planning.task_format [<change folder or tasks.md>...]

With no path it checks every change under `openspec/changes/` but `archive/`.
It prints each finding as `<file>:<line>: <message>` and exits 1 on any. Every
check returns a list of `Finding`, empty when its input is clean.
"""

from __future__ import annotations

import argparse
import fnmatch
import re
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

from tools.planning import change_settings, decisions, refine

_TASK_RE = re.compile(r"^- \[[ xX]\] (\d+)\.(\d+) (\S.*)$")
_TASKS_MD_GROUP_RE = re.compile(r"^## (\d+)\. ")
_SUBBULLET_RE = re.compile(r"^  - (Test|Change|Validate|Outcome): (.*)$")
_CHECKBOX_RE = re.compile(r"\[[ xX]\]")
# Any top-level checkbox line: one `_TASK_RE` cannot read is still a task to
# OpenSpec, so its number is reported rather than the line skipped.
_ANY_TASK_RE = re.compile(r"^- \[[ xX]\] ")
# A test is named in backticks: a pytest node id, or another runner's file and case.
_BACKTICKED_RE = re.compile(r"`[^`]+`")
_NONE_RE = re.compile(r"^none -- \S")

REQUIRED_SUBBULLETS = ("Test", "Change", "Validate")


@dataclass(frozen=True)
class Finding:
    file: str
    line: int
    message: str

    def __str__(self) -> str:
        return f"{self.file}:{self.line}: {self.message}"


def _check_task_detail(
    sub_lines: list[str], file: str, lineno: int, label: str
) -> list[Finding]:
    """The rules on a task's Test:, Change:, Validate: and optional Outcome:
    lines, each given as an indented `  - Key: value` line."""
    findings: list[Finding] = []
    parsed = [_SUBBULLET_RE.match(sub) for sub in sub_lines]
    keys = [p.group(1) if p else None for p in parsed]
    required = keys[: len(REQUIRED_SUBBULLETS)]
    trailing = keys[len(REQUIRED_SUBBULLETS) :]
    malformed = (
        required != list(REQUIRED_SUBBULLETS)
        or any(k != "Outcome" for k in trailing)
        or trailing.count("Outcome") > 1
    )
    if malformed:
        findings.append(
            Finding(
                file,
                lineno,
                f"task {label} does not have exactly Test:, Change:, Validate: "
                f"sub-bullets in order, with at most one trailing Outcome: (got {keys})",
            )
        )
        return findings
    test_match, validate_match = parsed[0], parsed[2]
    assert test_match is not None and validate_match is not None
    test_value = test_match.group(2)
    if not (_BACKTICKED_RE.search(test_value) or _NONE_RE.match(test_value)):
        findings.append(
            Finding(
                file,
                lineno,
                f"task {label}'s Test: names no backticked test and is not "
                "'none -- <reason>'",
            )
        )
    validate_value = validate_match.group(2)
    if not (_BACKTICKED_RE.search(validate_value) or _NONE_RE.match(validate_value)):
        findings.append(
            Finding(
                file,
                lineno,
                f"task {label}'s Validate: holds no backticked command and is "
                "not 'none -- <reason>'",
            )
        )
    return findings


def _check_group(lines: list[str], file: str, start: int, end: int) -> list[Finding]:
    """Validates every task between lines[start:end] against its group
    heading, its neighbors and its own sub-bullets."""
    findings: list[Finding] = []
    current_group: int | None = None
    last_number: int | None = None
    seen: set[tuple[int, int]] = set()

    i = start
    while i < end:
        line = lines[i]
        group_match = _TASKS_MD_GROUP_RE.match(line)
        if group_match:
            current_group = int(group_match.group(1))
            last_number = None
            i += 1
            continue
        task_match = _TASK_RE.match(line)
        if not task_match:
            if _ANY_TASK_RE.match(line):
                findings.append(
                    Finding(
                        file,
                        i + 1,
                        "a task line does not start with its number as N.M "
                        "followed by a title",
                    )
                )
            i += 1
            continue

        group_num, item_num = int(task_match.group(1)), int(task_match.group(2))
        lineno = i + 1
        label = f"{group_num}.{item_num}"
        if current_group is None or group_num != current_group:
            findings.append(
                Finding(
                    file, lineno, f"task {label} is outside its matching group heading"
                )
            )
        key = (group_num, item_num)
        if key in seen:
            findings.append(
                Finding(file, lineno, f"task {label} is a duplicate task number")
            )
        elif last_number is None:
            if item_num != 1:
                findings.append(
                    Finding(
                        file,
                        lineno,
                        f"task {label} is the first task in its group but does not start at 1",
                    )
                )
        elif item_num != last_number + 1:
            findings.append(
                Finding(
                    file,
                    lineno,
                    f"task {label} is out of order (expected {group_num}.{last_number + 1})",
                )
            )
        seen.add(key)
        last_number = item_num

        sub_lines: list[str] = []
        j = i + 1
        while j < end and lines[j].startswith("  - "):
            sub_lines.append(lines[j])
            j += 1
        findings.extend(_check_task_detail(sub_lines, file, lineno, label))
        if any(_CHECKBOX_RE.search(sub) for sub in sub_lines):
            findings.append(
                Finding(file, lineno, f"task {label} has a checkbox on a sub-bullet")
            )
        i = j
    return findings


def check_tasks_md(text: str, file: str = "<file>") -> list[Finding]:
    """Checks a tasks.md in the full format: `## N. Title` groups of tasks
    that each carry their own sub-bullets."""
    lines = text.splitlines()
    return _check_group(lines, file, 0, len(lines))


# A top-level `schema:` line, a trailing comment allowed. Whatever value it
# holds is the schema: one the check does not know is reported, never read as
# the default.
_SCHEMA_RE = re.compile(r"^schema:\s*(.*?)\s*(?:\s#.*)?$")
SCHEMAS = ("spec-driven", "lean", "poc", "strict")


_BLOCK_RE = re.compile(r"^### (\d+)\.(\d+) (\S.*)$")
# Any Markdown list item: `-`, `*` or `+` bullets, or `1.`/`1)` numbers.
_LIST_ITEM_RE = re.compile(r"^\s*(?:[-*+]|\d+[.)])\s")


def work_package_blocks(text: str) -> list[tuple[int, int, str, int]]:
    """The task blocks of a work package's `## Tasks` section, as
    (group, number, title, line)."""
    blocks: list[tuple[int, int, str, int]] = []
    inside = False
    for idx, line in enumerate(text.splitlines()):
        if line.startswith("## "):
            inside = line.strip() == "## Tasks"
            continue
        if inside and (match := _BLOCK_RE.match(line)):
            blocks.append(
                (int(match.group(1)), int(match.group(2)), match.group(3), idx + 1)
            )
    return blocks


def _check_work_package_blocks(
    lines: list[str], file: str, number: int
) -> list[Finding]:
    """A work package's `## Tasks` section: blocks headed `### N.M <title>`,
    N the work package's own number and M counting from 1 without gaps,
    each followed by top-level Test:, Change:, Validate: and an optional
    Outcome: line; no checkbox anywhere in the section."""
    findings: list[Finding] = []
    # Found the same way the section check finds it: a stray trailing
    # space must not hide every block from these checks.
    start = next(
        (i + 1 for i, line in enumerate(lines) if line.strip() == "## Tasks"), None
    )
    if start is None:
        return findings
    end = next(
        (i for i in range(start, len(lines)) if lines[i].startswith("## ")), len(lines)
    )
    for k in range(start, end):
        line = lines[k]
        if _LIST_ITEM_RE.match(line) and _CHECKBOX_RE.search(line):
            findings.append(
                Finding(
                    file,
                    k + 1,
                    "a work package's task blocks carry no checkbox: tasks are "
                    "ticked in tasks.md only",
                )
            )
        elif line.startswith("###") and not _BLOCK_RE.match(line):
            findings.append(
                Finding(
                    file,
                    k + 1,
                    f"'{line.strip()}' is not a task block heading: every "
                    "heading in '## Tasks' reads '### N.M <title>'",
                )
            )
    expected_number = 1
    i = start
    while i < end:
        line = lines[i]
        match = _BLOCK_RE.match(line)
        if not match:
            i += 1
            continue
        group, item = int(match.group(1)), int(match.group(2))
        label = f"{group}.{item}"
        if group != number:
            findings.append(
                Finding(
                    file,
                    i + 1,
                    f"task block {label} is inside WP-{number:03d}; its tasks are "
                    f"numbered {number}.M",
                )
            )
        elif item != expected_number:
            findings.append(
                Finding(
                    file,
                    i + 1,
                    f"task block {label} is out of order (expected "
                    f"{number}.{expected_number})",
                )
            )
        expected_number = item + 1
        detail: list[str] = []
        j = i + 1
        while j < end and not lines[j].startswith("### "):
            if lines[j].startswith("- "):
                detail.append("  " + lines[j])
            j += 1
        findings.extend(_check_task_detail(detail, file, i + 1, label))
        i = j
    return findings


# A strict-schema work package's second-level sections, in order. See
# docs/development/task-format.md.
WORK_PACKAGE_SECTIONS = (
    "Goal",
    "Scope",
    "Out of scope",
    "Prerequisites",
    "Requirements covered",
    "Constraints",
    "Test-first specification",
    "Tasks",
    "Acceptance criteria",
    "Definition of done",
)
_WP_TITLE_RE = re.compile(r"^# WP-(\d{3}): \S")


def check_work_package(text: str, file: str = "<file>") -> list[Finding]:
    """Checks a strict-schema work package (workpackages/WP-NNN-*.md):
    its `# WP-NNN: <title>` heading and its required sections, each
    present and in order."""
    findings: list[Finding] = []
    lines = text.splitlines()
    if not lines or not _WP_TITLE_RE.match(lines[0]):
        findings.append(
            Finding(file, 1, "work package does not start with '# WP-NNN: <title>'")
        )

    headings: list[tuple[str, int]] = [
        (line[3:].strip(), idx + 1)
        for idx, line in enumerate(lines)
        if line.startswith("## ")
    ]
    present = [name for name, _ in headings if name in WORK_PACKAGE_SECTIONS]
    for name in WORK_PACKAGE_SECTIONS:
        if name not in present:
            findings.append(
                Finding(file, 1, f"work package is missing the section '## {name}'")
            )

    if title_match := _WP_TITLE_RE.match(lines[0] if lines else ""):
        findings.extend(
            _check_work_package_blocks(lines, file, int(title_match.group(1)))
        )

    # A section is out of order when it comes after one that belongs
    # later: that names the section that moved, not its neighbor.
    furthest = -1
    for name, lineno in headings:
        if name not in WORK_PACKAGE_SECTIONS:
            continue
        rank = WORK_PACKAGE_SECTIONS.index(name)
        if rank < furthest:
            findings.append(
                Finding(
                    file,
                    lineno,
                    f"section '## {name}' is out of order: it belongs before "
                    f"'## {WORK_PACKAGE_SECTIONS[furthest]}'",
                )
            )
        else:
            furthest = rank
    return findings


_INDEX_GROUP_RE = re.compile(r"^## (\d+)\. WP-(\d{3}) (\S.*)$")
# A line meant as an index task but malformed (`- [] 1.1 ...`): reported,
# and still counted under its number so it does not cascade into an
# out-of-order or missing-task finding.
_LOOSE_TASK_RE = re.compile(r"^\s*-\s*\[[^\]]*\]\s*(\d+)\.(\d+)\s+(\S.*)$")
_WP_FILE_RE = re.compile(r"^WP-(\d{3})-.+\.md$")


def _work_package_files(change_dir: Path) -> dict[int, list[Path]]:
    """The change's workpackages/WP-NNN-*.md files, by number."""
    found: dict[int, list[Path]] = {}
    folder = change_dir / "workpackages"
    if folder.is_dir():
        for path in sorted(folder.iterdir()):
            match = _WP_FILE_RE.match(path.name)
            if match and path.is_file():
                found.setdefault(int(match.group(1)), []).append(path)
    return found


def _work_package_title(path: Path) -> str | None:
    lines = path.read_text(encoding="utf-8").splitlines()
    match = re.match(r"^# WP-\d{3}: (\S.*)$", lines[0]) if lines else None
    return match.group(1).strip() if match else None


def check_index(text: str, file: str, change_dir: Path) -> list[Finding]:
    """Checks a strict-schema tasks.md: each group `## N. WP-NNN <title>`
    once, NNN being N zero-padded and naming exactly one
    workpackages/WP-NNN-*.md in `change_dir` of the same title, and nothing
    in a group but one line per task, `- [ ] N.M <title>`. Every work
    package belongs to a group, and the index and the work packages list
    the same tasks under the same titles."""
    findings: list[Finding] = []
    lines = text.splitlines()
    files = _work_package_files(change_dir)
    current_group: int | None = None
    in_groups = False
    last_number = 0
    groups_seen: dict[int, int] = {}
    index_tasks: dict[tuple[int, int], tuple[str, int]] = {}
    for idx, line in enumerate(lines):
        lineno = idx + 1
        if line.startswith("## "):
            in_groups = True
            current_group = None
            match = _INDEX_GROUP_RE.match(line)
            if not match:
                findings.append(
                    Finding(
                        file,
                        lineno,
                        "an index group heading must read '## N. WP-NNN <title>'",
                    )
                )
                continue
            group, wp_number = int(match.group(1)), int(match.group(2))
            current_group, last_number = group, 0
            if group in groups_seen:
                findings.append(
                    Finding(
                        file,
                        lineno,
                        f"group {group} appears twice (first at line "
                        f"{groups_seen[group]})",
                    )
                )
                continue
            groups_seen[group] = lineno
            if wp_number != group:
                findings.append(
                    Finding(
                        file,
                        lineno,
                        f"group '## {group}.' names WP-{wp_number:03d}; group "
                        f"{group} is WP-{group:03d}",
                    )
                )
            matches = files.get(group, [])
            if not matches:
                findings.append(
                    Finding(
                        file,
                        lineno,
                        f"group {group} has no work package "
                        f"workpackages/WP-{group:03d}-*.md",
                    )
                )
            elif len(matches) > 1:
                names = ", ".join(path.name for path in matches)
                findings.append(
                    Finding(
                        file,
                        lineno,
                        f"group {group} matches {len(matches)} work packages: "
                        f"{names}; it must match exactly one",
                    )
                )
            else:
                wp_title = _work_package_title(matches[0])
                if wp_title is not None and wp_title != match.group(3).strip():
                    findings.append(
                        Finding(
                            file,
                            lineno,
                            f"group {group} has a different title in "
                            f"WP-{group:03d}: '{wp_title}'",
                        )
                    )
            continue
        if not in_groups or not line.strip():
            continue
        task = _TASK_RE.match(line)
        loose = task or _LOOSE_TASK_RE.match(line)
        if loose:
            group, item = int(loose.group(1)), int(loose.group(2))
            label = f"{group}.{item}"
            if not task:
                findings.append(
                    Finding(
                        file,
                        lineno,
                        f"'{line.strip()}' is not an index task line: each reads "
                        "'- [ ] N.M <title>'",
                    )
                )
            if (group, item) in index_tasks:
                findings.append(Finding(file, lineno, f"duplicate task number {label}"))
            elif group != current_group:
                findings.append(
                    Finding(
                        file,
                        lineno,
                        f"task {label} is outside its matching group heading",
                    )
                )
            elif item != last_number + 1:
                findings.append(
                    Finding(
                        file,
                        lineno,
                        f"task {label} is out of order (expected "
                        f"{group}.{last_number + 1})",
                    )
                )
            if group == current_group:
                last_number = item
            index_tasks.setdefault((group, item), (loose.group(3).strip(), lineno))
            continue
        if line.startswith((" ", "\t", "- ")):
            findings.append(
                Finding(
                    file,
                    lineno,
                    "index tasks carry no sub-bullet: a task's detail lives in its "
                    f"work package ({_previous_task(lines, idx)})",
                )
            )
        else:
            findings.append(
                Finding(
                    file,
                    lineno,
                    f"'{line.strip()}' is not an index task line: a group holds "
                    "only '- [ ] N.M <title>' lines",
                )
            )
    findings.extend(_compare_index(index_tasks, groups_seen, files, file))
    return findings


def _compare_index(
    index_tasks: dict[tuple[int, int], tuple[str, int]],
    groups: dict[int, int],
    files: dict[int, list[Path]],
    file: str,
) -> list[Finding]:
    """Every index task has a block of the same title in its work package,
    every block of every work package has its index line, and every work
    package has its group."""
    findings: list[Finding] = []
    for number, paths in sorted(files.items()):
        wp = f"WP-{number:03d}"
        if number not in groups:
            findings.extend(
                Finding(
                    str(path),
                    1,
                    f"{wp} has no group '## {number}. {wp} <title>' in tasks.md",
                )
                for path in paths
            )
        for path in paths:
            blocks = {
                (g, m): (title.strip(), line)
                for g, m, title, line in work_package_blocks(
                    path.read_text(encoding="utf-8")
                )
            }
            if len(paths) == 1 and number in groups:
                for (g, m), (title, lineno) in sorted(index_tasks.items()):
                    if g != number:
                        continue
                    if (g, m) not in blocks:
                        findings.append(
                            Finding(file, lineno, f"task {g}.{m} is missing from {wp}")
                        )
                    elif blocks[(g, m)][0] != title:
                        findings.append(
                            Finding(
                                file,
                                lineno,
                                f"task {g}.{m} has a different title in {wp}: "
                                f"'{blocks[(g, m)][0]}'",
                            )
                        )
            for (g, m), (_, line) in sorted(blocks.items()):
                if (g, m) not in index_tasks:
                    findings.append(
                        Finding(
                            str(path),
                            line,
                            f"{wp} block {g}.{m} is missing from the index",
                        )
                    )
    return findings


def _previous_task(lines: list[str], idx: int) -> str:
    """Where a stray detail line sits: under which task, or before the
    first task of its group."""
    for k in range(idx - 1, -1, -1):
        if match := _TASK_RE.match(lines[k]):
            return f"under task {match.group(1)}.{match.group(2)}"
        if match := _INDEX_GROUP_RE.match(lines[k]):
            return f"before any task of group {int(match.group(1))}"
        if lines[k].startswith("## "):
            break
    return "before any task of its group"


_WP_GROUP_RE = re.compile(r"^## (\d+)\. WP-(\d{3}) (\S.*)$")
DEPENDS_RE = re.compile(r"^Depends:\s*(.*?)\s*$")
_COVERS_RE = re.compile(r"^Covers:\s*(\S.*?)\s*$")
TOUCHES_RE = re.compile(r"^Touches:\s*(\S.*?)\s*$")
WP_REF_RE = re.compile(r"^WP-(\d{3})$")
# A dependency on one task of an earlier work package: that work package's
# tasks up to and including this one. Numbers are written without leading
# zeros, as task numbers are.
TASK_REF_RE = re.compile(r"^(0|[1-9]\d*)\.([1-9]\d*)$")
_SKIP_SPECS_RE = re.compile(r"^skip_specs:\s*true\s*(?:#.*)?$")


def touches_entries(value: str) -> list[str] | None:
    """The paths a `Touches:` line names, or None when the line is malformed:
    an entry outside backticks, an absolute entry, or one containing `..`.
    Public because the wave planner reads a footprint the same way the
    check does, rather than parsing the line a second time."""
    entries = [entry.strip() for entry in value.split(",")]
    paths: list[str] = []
    for entry in entries:
        if not (entry.startswith("`") and entry.endswith("`") and len(entry) > 2):
            return None
        path = entry[1:-1].strip()
        if not path or path.startswith("/") or ".." in PurePosixPath(path).parts:
            return None
        paths.append(path)
    return paths


def covered(path: str, entries: list[str]) -> bool:
    """Whether one `Change:` path is covered by a `Touches:` entry: equal to
    it, under a directory entry, or matched by a glob entry. Public for the
    same reason `touches_entries` is."""
    for entry in entries:
        if entry.endswith("/"):
            if path == entry.rstrip("/") or path.startswith(entry):
                return True
        elif path == entry or fnmatch.fnmatch(path, entry):
            return True
    return False


def group_touches(lines: list[str], start: int, covers: bool) -> tuple[int, str] | None:
    """The group's `Touches:` line as (0-based line index, raw value), or None
    where the group has none at its position: the non-blank line after
    `Depends:`, or the one after that where a `Covers:` line directly follows
    `Depends:`. The line is found by what the header holds, not by what the
    schema asks for, so a `lean` change that skips specs and keeps a `Covers:`
    line, one that drops it, and a `poc` change are each read the same way by
    the check and by the wave planner, whatever each passes as `covers`. One
    reader, so the two cannot disagree about which line -- or whether any line
    -- declares a footprint. `covers` is kept for the callers that pass it; it
    no longer moves the position."""
    del covers
    following: list[tuple[int, str]] = []
    for k in range(start + 1, len(lines)):
        if lines[k].startswith("## ") or lines[k].startswith("- ["):
            break
        if lines[k].strip():
            following.append((k, lines[k]))
            if len(following) > 2:
                break
    position = 2 if len(following) > 1 and _COVERS_RE.match(following[1][1]) else 1
    if len(following) <= position:
        return None
    index, line = following[position]
    match = TOUCHES_RE.match(line)
    return (index, match.group(1)) if match else None


def _group_change_paths(
    lines: list[str], start: int, own: str | None = None
) -> list[str]:
    """The paths the `Change:` lines of one group's tasks name, in order,
    leaving out a path inside the change's own folder -- `own`, the folder as
    the caller spells it. Another change's folder is not exempt: a task that
    edits one is editing an ordinary tracked path."""
    paths: list[str] = []
    for line in lines[start + 1 :]:
        if line.startswith("## "):
            break
        sub = _SUBBULLET_RE.match(line)
        if not sub or sub.group(1) != "Change":
            continue
        for match in _BACKTICKED_RE.finditer(sub.group(2)):
            path = match.group(0)[1:-1].strip()
            if not path:
                continue
            if own and (path == own or path.startswith(f"{own.rstrip('/')}/")):
                continue
            paths.append(path)
    return paths


def check_lean_groups(
    text: str, file: str, covers: bool, own: str | None = None
) -> list[Finding]:
    """The group lines of a lean or poc tasks.md: each `## N. ...` group is
    headed `## N. WP-NNN <title>` with NNN equal to N, followed (blank lines
    aside) by `Depends:` naming only earlier work packages, or tasks they
    hold, or `none`, and,
    when `covers` is set (lean without `skip_specs: true`), by a non-empty
    `Covers:` line. The tasks
    under the groups are the full format's, checked by check_tasks_md."""
    findings: list[Finding] = []
    lines = text.splitlines()
    seen: set[int] = set()
    tasks: dict[int, set[int]] = {}
    for line in lines:
        if task := _TASK_RE.match(line):
            tasks.setdefault(int(task.group(1)), set()).add(int(task.group(2)))
    for idx, line in enumerate(lines):
        group = _TASKS_MD_GROUP_RE.match(line)
        if not group:
            continue
        number = int(group.group(1))
        lineno = idx + 1
        heading = _WP_GROUP_RE.match(line)
        if not heading:
            findings.append(
                Finding(file, lineno, "group heading is not '## N. WP-NNN <title>'")
            )
        elif int(heading.group(2)) != number:
            findings.append(
                Finding(
                    file,
                    lineno,
                    f"group {number} names WP-{heading.group(2)}; "
                    f"its work package is WP-{number:03d}",
                )
            )
        following: list[tuple[int, str]] = []
        for k in range(idx + 1, len(lines)):
            if lines[k].startswith("## "):
                break
            if lines[k].strip():
                following.append((k, lines[k]))
                if len(following) == 3:
                    break
        depends = DEPENDS_RE.match(following[0][1]) if following else None
        if depends is None:
            findings.append(
                Finding(
                    file,
                    lineno,
                    f"group {number} has no 'Depends:' line under its heading",
                )
            )
        else:
            depends_lineno = following[0][0] + 1
            entries = [e.strip() for e in depends.group(1).split(",")]
            if entries != ["none"]:
                for entry in entries:
                    ref = WP_REF_RE.match(entry)
                    task_ref = TASK_REF_RE.match(entry)
                    if task_ref:
                        owner = int(task_ref.group(1))
                        if owner not in seen:
                            findings.append(
                                Finding(
                                    file,
                                    depends_lineno,
                                    f"group {number} depends on task {entry}, "
                                    "which is not in an earlier work package",
                                )
                            )
                        elif int(task_ref.group(2)) not in tasks.get(owner, set()):
                            findings.append(
                                Finding(
                                    file,
                                    depends_lineno,
                                    f"group {number} depends on task {entry}, but "
                                    f"group {owner} has no task {entry}",
                                )
                            )
                    elif not ref:
                        findings.append(
                            Finding(
                                file,
                                depends_lineno,
                                f"group {number} has a 'Depends:' entry '{entry}' "
                                "that is neither 'none', WP-NNN nor N.M",
                            )
                        )
                    elif int(ref.group(1)) not in seen:
                        findings.append(
                            Finding(
                                file,
                                depends_lineno,
                                f"group {number} depends on {entry}, which is not "
                                "an earlier work package",
                            )
                        )
            if covers and (len(following) < 2 or not _COVERS_RE.match(following[1][1])):
                findings.append(
                    Finding(
                        file,
                        lineno,
                        f"group {number} has no 'Covers:' line after its 'Depends:' line",
                    )
                )
        touches = group_touches(lines, idx, covers)
        if touches:
            touches_lineno = touches[0] + 1
            touched = touches_entries(touches[1])
            if touched is None:
                findings.append(
                    Finding(
                        file,
                        touches_lineno,
                        f"group {number} has a malformed 'Touches:' line: each "
                        "entry is a relative path or glob in backticks, "
                        "separated by commas",
                    )
                )
            else:
                for path in _group_change_paths(lines, idx, own):
                    if not covered(path, touched):
                        findings.append(
                            Finding(
                                file,
                                touches_lineno,
                                f"group {number} changes '{path}', which its "
                                "'Touches:' line does not cover",
                            )
                        )
        seen.add(number)
    return findings


def _skips_specs(change_dir: Path) -> bool:
    config = change_dir / ".openspec.yaml"
    return config.is_file() and any(
        _SKIP_SPECS_RE.match(line)
        for line in config.read_text(encoding="utf-8").splitlines()
    )


def change_schema(change_dir: Path) -> str:
    """The schema a change's own .openspec.yaml names; `spec-driven` when it
    names none, as OpenSpec itself reads it."""
    config = change_dir / ".openspec.yaml"
    if not config.is_file():
        return "spec-driven"
    for line in config.read_text(encoding="utf-8").splitlines():
        match = _SCHEMA_RE.match(line)
        if match:
            return match.group(1).strip("'\"")
    return "spec-driven"


def _schema_lineno(change_dir: Path) -> int:
    config = change_dir / ".openspec.yaml"
    if config.is_file():
        for lineno, line in enumerate(
            config.read_text(encoding="utf-8").splitlines(), 1
        ):
            if _SCHEMA_RE.match(line):
                return lineno
    return 1


# The settings whose value the check validates, each with the line that
# names it and the values it accepts. The sets live in change_settings.py,
# which resolves them; this check only rejects a value outside one.
_SETTINGS = (
    ("loop", change_settings.LOOP_RE, change_settings.LOOPS),
    ("autonomy", change_settings.AUTONOMY_RE, change_settings.AUTONOMIES),
    ("testing", change_settings.TESTING_RE, change_settings.TESTINGS),
    ("refine", change_settings.REFINE_RE, change_settings.REFINES),
    ("decisions", change_settings.DECISIONS_RE, change_settings.DECISIONS),
)


def _check_settings(change_dir: Path) -> list[Finding]:
    """A `loop:`, `autonomy:`, `testing:`, `refine:` or `decisions:` value
    outside the set its setting accepts, a `parallel:` value that is not a positive integer,
    a `grants:` value `change_settings.parse_grants` rejects, and a
    `workflow:` line `change_settings.choose_workflow` cannot honor, each
    reported at the line that names it."""
    config = change_dir / ".openspec.yaml"
    if not config.is_file():
        return []
    findings: list[Finding] = []
    for lineno, line in enumerate(config.read_text(encoding="utf-8").splitlines(), 1):
        for name, pattern, accepted in _SETTINGS:
            match = pattern.match(line)
            if not match:
                continue
            value = change_settings.unquote(match.group(1))
            if value not in accepted:
                findings.append(
                    Finding(
                        str(config),
                        lineno,
                        f"unknown {name} '{value}': "
                        f"the {name}: line takes {', '.join(accepted)}",
                    )
                )
        grants = change_settings.GRANTS_RE.match(line)
        if grants:
            try:
                change_settings.parse_grants(change_settings.unquote(grants.group(1)))
            except ValueError as error:
                findings.append(Finding(str(config), lineno, str(error)))
        if change_settings.WORKFLOW_RE.match(line):
            try:
                change_settings.choose_workflow(change_dir)
            except ValueError as error:
                findings.append(Finding(str(config), lineno, str(error)))
        parallel = change_settings.PARALLEL_RE.match(line)
        if parallel:
            value = change_settings.unquote(parallel.group(1))
            if not value.isdigit() or int(value) < 1:
                findings.append(
                    Finding(
                        str(config),
                        lineno,
                        f"parallel '{value}': the parallel: line takes a "
                        "positive integer",
                    )
                )
    return findings


def _check_refine(change_dir: Path) -> list[Finding]:
    """A malformed verdict line in `refine.md`. The format lives in
    refine.py."""
    record = change_dir / refine.FILENAME
    if not record.is_file():
        return []
    return [
        Finding(str(record), lineno, message)
        for lineno, message in refine.check(record.read_text(encoding="utf-8"))
    ]


def _check_decisions(change_dir: Path) -> list[Finding]:
    """A malformed `decisions.md`, reported the way a malformed `tasks.md`
    is. The format itself lives in decisions.py."""
    log = change_dir / decisions.FILENAME
    if not log.is_file():
        return []
    return [
        Finding(str(log), lineno, message)
        for lineno, message in decisions.check(log.read_text(encoding="utf-8"))
    ]


def check_change(change_dir: Path) -> list[Finding]:
    """Checks a change folder by the schema its .openspec.yaml names."""
    findings: list[Finding] = _check_settings(change_dir)
    findings.extend(_check_decisions(change_dir))
    findings.extend(_check_refine(change_dir))
    schema = change_schema(change_dir)
    if schema not in SCHEMAS:
        findings.append(
            Finding(
                str(change_dir / ".openspec.yaml"),
                _schema_lineno(change_dir),
                f"unknown schema '{schema}': the task format knows "
                + ", ".join(SCHEMAS),
            )
        )
        return findings
    if schema == "poc" and not _skips_specs(change_dir):
        findings.append(
            Finding(
                str(change_dir / ".openspec.yaml"),
                1,
                "a poc change sets 'skip_specs: true': it has no spec deltas",
            )
        )
    tasks_md = change_dir / "tasks.md"
    if schema == "strict":
        # Work packages are written before tasks.md, so they are checked
        # whether or not the index exists yet.
        if tasks_md.is_file():
            findings.extend(
                check_index(
                    tasks_md.read_text(encoding="utf-8"), str(tasks_md), change_dir
                )
            )
        for work_package in sorted((change_dir / "workpackages").glob("WP-*.md")):
            findings.extend(
                check_work_package(
                    work_package.read_text(encoding="utf-8"), str(work_package)
                )
            )
        return findings
    if not tasks_md.is_file():
        return findings
    text = tasks_md.read_text(encoding="utf-8")
    if schema in ("lean", "poc"):
        findings.extend(
            check_lean_groups(
                text,
                str(tasks_md),
                covers=schema == "lean" and not _skips_specs(change_dir),
                own=change_dir.as_posix(),
            )
        )
    findings.extend(check_tasks_md(text, str(tasks_md)))
    return findings


def check_path(path: Path) -> list[Finding]:
    """A change folder, or a change's tasks.md, checked by the change's own
    schema."""
    if path.name == "tasks.md" and path.is_file():
        return check_change(path.parent)
    is_change = path.is_dir() and any(
        (path / name).is_file() for name in (".openspec.yaml", "tasks.md")
    )
    if not is_change:
        return [
            Finding(str(path), 1, "is neither a change folder nor a change's tasks.md")
        ]
    return check_change(path)


def open_changes(root: Path) -> list[Path]:
    """Every change folder under `<root>/openspec/changes/`, the archive
    aside, in name order."""
    changes = root / "openspec" / "changes"
    if not changes.is_dir():
        return []
    return sorted(p for p in changes.iterdir() if p.is_dir() and p.name != "archive")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="task_format",
        description="Check OpenSpec changes against the shared task format.",
    )
    parser.add_argument(
        "paths", nargs="*", type=Path, help="change folders or tasks.md files"
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="the repository whose open changes are checked when no path is given",
    )
    args = parser.parse_args(argv)
    targets: list[Path] = args.paths or open_changes(args.root)
    findings: list[Finding] = []
    for target in targets:
        findings.extend(check_path(target))
    for finding in dict.fromkeys(findings):
        print(finding, file=sys.stderr)
    if findings:
        return 1
    print(f"Checked {len(targets)} change(s); the task format holds.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
