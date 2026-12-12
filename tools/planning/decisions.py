"""The `decisions.md` log a change folder may carry, and its check.

A run that decides something for itself records each judgment it made, and
each work package it parked, in `decisions.md` beside `tasks.md`, so a
person can review them before the change lands. The file is an optional
`# Decisions` title and free text, then one section per entry:

    ## D-001 -- 2026-10-11 -- 3.1 Read the config -- open
    What: kept the old output and added a second line.
    Why: a caller parses the first line; changing it breaks a promise.

    ## D-002 -- 2026-10-11 -- WP-003 Report the summary -- parked
    What: parked: the diff held a value that looks like a credential.
    Why: a hard stop; no level resolves it.
    Stash: 1a2b3c4 "parked: WP-003 Report the summary"

The heading is `## D-NNN -- <date> -- <scope> -- <status>`: the date is
YYYY-MM-DD, the scope a work package `WP-NNN`, a task `N.M`, `proposal`
for a question asked while the change was written, or `verify` for a finding
the verify cap recorded, the status last.
Numbers start at `D-001` and rise without a gap. A decision's status is
`open`, `accepted`, `changed` or `defaulted`; a parking's is `parked` or
`reopened`. `defaulted` records a run's own recommendation, standing until a
person reviews it; `accepted` means a person agreed.
Every entry carries a `What:` and a `Why:` line, and a parking also a
`Stash:` line recording the stash commit and its message, and, where
finished tasks were unticked because the stash holds their work, an
`Unticked: <N.M>, <N.M>` line naming them. A restored
parking carries a `Restored: <date>` line, and an entry a person has
reviewed carries a `Reviewed: <date> -- <their answer>` line, written by
`openspec-walkthrough`; a body line this module does not know is ignored
rather than reported. Any other `## ` heading is malformed.

`open` and `parked` entries block archiving: each is owed a person's review
first. A `defaulted` entry is open to review but not owed one, so it never
blocks.

The module imports nothing from task_format.py, which imports it.

    uv run python -m tools.planning.decisions check <folder-or-file>
    uv run python -m tools.planning.decisions open <folder>

`check` prints `decisions.md:<line>: <message>` per finding and exits 1 if
there is any; a folder without the file is clean. `open` runs that check
first and fails on any finding, so an entry whose heading does not parse
cannot slip past it; otherwise it prints `D-NNN -- <scope> -- <status>` per
blocking entry and exits 1 if there is any. A usage error, including a path
that does not exist, exits 2.
"""

from __future__ import annotations

import argparse
import re
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

DECISION_STATUSES = ("open", "accepted", "changed", "defaulted")
PARKING_STATUSES = ("parked", "reopened")
BLOCKING_STATUSES = ("open", "parked")
FILENAME = "decisions.md"

_HEADING_RE = re.compile(
    r"^## D-(\d{3}) -- (\d{4}-\d{2}-\d{2}) -- (.+) -- ([^\s].*?)\s*$"
)
# What an entry may be about: a work package, one of its tasks, the proposal,
# for a question asked while the change was written, or `verify`, for a
# finding the verify cap recorded.
_SCOPE_RE = re.compile(r"^(WP-\d{3}|\d+\.\d+|proposal|verify)\b")
_ACCEPTED = (
    "decision: "
    + ", ".join(DECISION_STATUSES)
    + "; parking: "
    + ", ".join(PARKING_STATUSES)
)


@dataclass(frozen=True)
class Entry:
    number: int
    line: int
    date: str
    scope: str
    status: str


def _sections(text: str) -> list[tuple[int, str, list[str]]]:
    """Every `## ` section as (1-based line, heading, body lines)."""
    sections: list[tuple[int, str, list[str]]] = []
    for lineno, line in enumerate(text.splitlines(), start=1):
        if line.startswith("## "):
            sections.append((lineno, line, []))
        elif sections:
            sections[-1][2].append(line)
    return sections


def entries(text: str) -> list[Entry]:
    """The well-headed entries of the log, in file order."""
    found: list[Entry] = []
    for lineno, heading, _body in _sections(text):
        match = _HEADING_RE.match(heading)
        if match:
            found.append(
                Entry(
                    int(match.group(1)),
                    lineno,
                    match.group(2),
                    match.group(3),
                    match.group(4),
                )
            )
    return found


def blocking(found: list[Entry]) -> list[Entry]:
    """The entries owed a review before archiving: `open` decisions and `parked` ones.

    A `defaulted` entry is open to review but not owed one, so it is not listed.
    """
    return [entry for entry in found if entry.status in BLOCKING_STATUSES]


def _has_line(body: list[str], label: str) -> bool:
    return any(line.startswith(label) for line in body)


def check(text: str) -> list[tuple[int, str]]:
    """Every way the log breaks its format, as (1-based line, message)."""
    findings: list[tuple[int, str]] = []
    expected = 1
    for lineno, heading, body in _sections(text):
        match = _HEADING_RE.match(heading)
        if not match:
            findings.append(
                (
                    lineno,
                    "malformed entry heading: expected "
                    "'## D-NNN -- <date> -- <scope> -- <status>'",
                )
            )
            continue
        number = int(match.group(1))
        label = f"D-{number:03d}"
        scope = match.group(3)
        status = match.group(4)
        if number != expected:
            findings.append((lineno, f"{label}: expected D-{expected:03d}"))
        expected = number + 1
        if status not in DECISION_STATUSES + PARKING_STATUSES:
            findings.append(
                (lineno, f"{label}: unknown status '{status}': expected {_ACCEPTED}")
            )
        for key in ("What:", "Why:"):
            if not _has_line(body, key):
                findings.append((lineno, f"{label}: missing a '{key}' line"))
        if not _SCOPE_RE.match(scope):
            findings.append(
                (
                    lineno,
                    f"{label}: scope '{scope}' is neither a work package "
                    "'WP-NNN', a task 'N.M', 'proposal' nor 'verify'",
                )
            )
        if status in PARKING_STATUSES and not _has_line(body, "Stash:"):
            findings.append(
                (lineno, f"{label}: a {status} entry needs a 'Stash:' line")
            )
    return findings


def log_path(target: Path) -> Path:
    """The log a target names: a folder's `decisions.md`, or the file
    itself."""
    return target / FILENAME if target.is_dir() else target


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="decisions",
        description="Check a change's decision log, or list what blocks archiving.",
    )
    parser.add_argument("command", choices=["check", "open"])
    parser.add_argument("target", type=Path, help="a change folder or its log")
    args = parser.parse_args(argv)
    if not args.target.exists():
        print(f"decisions: {args.target}: no such file or folder", file=sys.stderr)
        return 2
    path = log_path(args.target)
    if not path.is_file():
        return 0
    text = path.read_text(encoding="utf-8")
    findings = check(text)
    for lineno, message in findings:
        print(f"{FILENAME}:{lineno}: {message}")
    if findings:
        return 1
    if args.command == "check":
        return 0
    blocked = blocking(entries(text))
    for entry in blocked:
        print(f"D-{entry.number:03d} -- {entry.scope} -- {entry.status}")
    return 1 if blocked else 0


if __name__ == "__main__":
    sys.exit(main())
