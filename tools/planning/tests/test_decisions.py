"""The decision log a change folder may carry, and its check."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.planning import decisions

GOOD = """# Decisions

## D-001 -- 2026-10-11 -- 3.1 Read the config -- accepted
What: kept the old output and added a second line.
Why: a caller parses the first line; changing it breaks a promise.

## D-002 -- 2026-10-11 -- WP-003 Report the summary -- parked
What: parked: the diff held a value that looks like a credential.
Why: a hard stop; no level resolves it.
Stash: 1a2b3c4 "parked: WP-003 Report the summary"

## D-003 -- 2026-10-11 -- proposal -- open
What: wrote the change on the lean schema.
Why: it changes no recorded data format.
"""


def _messages(text: str) -> list[str]:
    return [message for _line, message in decisions.check(text)]


def test_check() -> None:
    # A well-formed log, its entries and what blocks archiving.
    assert decisions.check(GOOD) == []
    found = decisions.entries(GOOD)
    assert [e.number for e in found] == [1, 2, 3]
    assert [e.status for e in found] == ["accepted", "parked", "open"]
    assert [e.number for e in decisions.blocking(found)] == [2, 3]

    # No log at all is clean, and so is a log with no entry yet.
    assert decisions.check("") == []
    assert decisions.check("# Decisions\n\nNothing decided yet.\n") == []

    # A heading that does not parse is malformed, and nothing else is read
    # out of it.
    bad = GOOD.replace(
        "## D-001 -- 2026-10-11 -- 3.1 Read the config -- accepted", "## D-1 -- today"
    )
    assert any("malformed entry heading" in m for m in _messages(bad))

    # A gap in the numbering.
    gap = GOOD.replace("## D-002", "## D-004")
    assert any("D-004: expected D-002" in m for m in _messages(gap))

    # An unknown status.
    status = GOOD.replace("-- proposal -- open", "-- proposal -- pending")
    assert any("unknown status 'pending'" in m for m in _messages(status))
    assert any("accepted" in m and "reopened" in m for m in _messages(status))

    # A missing reason, and a missing What:, each reported against its entry.
    no_why = GOOD.replace(
        "Why: a caller parses the first line; changing it breaks a promise.\n", ""
    )
    assert [
        (line, message)
        for line, message in decisions.check(no_why)
        if "Why:" in message
    ] == [(3, "D-001: missing a 'Why:' line")]
    no_what = GOOD.replace("What: wrote the change on the lean schema.\n", "")
    assert any("D-003: missing a 'What:' line" in m for m in _messages(no_what))

    # A scope that is neither a work package, a task nor the proposal.
    scope = GOOD.replace("-- proposal -- open", "-- the parser -- open")
    assert any("scope" in m and "D-003" in m for m in _messages(scope))

    # A parking needs the stash it can be restored from.
    no_stash = GOOD.replace('Stash: 1a2b3c4 "parked: WP-003 Report the summary"\n', "")
    assert any(
        "D-002: a parked entry needs a 'Stash:' line" in m for m in _messages(no_stash)
    )

    # A reopened parking keeps its stash line: the next run restores that
    # stash once, so losing the line loses the work.
    reopened = GOOD.replace(
        "WP-003 Report the summary -- parked", "WP-003 Report the summary -- reopened"
    )
    assert decisions.check(reopened) == []
    assert [e.number for e in decisions.blocking(decisions.entries(reopened))] == [3]
    lost = reopened.replace('Stash: 1a2b3c4 "parked: WP-003 Report the summary"\n', "")
    assert any(
        "D-002: a reopened entry needs a 'Stash:' line" in m for m in _messages(lost)
    )


def test_log_path(tmp_path: Path) -> None:
    # A folder is read through its decisions.md; a file is read as it is.
    folder = tmp_path / "change"
    folder.mkdir()
    assert decisions.log_path(folder) == folder / "decisions.md"
    log = folder / "decisions.md"
    log.write_text(GOOD, encoding="utf-8")
    assert decisions.log_path(log) == log


def test_open_command(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    folder = tmp_path / "change"
    folder.mkdir()

    # A change with no log at all: both commands pass and say nothing.
    assert decisions.main(["check", str(folder)]) == 0
    assert decisions.main(["open", str(folder)]) == 0
    assert capsys.readouterr().out == ""

    log = folder / "decisions.md"
    log.write_text(GOOD, encoding="utf-8")

    # `check` passes on a well-formed log; `open` names the two entries
    # nobody has reviewed and fails.
    assert decisions.main(["check", str(folder)]) == 0
    assert capsys.readouterr().out == ""
    assert decisions.main(["open", str(folder)]) == 1
    out = capsys.readouterr().out.splitlines()
    assert out == [
        "D-002 -- WP-003 Report the summary -- parked",
        "D-003 -- proposal -- open",
    ]

    # A log whose entries are all reviewed blocks nothing.
    reviewed = GOOD.replace(" -- parked", " -- reopened").replace(
        "-- proposal -- open", "-- proposal -- accepted"
    )
    log.write_text(reviewed, encoding="utf-8")
    assert decisions.main(["open", str(folder)]) == 0
    assert capsys.readouterr().out == ""

    # A malformed log fails `open` as a finding, never as a blocking entry,
    # so an entry whose heading does not parse cannot slip past it.
    log.write_text(GOOD.replace("## D-002", "## D-2"), encoding="utf-8")
    assert decisions.main(["open", str(folder)]) == 1
    malformed = capsys.readouterr().out
    assert "decisions.md:7: malformed entry heading" in malformed
    assert "parked" not in malformed

    # The log may be named directly, and a path that is not there is a
    # usage error rather than a clean run.
    log.write_text(GOOD, encoding="utf-8")
    assert decisions.main(["check", str(log)]) == 0
    assert decisions.main(["check", str(folder / "absent.md")]) == 2
    assert "no such file or folder" in capsys.readouterr().err


def test_defaulted_heading_parses() -> None:
    # A decision a run made by its own recommendation, for a person to
    # review later, is recorded as `defaulted` and parses like any other.
    defaulted = GOOD.replace("-- proposal -- open", "-- proposal -- defaulted")
    assert decisions.check(defaulted) == []
    assert [e.status for e in decisions.entries(defaulted)] == [
        "accepted",
        "parked",
        "defaulted",
    ]


def test_defaulted_entry_does_not_block(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    folder = tmp_path / "change"
    folder.mkdir()
    log = folder / "decisions.md"

    # A log of defaulted and accepted entries blocks nothing: `open` passes
    # and says nothing.
    reviewed = (
        GOOD.replace(
            "WP-003 Report the summary -- parked",
            "WP-003 Report the summary -- defaulted",
        )
        .replace('Stash: 1a2b3c4 "parked: WP-003 Report the summary"\n', "")
        .replace("-- proposal -- open", "-- proposal -- accepted")
    )
    log.write_text(reviewed, encoding="utf-8")
    assert decisions.main(["open", str(folder)]) == 0
    assert capsys.readouterr().out == ""

    # Beside a defaulted entry, a parked one is named alone.
    parked = GOOD.replace("-- proposal -- open", "-- proposal -- defaulted")
    log.write_text(parked, encoding="utf-8")
    assert decisions.main(["open", str(folder)]) == 1
    assert capsys.readouterr().out.splitlines() == [
        "D-002 -- WP-003 Report the summary -- parked",
    ]


def test_verify_scope_is_well_formed(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # The capped verify pass records each finding still standing as an
    # `open` entry with the scope `verify`: the check accepts it and `open`
    # names it.
    capped = """# Decisions

## D-001 -- 2026-11-20 -- verify -- open
What: CRITICAL: the report omits a change -- tools/planning/status.py:42.
Why: the verify cap was reached with this finding still standing.
"""
    assert decisions.check(capped) == []
    assert [e.scope for e in decisions.entries(capped)] == ["verify"]

    folder = tmp_path / "change"
    folder.mkdir()
    (folder / "decisions.md").write_text(capped, encoding="utf-8")
    assert decisions.main(["check", str(folder)]) == 0
    assert capsys.readouterr().out == ""
    assert decisions.main(["open", str(folder)]) == 1
    assert capsys.readouterr().out.splitlines() == ["D-001 -- verify -- open"]

    # A scope that merely starts like the word is still rejected.
    assert any(
        "scope" in m
        for m in _messages(capped.replace("-- verify --", "-- verifying --"))
    )
