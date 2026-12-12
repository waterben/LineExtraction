"""The ADR check: every ADR has its number, title and sections, is listed, and
stays in its repository's range."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.agents import adr_index

ADR = """\
# ADR 0001: Something is now true

Status: Accepted
Date: 2026-10-11

## Context

Why.

## Decision

What.

## Consequences

What follows.
"""


def _adr_dir(tmp_path: Path, adrs: dict[str, str], index: str | None) -> Path:
    folder = tmp_path / "docs/adr"
    folder.mkdir(parents=True)
    for name, text in adrs.items():
        (folder / name).write_text(text, encoding="utf-8")
    if index is not None:
        (folder / "README.md").write_text(index, encoding="utf-8")
    return folder


def _messages(folder: Path) -> list[str]:
    return [str(f) for f in adr_index.check_adrs(folder)]


def test_index_and_sections(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    good = _adr_dir(tmp_path / "good", {"0001-x.md": ADR}, "- [0001](0001-x.md)\n")
    assert _messages(good) == []

    # An ADR the index does not link.
    unlisted = _adr_dir(
        tmp_path / "unlisted",
        {"0001-x.md": ADR, "0002-x.md": ADR},
        "- [0001](0001-x.md)\n",
    )
    assert [m for m in _messages(unlisted) if "0002-x.md" in m and "index" in m]

    # A link elsewhere, or one inside a fenced block, does not index an ADR.
    elsewhere = _adr_dir(
        tmp_path / "elsewhere",
        {"0001-x.md": ADR},
        "[a](../other/0001-x.md)\n\n```\n[b](0001-x.md)\n```\n",
    )
    assert any("0001-x.md" in m and "index" in m for m in _messages(elsewhere))

    # An ADR without Consequences, and one with its sections out of order.
    no_consequences = ADR.split("## Consequences")[0]
    missing = _adr_dir(
        tmp_path / "missing", {"0001-x.md": no_consequences}, "[a](0001-x.md)"
    )
    assert any("0001-x.md" in m and "Consequences" in m for m in _messages(missing))
    swapped = ADR.replace("## Context", "## TMP").replace("## Decision", "## Context")
    swapped = swapped.replace("## TMP", "## Decision")
    order = _adr_dir(tmp_path / "order", {"0001-x.md": swapped}, "[a](0001-x.md)")
    assert any("out of order" in m for m in _messages(order))

    # ADRs with no index at all, and a misnamed file.
    no_index = _adr_dir(tmp_path / "no-index", {"0001-x.md": ADR}, None)
    assert any("README.md" in m and "does not exist" in m for m in _messages(no_index))
    misnamed = _adr_dir(tmp_path / "misnamed", {"1-x.md": ADR}, "")
    assert any("1-x.md" in m and "NNNN-<slug>.md" in m for m in _messages(misnamed))

    # The command line exits 1 on findings and 0 on a clean repository.
    assert adr_index.main(["--root", str(tmp_path / "unlisted")]) == 1
    assert "0002-x.md" in capsys.readouterr().err
    assert adr_index.main(["--root", str(tmp_path / "good")]) == 0


def test_committed_adrs_are_clean() -> None:
    root = Path(__file__).resolve().parents[3]
    adr_dir = root / adr_index.ADR_DIR
    assert (adr_dir / "README.md").is_file()
    assert (adr_dir / "template.md").is_file()
    # A render holds no template record, so the shipped test cannot require one.
    assert adr_index.check_adrs(adr_dir, root=root) == []


def test_a_duplicate_number_is_reported(tmp_path: Path) -> None:
    """Two files sharing a number are both reported, each naming the other."""
    folder = _adr_dir(
        tmp_path,
        {
            "0015-local-proof.md": ADR.replace("0001", "0015"),
            "0015-sim-time.md": ADR.replace("0001", "0015"),
            "0016-x.md": ADR.replace("0001", "0016"),
        },
        "[a](0015-local-proof.md) [b](0015-sim-time.md) [c](0016-x.md)",
    )
    messages = sorted(_messages(folder))
    assert len(messages) == 2
    first, second = messages
    assert first.startswith("docs/adr/0015-local-proof.md:")
    assert "shares number 0015 with docs/adr/0015-sim-time.md" in first
    assert second.startswith("docs/adr/0015-sim-time.md:")
    assert "shares number 0015 with docs/adr/0015-local-proof.md" in second


def test_a_title_naming_another_number_is_reported(tmp_path: Path) -> None:
    """A title naming another number, or no `# ADR NNNN:` title, is reported."""
    wrong = ADR.replace("ADR 0001", "ADR 0016")
    untitled = ADR.replace("# ADR 0001:", "# Something")
    folder = _adr_dir(
        tmp_path,
        {
            "0001-x.md": wrong,
            "0002-x.md": untitled,
            "0003-x.md": ADR.replace("0001", "0003"),
        },
        "[a](0001-x.md) [b](0002-x.md) [c](0003-x.md)",
    )
    messages = _messages(folder)
    assert len(messages) == 2
    assert messages[0].startswith("docs/adr/0001-x.md:1:")
    assert "titled 'ADR 0016'" in messages[0]
    assert "numbered 0001" in messages[0]
    assert messages[1].startswith("docs/adr/0002-x.md:")
    assert "is not titled '# ADR 0002: <decision>'" in messages[1]


def test_a_title_inside_a_code_fence_is_ignored(tmp_path: Path) -> None:
    """A `# ` line inside a fenced block is not the title; the real title after
    it decides."""
    fenced = "```\n# ADR 0016: not the title\n```\n\n" + ADR
    folder = _adr_dir(tmp_path, {"0001-x.md": fenced}, "[a](0001-x.md)")
    assert _messages(folder) == []
    wrong = "```\n# ADR 0001: not the title\n```\n\n" + ADR.replace("0001", "0016")
    folder = _adr_dir(tmp_path / "wrong", {"0001-x.md": wrong}, "[a](0001-x.md)")
    messages = _messages(folder)
    assert len(messages) == 1
    assert messages[0].startswith("docs/adr/0001-x.md:5:")
    assert "numbered 0001" in messages[0]


def test_a_record_with_no_heading_is_reported(tmp_path: Path) -> None:
    """A file with no `# ` heading has no title, and is reported at line 1."""
    body = ADR.split("\n", 1)[1]
    folder = _adr_dir(tmp_path, {"0001-x.md": body}, "[a](0001-x.md)")
    assert _messages(folder) == [
        "docs/adr/0001-x.md:1: has no '# ADR 0001: <decision>' title"
    ]


def test_a_byte_order_mark_before_the_title_is_accepted(tmp_path: Path) -> None:
    """An editor's byte-order mark is not part of the title."""
    folder = tmp_path / "docs/adr"
    folder.mkdir(parents=True)
    (folder / "0001-x.md").write_bytes(b"\xef\xbb\xbf" + ADR.encode())
    (folder / "README.md").write_text("[a](0001-x.md)", encoding="utf-8")
    assert _messages(folder) == []


def test_three_records_sharing_a_number_each_name_both_others(tmp_path: Path) -> None:
    names = ("0015-a.md", "0015-b.md", "0015-c.md")
    folder = _adr_dir(tmp_path, _numbered(*names), _index(*names))
    messages = _messages(folder)
    assert len(messages) == 6
    for name in names:
        for other in names:
            if other != name:
                assert (
                    f"docs/adr/{name}:1: shares number 0015 with docs/adr/{other}"
                    in messages
                )


def _numbered(*names: str) -> dict[str, str]:
    return {name: ADR.replace("0001", name[:4]) for name in names}


def _index(*names: str) -> str:
    return " ".join(f"[{name[:4]}]({name})" for name in names)


def _answers(root: Path, body: str) -> None:
    answers = root / ".agents/selection.toml"
    answers.parent.mkdir(parents=True, exist_ok=True)
    answers.write_text(body, encoding="utf-8")


def _range_messages(root: Path) -> list[str]:
    return [str(f) for f in adr_index.check_adrs(root / adr_index.ADR_DIR, root=root)]


def test_the_template_keeps_its_records_below_0100(tmp_path: Path) -> None:
    """With no answers file the repository is the template: 0100 and up is
    a project's range."""
    names = ("0017-x.md", "0099-y.md", "0100-z.md")
    _adr_dir(tmp_path, _numbered(*names), _index(*names))
    assert _range_messages(tmp_path) == [
        "docs/adr/0100-z.md:1: is numbered 0100 or above, a project's range; "
        "the template's records stay below 0100"
    ]


def test_a_project_record_below_0100_is_reported(tmp_path: Path) -> None:
    """In a generated repository a record below 0100 must be one the list
    names; any other is a project's and is told to renumber from 0100."""
    names = ("0001-x.md", "0017-y.md", "0018-own.md", "0100-mine.md")
    _adr_dir(tmp_path, _numbered(*names), _index(*names))
    _answers(tmp_path, 'template_adrs = ["0001-x.md", "0017-y.md"]\n')
    assert _range_messages(tmp_path) == [
        "docs/adr/0018-own.md:1: is numbered below 0100 but is not one of the "
        "template's records; renumber it from 0100"
    ]


def test_an_answers_file_without_the_list_checks_no_range(tmp_path: Path) -> None:
    """An older answers file fails no range, at either end of it; duplicates
    are still checked."""
    names = ("0018-own.md", "0100-mine.md")
    _adr_dir(tmp_path, _numbered(*names), _index(*names))
    _answers(tmp_path, 'name = "demo"\n')
    assert _range_messages(tmp_path) == []

    # The duplicates are still found: a second record numbered 0018 is
    # reported, and no range finding comes with it.
    for name, text in _numbered("0018-twin.md").items():
        (tmp_path / "docs/adr" / name).write_text(text, encoding="utf-8")
    (tmp_path / "docs/adr/README.md").write_text(
        _index("0018-own.md", "0018-twin.md", "0100-mine.md"), encoding="utf-8"
    )
    assert _range_messages(tmp_path) == [
        "docs/adr/0018-own.md:1: shares number 0018 with docs/adr/0018-twin.md",
        "docs/adr/0018-twin.md:1: shares number 0018 with docs/adr/0018-own.md",
    ]


def test_a_malformed_answers_file_is_a_finding(tmp_path: Path) -> None:
    """A `template_adrs` that is not a list of ADR file names, or a file that is
    not TOML or not UTF-8, is one finding rather than a crash or a range
    finding for every record."""
    _adr_dir(tmp_path, _numbered("0001-x.md"), _index("0001-x.md"))
    bodies = (
        b'template_adrs = "0001-x.md"\n',
        b"template_adrs = [1]\n",
        b'template_adrs = ["docs/adr/0001-x.md"]\n',
        b'template_adrs = ["0001-X.md"]\n',
        b"= =",
        b"\xff",
    )
    answers = tmp_path / ".agents/selection.toml"
    answers.parent.mkdir(parents=True, exist_ok=True)
    for body in bodies:
        answers.write_bytes(body)
        messages = _range_messages(tmp_path)
        assert len(messages) == 1, body
        assert messages[0].startswith(".agents/selection.toml:1:"), body
        answers.unlink()
    _answers(tmp_path, 'template_adrs = ["docs/adr/0001-x.md"]\n')
    assert "such as 0001-x.md" in _range_messages(tmp_path)[0]


def test_the_command_line_holds_records_to_their_range(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """`main` passes the repository root, so the range is checked from the
    command line as well as from `check_adrs`."""
    template = tmp_path / "template"
    _adr_dir(template, _numbered("0100-z.md"), _index("0100-z.md"))
    assert adr_index.main(["--root", str(template)]) == 1
    assert "0100-z.md" in capsys.readouterr().err

    project = tmp_path / "project"
    _adr_dir(project, _numbered("0018-own.md"), _index("0018-own.md"))
    _answers(project, "template_adrs = []\n")
    assert adr_index.main(["--root", str(project)]) == 1
    assert "0018-own.md" in capsys.readouterr().err


def test_an_answers_file_without_the_list_prints_a_note(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """An older answers file fails nothing, and `main` says why no range is
    held: the note is on standard output and the exit code stays 0."""
    names = ("0018-own.md", "0100-mine.md")
    _adr_dir(tmp_path, _numbered(*names), _index(*names))
    _answers(tmp_path, 'name = "demo"\n')
    assert adr_index.main(["--root", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "no template_adrs" in out
    assert "no record is held to its range" in out
    assert "ADR index contract passed." in out


def test_a_listed_or_absent_answers_file_prints_no_note(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """The template has no answers file, and a file with the list, even an
    empty one, holds every record to its range: neither needs a note."""
    template = tmp_path / "template"
    _adr_dir(template, _numbered("0001-x.md"), _index("0001-x.md"))
    assert adr_index.main(["--root", str(template)]) == 0
    project = tmp_path / "project"
    _adr_dir(project, _numbered("0001-x.md"), _index("0001-x.md"))
    _answers(project, 'template_adrs = ["0001-x.md"]\n')
    assert adr_index.main(["--root", str(project)]) == 0
    assert "note:" not in capsys.readouterr().out


def _with_status(status: str, number: str = "0001") -> str:
    return ADR.replace("# ADR 0001", f"# ADR {number}").replace(
        "Status: Accepted", f"Status: {status}"
    )


def _row(number: str, name: str, status: str) -> str:
    return f"| [{number}]({name}) | Something | {status} |\n"


def _status_messages(tmp_path: Path, record: str, rows: str) -> list[str]:
    folder = _adr_dir(tmp_path, {"0001-x.md": record}, rows)
    return [m for m in _messages(folder) if "status" in m]


def test_a_status_missing_from_the_index_is_reported(tmp_path: Path) -> None:
    messages = _status_messages(
        tmp_path,
        _with_status("Accepted; extended by [ADR 0026](0026-y.md)"),
        _row("0001", "0001-x.md", "Accepted"),
    )
    assert len(messages) == 1
    assert messages[0].startswith("docs/adr/0001-x.md:3:")
    assert "extended by 0026" in messages[0] and "Accepted" in messages[0]


def test_a_status_missing_from_the_record_is_reported(tmp_path: Path) -> None:
    messages = _status_messages(
        tmp_path,
        _with_status("Accepted"),
        _row("0001", "0001-x.md", "Accepted; superseded by [0030](0030-z.md)"),
    )
    assert len(messages) == 1
    assert "superseded by 0030" in messages[0]


def test_a_different_leading_word_is_reported(tmp_path: Path) -> None:
    assert _status_messages(
        tmp_path, _with_status("Proposed"), _row("0001", "0001-x.md", "Accepted")
    )


def test_a_wrapped_status_with_prose_is_the_same_status(tmp_path: Path) -> None:
    record = _with_status(
        "Accepted; extended by [ADR 0016](0016-a.md) and\n"
        "[ADR 0018](0018-b.md); superseded in part by [ADR 0022](0022-c.md),\n"
        "under which the weekly run changes"
    )
    row = _row(
        "0001",
        "0001-x.md",
        "Accepted; extended by [0018](0018-b.md) and [0016](0016-a.md); "
        "superseded in part by [0022](0022-c.md)",
    )
    assert _status_messages(tmp_path, record, row) == []


def test_per_module_statuses_compare_as_sets(tmp_path: Path) -> None:
    record = ADR.replace(
        "Status: Accepted\n",
        "Status: Accepted\nStatus: Accepted; extended by [ADR 0021](0021-a.md)\n",
    )
    rows = _row("0001", "0001-x.md", "Accepted") + _row(
        "0001", "0001-x.md", "Accepted; extended by [0021](0021-a.md)"
    )
    assert _status_messages(tmp_path, record, rows) == []
    # The index holding only one of the two variants is a difference.
    assert _status_messages(
        tmp_path / "one", record, _row("0001", "0001-x.md", "Accepted")
    )


def test_a_record_without_a_status_line_is_not_compared(tmp_path: Path) -> None:
    record = ADR.replace("Status: Accepted\n", "")
    assert (
        _status_messages(
            tmp_path, record, _row("0001", "0001-x.md", "Accepted; extended by 0026")
        )
        == []
    )


def test_a_record_without_an_index_row_is_not_compared(tmp_path: Path) -> None:
    assert (
        _status_messages(tmp_path, _with_status("Proposed"), "- [0001](0001-x.md)\n")
        == []
    )


@pytest.mark.parametrize(
    "record",
    [
        "Accepted; extended by [ADR 0026](0026-x.md), see ADR 0030 for why.",
        "Accepted; extended by [ADR 0026](0026-x.md). Revisited in 2026.",
        "Accepted; extended by [ADR 0026](0026-2026-plan.md)",
        "Accepted (amended 2026-11-01); extended by [ADR 0026](0026-x.md)",
        "Accepted, extended by [ADR 0026](0026-x.md)",
        "Accepted; extended by [ADR 0026](0026-x.md), which adds a level,\n"
        "and [ADR 0030](0030-y.md), which narrows it",
    ],
)
def test_prose_and_decoration_do_not_change_a_status(
    tmp_path: Path, record: str
) -> None:
    row = (
        _row("0001", "0001-x.md", "Accepted; extended by [0026](0026-x.md)")
        if "0030](" not in record
        else _row(
            "0001",
            "0001-x.md",
            "Accepted; extended by [0026](0026-x.md) and [0030](0030-y.md)",
        )
    )
    assert _status_messages(tmp_path, _with_status(record), row) == []


def test_a_superseded_status_compares_by_relation(tmp_path: Path) -> None:
    whole = _with_status("Superseded by [ADR 0030](0030-z.md)")
    assert (
        _status_messages(
            tmp_path / "same", whole, _row("0001", "0001-x.md", "Superseded by 0030")
        )
        == []
    )
    # Whole against partial is a difference, and so is a lead word.
    assert _status_messages(
        tmp_path / "part",
        whole,
        _row("0001", "0001-x.md", "Superseded in part by 0030"),
    )
    assert _status_messages(
        tmp_path / "lead",
        whole,
        _row("0001", "0001-x.md", "Accepted; superseded by 0030"),
    )


def test_an_index_row_without_a_closing_pipe_is_still_compared(
    tmp_path: Path,
) -> None:
    row = "| [0001](0001-x.md) | Something | Accepted; extended by 0026\n"
    assert _status_messages(tmp_path, _with_status("Accepted"), row)


def test_a_heading_after_a_status_is_not_part_of_it(tmp_path: Path) -> None:
    record = ADR.replace(
        "Status: Accepted\nDate: 2026-10-11\n", "Status: Accepted\n## Context 0030\n"
    )
    row = _row("0001", "0001-x.md", "Accepted")
    assert _status_messages(tmp_path, record, row) == []
