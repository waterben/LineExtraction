"""The architecture decision records' contract.

Every `docs/adr/NNNN-<slug>.md` carries the sections Context, Decision and
Consequences, in that order, and is linked from `docs/adr/README.md`, the
index. Any other Markdown file there but the index and `template.md` is
reported as misnamed, since it would otherwise escape the check.

No number names two records: two files sharing a four-digit number are both
reported, each naming the other. A record's first heading is its title, which
reads `# ADR NNNN: <decision>` and names its file's own number; a title that
names another number, or is not in that form, is reported.

Each repository's records stay in its own range. The template, which has no
`.agents/selection.toml`, numbers its records below 0100, and a record numbered
0100 or above is reported. A generated repository numbers its own records from
0100; its answers file lists, as `template_adrs`, the file names of the
records the template rendered into it, and a record below 0100 that the list
does not name is reported with the advice to renumber it from 0100. An answers
file without the list, one written before it existed, fails no range. A
`template_adrs` that is not a list of ADR file names such as `0001-x.md`, or an
answers file that is not TOML, is a finding of its own. This module reads the
file directly and does not depend on `tools/scaffold`.

A record's status is written twice, in its `Status:` line and in its row of the
index, and the two must say the same. Two statuses are the same when they carry
the same leading word and, for each of `extended by`, `superseded in part by`
and `superseded by`, name the same records; a status that wraps over lines, and
prose after the numbers, do not matter. A record or an index that states a
status more than once, as the template does for each module, is compared as a
set. A record with no `Status:` line, or no table row in the index, is not
compared.

    uv run python -m tools.agents.adr_index [--root <repository>]

It prints each finding as `<file>:<line>: <message>` and exits 1 on any.
"""

from __future__ import annotations

import argparse
import re
import sys
import tomllib
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

ADR_DIR = "docs/adr"
ADR_SECTIONS = ("Context", "Decision", "Consequences")
ANSWERS = ".agents/selection.toml"
# The first number of a generated repository's own records; the template's
# stay below it.
PROJECT_RANGE_START = 100

_ADR_NAME_RE = re.compile(r"^\d{4}-[a-z0-9][a-z0-9-]*\.md$")
_NOT_ADRS = ("README.md", "template.md")
_TITLE_RE = re.compile(r"^# ADR (\d{4}):")
_SECTION_RE = re.compile(r"^## (\S.*?)\s*$")
_FENCE_RE = re.compile(r"^ {0,3}(```|~~~)")
_LINK_TARGET_RE = re.compile(r"\]\(<?([^)#?\s>]+)")
_ROW_LINK_RE = re.compile(r"^\[[^\]]*\]\(<?([^)#?\s>]+)")
_STATUS_RE = re.compile(r"^Status:\s*(.*)$")
_RELATION_RE = re.compile(r"(extended by|superseded in part by|superseded by)", re.I)
_NUMBER_RE = re.compile(r"\b(\d{4})\b")
_LINK_RE = re.compile(r"\[(?:ADR\s+)?(\d{4})\]\([^)]*\)")
_SENTENCE_END_RE = re.compile(r"\.(?:\s|$)")
_UNESCAPED_PIPE_RE = re.compile(r"(?<!\\)\|")
_STATUS_COLUMN = 2

# A status as it is compared: the leading word and, per relation, the numbers.
Status = tuple[str, frozenset[tuple[str, str]]]


@dataclass(frozen=True)
class Finding:
    file: str
    line: int
    message: str

    def __str__(self) -> str:
        return f"{self.file}:{self.line}: {self.message}"


def check_sections(text: str, file: str, expected: Sequence[str]) -> list[Finding]:
    """Every expected second-level section is present, in the given order;
    other second-level sections may sit between them. Headings inside a
    fenced block are not sections."""
    found: list[tuple[str, int]] = []
    fence: str | None = None
    for lineno, line in enumerate(text.splitlines(), start=1):
        opener = _FENCE_RE.match(line)
        if opener and fence in (None, opener.group(1)):
            fence = None if fence else opener.group(1)
            continue
        match = None if fence else _SECTION_RE.match(line)
        if match and match.group(1) in expected:
            found.append((match.group(1), lineno))
    findings: list[Finding] = []
    names = [name for name, _ in found]
    for section in expected:
        if section not in names:
            findings.append(Finding(file, 1, f"has no '## {section}' section"))
    present = [name for name in expected if name in names]
    last = -1
    for name, lineno in found:
        position = present.index(name)
        if position < last:
            findings.append(Finding(file, lineno, f"'## {name}' is out of order"))
        last = max(last, position)
    return findings


def _outside_fences(text: str) -> str:
    """The text with every fenced block's lines left out."""
    kept: list[str] = []
    fence: str | None = None
    for line in text.splitlines():
        opener = _FENCE_RE.match(line)
        if opener and fence in (None, opener.group(1)):
            fence = None if fence else opener.group(1)
            continue
        if fence is None:
            kept.append(line)
    return "\n".join(kept)


def check_title(text: str, file: str, number: str) -> list[Finding]:
    """The record's first heading, outside any fenced block, is
    `# ADR <number>:` with the number its file name carries."""
    fence: str | None = None
    for lineno, line in enumerate(text.splitlines(), start=1):
        opener = _FENCE_RE.match(line)
        if opener and fence in (None, opener.group(1)):
            fence = None if fence else opener.group(1)
            continue
        if fence is None and line.startswith("# "):
            match = _TITLE_RE.match(line)
            if match and match.group(1) == number:
                return []
            if match:
                return [
                    Finding(
                        file,
                        lineno,
                        f"is titled 'ADR {match.group(1)}' but its file is "
                        f"numbered {number}",
                    )
                ]
            return [
                Finding(file, lineno, f"is not titled '# ADR {number}: <decision>'")
            ]
    return [Finding(file, 1, f"has no '# ADR {number}: <decision>' title")]


def parse_status(text: str) -> Status:
    """The leading word of a status, lower-cased, and the set of
    (relation, number) pairs it names. A relation names the records it links
    as `[ADR 0107](...)` or `[0107](...)`, and where it links none, the
    four-digit numbers up to the sentence's end. Wrapping, link targets and
    prose around the records do not matter."""
    parts = _RELATION_RE.split(" ".join(text.split()))
    word = re.match(r"\W*(\w+)", parts[0])
    if word:
        lead = word.group(1).lower()
    else:
        # A status that opens with its relation: "Superseded by ...".
        lead = "superseded" if len(parts) > 1 else ""
    pairs: set[tuple[str, str]] = set()
    for relation, clause in zip(parts[1::2], parts[2::2], strict=True):
        clause = clause.split(";")[0]
        numbers = _LINK_RE.findall(clause) or _NUMBER_RE.findall(
            _SENTENCE_END_RE.split(clause, maxsplit=1)[0]
        )
        pairs.update((relation.lower(), number) for number in numbers)
    return lead, frozenset(pairs)


def _show(status: Status) -> str:
    lead, pairs = status
    words = [lead.capitalize()]
    for relation in ("extended by", "superseded in part by", "superseded by"):
        numbers = sorted(n for r, n in pairs if r == relation)
        if numbers:
            words.append(f"{relation} {', '.join(numbers)}")
    return "; ".join(words)


def record_statuses(text: str) -> list[tuple[int, Status]]:
    """Each `Status:` line of a record, outside fenced blocks, with its line
    number; a status runs on over the lines up to the next blank one, `Key:`
    line, heading or HTML comment."""
    found: list[tuple[int, Status]] = []
    fence: str | None = None
    lines = text.splitlines()
    for index, line in enumerate(lines):
        opener = _FENCE_RE.match(line)
        if opener and fence in (None, opener.group(1)):
            fence = None if fence else opener.group(1)
            continue
        match = None if fence else _STATUS_RE.match(line)
        if not match:
            continue
        status = [match.group(1)]
        for following in lines[index + 1 :]:
            if (
                not following.strip()
                or following.startswith(("<!--", "#"))
                or re.match(r"^[A-Za-z][\w-]*:", following)
            ):
                break
            status.append(following)
        found.append((index + 1, parse_status(" ".join(status))))
    return found


def index_statuses(index_text: str) -> dict[str, set[Status]]:
    """The statuses of the index's table rows, by the record each row links
    to, as a path relative to the index."""
    rows: dict[str, set[Status]] = {}
    for line in _outside_fences(index_text).splitlines():
        if not line.lstrip().startswith("|"):
            continue
        cells = [c.strip() for c in _UNESCAPED_PIPE_RE.split(line.strip())[1:]]
        link = _ROW_LINK_RE.match(cells[0]) if cells else None
        if link and len(cells) > _STATUS_COLUMN:
            rows.setdefault(link.group(1), set()).add(
                parse_status(cells[_STATUS_COLUMN])
            )
    return rows


def _describe(group: set[Status]) -> str:
    return " | ".join(sorted(_show(s) for s in group))


def check_statuses(
    adr: Path, text: str, shown: str, rows: dict[str, set[Status]]
) -> list[Finding]:
    """The record's statuses, as a set, equal its index rows'; reported on
    the record's first `Status:` line."""
    stated = record_statuses(text)
    indexed = rows.get(adr.name)
    if not stated or not indexed:
        return []
    mine = {status for _, status in stated}
    if mine == indexed:
        return []
    return [
        Finding(
            shown,
            stated[0][0],
            f"states the status '{_describe(mine)}' but its index row says "
            f"'{_describe(indexed)}'",
        )
    ]


def check_ranges(
    root: Path, names: Sequence[str], shown: str = ADR_DIR
) -> list[Finding]:
    """Holds each record's number to its repository's range, from the
    repository at `root`. `names` are the records' file names; `shown` is
    their directory as findings name it."""
    answers = root / ANSWERS
    template_adrs: frozenset[str] | None = None
    if answers.is_file():
        try:
            listed = tomllib.loads(answers.read_text(encoding="utf-8")).get(
                "template_adrs"
            )
        except (tomllib.TOMLDecodeError, UnicodeDecodeError) as error:
            return [Finding(ANSWERS, 1, f"is not valid TOML: {error}")]
        if listed is None:
            return []
        if not isinstance(listed, list) or not all(
            isinstance(n, str) and _ADR_NAME_RE.match(n) for n in listed
        ):
            return [
                Finding(
                    ANSWERS,
                    1,
                    "template_adrs must list ADR file names such as 0001-x.md",
                )
            ]
        template_adrs = frozenset(listed)
    findings: list[Finding] = []
    for name in names:
        number = int(name[:4])
        if template_adrs is None and number >= PROJECT_RANGE_START:
            findings.append(
                Finding(
                    f"{shown}/{name}",
                    1,
                    f"is numbered {PROJECT_RANGE_START:04d} or above, a "
                    f"project's range; the template's records stay below "
                    f"{PROJECT_RANGE_START:04d}",
                )
            )
        elif (
            template_adrs is not None
            and number < PROJECT_RANGE_START
            and name not in template_adrs
        ):
            findings.append(
                Finding(
                    f"{shown}/{name}",
                    1,
                    f"is numbered below {PROJECT_RANGE_START:04d} but is not "
                    f"one of the template's records; renumber it from "
                    f"{PROJECT_RANGE_START:04d}",
                )
            )
    return findings


def range_note(root: Path) -> str | None:
    """A note, not a finding, when `root` is a generated repository whose
    answers file lacks `template_adrs`: with no list, no record is held to
    its range. None for the template, a file that has the list, and a file
    that is not valid TOML, which `check_ranges` reports."""
    answers = root / ANSWERS
    if not answers.is_file():
        return None
    try:
        data = tomllib.loads(answers.read_text(encoding="utf-8"))
    except (tomllib.TOMLDecodeError, UnicodeDecodeError):
        return None
    if "template_adrs" in data:
        return None
    return (
        f"note: {ANSWERS} has no template_adrs, so no record is held to its "
        "range; the next scaffold `update` or `add` that merges a change in "
        "writes the list"
    )


def check_adrs(
    adr_dir: Path, shown: str = ADR_DIR, root: Path | None = None
) -> list[Finding]:
    """Checks every ADR in `adr_dir` for its number, its title, its sections,
    its index entry and its status.
    `shown` is the directory as findings name it. Given the repository's
    `root`, each record's number is also held to the repository's range
    (`check_ranges`); without it no range is checked."""
    adrs = sorted(p for p in adr_dir.glob("*.md") if _ADR_NAME_RE.match(p.name))
    findings = [
        Finding(
            f"{shown}/{p.name}",
            1,
            "is not named NNNN-<slug>.md, so it is not checked as an ADR",
        )
        for p in sorted(adr_dir.glob("*.md"))
        if p.name not in _NOT_ADRS and not _ADR_NAME_RE.match(p.name)
    ]
    index = adr_dir / "README.md"
    linked: set[Path] = set()
    rows: dict[str, set[Status]] = {}
    if index.is_file():
        index_text = index.read_text(encoding="utf-8")
        linked = {
            (adr_dir / target).resolve()
            for target in _LINK_TARGET_RE.findall(_outside_fences(index_text))
        }
        rows = index_statuses(index_text)
    elif adrs:
        findings.append(
            Finding(f"{shown}/README.md", 1, "does not exist; it indexes every ADR")
        )
    if root is not None:
        findings.extend(check_ranges(root, [p.name for p in adrs], shown))
    by_number: dict[str, list[str]] = {}
    for adr in adrs:
        by_number.setdefault(adr.name[:4], []).append(adr.name)
    for adr in adrs:
        file = f"{shown}/{adr.name}"
        # utf-8-sig: a byte-order mark before the title is not "no title".
        text = adr.read_text(encoding="utf-8-sig")
        for other in by_number[adr.name[:4]]:
            if other != adr.name:
                findings.append(
                    Finding(
                        file,
                        1,
                        f"shares number {adr.name[:4]} with {shown}/{other}",
                    )
                )
        findings.extend(check_title(text, file, adr.name[:4]))
        findings.extend(check_sections(text, file, ADR_SECTIONS))
        findings.extend(check_statuses(adr, text, file, rows))
        if index.is_file() and adr.resolve() not in linked:
            findings.append(
                Finding(file, 1, f"is missing from the index, {shown}/README.md")
            )
    return findings


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="adr_index",
        description=(
            "Check that every ADR has its own number, title and sections, "
            "and is indexed."
        ),
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="the repository whose docs/adr/ is checked",
    )
    args = parser.parse_args(argv)
    adr_dir = args.root / ADR_DIR
    findings = check_adrs(adr_dir, root=args.root) if adr_dir.is_dir() else []
    for finding in findings:
        print(finding, file=sys.stderr)
    if adr_dir.is_dir() and (note := range_note(args.root)):
        print(note)
    if findings:
        return 1
    print("ADR index contract passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
