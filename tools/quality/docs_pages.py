"""The concept and result pages under docs/, and their generated overviews.

Every `docs/concepts/<slug>.md` explains one idea and every
`docs/results/<slug>.md` answers one question with measurements. A page opens
with YAML front matter, then one `# Title`, then its sections. `template.md`
in each folder is the page to copy, and `README.md` holds the overview, a
table between two marker comments that this module writes from the pages.

A concept page states in its front matter:

- `summary`: the idea in one line;
- `code`: the files or folders that implement it, from the repository's root;
- `thesis`: `new`, `changed` or `covered`, against the thesis;
- `reports`: the slugs of its result pages, or `not_measured`: the reason why
  there is none. Both may stand together, where a part is not measured.

A result page states `question`, `answer`, `measured` (a date), `machine`,
`data` and `program`, the file that measures.

Reported are a missing or unknown field, a path or a report that does not
exist, a missing section, a relative link to nothing, a result page that no
concept names, and an overview that is not what the pages give.

    uv run python -m tools.quality.docs_pages [--write] [--root <repository>]

`--write` writes the overviews first. It prints each finding as
`<file>: <message>` and exits 1 on any.
"""

from __future__ import annotations

import argparse
import datetime
import re
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

import yaml  # type: ignore[import-untyped]

CONCEPTS = "docs/concepts"
RESULTS = "docs/results"
START = "<!-- overview: written by tools/quality/docs_pages.py -->"
END = "<!-- /overview -->"

THESIS = {"new": "New", "changed": "Changed", "covered": "As in the thesis"}
SECTIONS = {
    CONCEPTS: ("Idea", "How it works", "Limits", "Since the thesis", "Sources"),
    RESULTS: ("Results", "How to reproduce"),
}
REQUIRED = {
    CONCEPTS: ("summary", "code", "thesis"),
    RESULTS: ("question", "answer", "measured", "machine", "data", "program"),
}
_LISTS = ("code", "reports")
OPTIONAL = {CONCEPTS: ("reports", "not_measured"), RESULTS: ()}
_NOT_PAGES = ("README.md", "template.md")

_SLUG_RE = re.compile(r"[a-z0-9][a-z0-9-]*")
_FRONT_RE = re.compile(r"\A---\n(.*?)\n---\n(.*)\Z", re.DOTALL)
_FENCED_RE = re.compile(r"^ {0,3}(```|~~~).*?^ {0,3}\1[ \t]*$", re.DOTALL | re.M)
_CODE_RE = re.compile(r"`[^`\n]*`")
_LINK_RE = re.compile(r"\]\(<?([^)\s>]+)")
_EXTERNAL_RE = re.compile(r"[a-z][a-z0-9+.-]*:", re.IGNORECASE)


@dataclass(frozen=True)
class Page:
    slug: str
    file: str
    title: str
    fields: Mapping[str, object]
    headings: frozenset[str]

    def text(self, field: str) -> str:
        value = self.fields.get(field)
        return "" if value is None else " ".join(str(value).split())

    def items(self, field: str) -> list[str]:
        value = self.fields.get(field, [])
        return [str(item) for item in value] if isinstance(value, list) else []


def read_page(path: Path, folder: str) -> Page | str:
    """The page, or what keeps it from being read as one."""
    match = _FRONT_RE.match(path.read_text(encoding="utf-8"))
    if not match:
        return "does not open with front matter between two '---' lines"
    try:
        fields = yaml.safe_load(match[1])
    except (yaml.YAMLError, ValueError) as error:  # ValueError: a day that is none
        return f"has front matter that does not parse: {' '.join(str(error).split())}"
    if not isinstance(fields, dict):
        return "has front matter without fields"
    body = _FENCED_RE.sub("", match[2])
    titles = re.findall(r"^# (.+)$", body, re.M)
    if len(titles) != 1:
        return f"has {len(titles)} '# ' titles instead of one"
    return Page(
        slug=path.stem,
        file=f"{folder}/{path.name}",
        title=titles[0].strip(),
        fields=fields,
        headings=frozenset(
            heading.strip() for heading in re.findall(r"^#{2,3} (.+)$", body, re.M)
        ),
    )


def check_page(page: Page, folder: str, root: Path) -> list[str]:
    """What is wrong with one page's name, fields and sections."""
    findings = []
    if not _SLUG_RE.fullmatch(page.slug):
        findings.append("is not named in lower case with hyphens")
    known = (*REQUIRED[folder], *OPTIONAL[folder])
    findings += [f"has no '{name}'" for name in REQUIRED[folder] if not page.text(name)]
    findings += [
        f"has an unknown field '{name}'" for name in page.fields if name not in known
    ]
    findings += [
        f"has a '{name}' that is {'not ' if name in _LISTS else ''}a list"
        for name, value in page.fields.items()
        if name in known
        and value is not None
        and isinstance(value, (list, dict)) != (name in _LISTS)
    ]
    findings += [
        f"has no '{name}' section"
        for name in SECTIONS[folder]
        if name not in page.headings
    ]
    paths: list[str] = []
    if folder == CONCEPTS:
        paths = page.items("code")
        if page.text("thesis") and page.text("thesis") not in THESIS:
            findings.append(f"has a 'thesis' that is none of {', '.join(THESIS)}")
        if not page.items("reports") and not page.text("not_measured"):
            findings.append("names no 'reports' and gives no reason in 'not_measured'")
    else:
        paths = [page.text("program")] if page.text("program") else []
        if page.text("measured") and not isinstance(
            page.fields["measured"], datetime.date
        ):
            findings.append("has a 'measured' that is not a date such as 2026-12-28")
    findings += [
        f"names {path}, which does not exist"
        for path in paths
        if not (root / path).exists()
    ]
    return findings


def check_links(path: Path) -> list[str]:
    """The relative links of a Markdown file that lead to no file."""
    text = _CODE_RE.sub("", _FENCED_RE.sub("", path.read_text(encoding="utf-8")))
    return [
        f"links to {target}, which does not exist"
        for target in _LINK_RE.findall(text)
        if not target.startswith("#")
        and not _EXTERNAL_RE.match(target)
        and not (path.parent / target.split("#")[0]).exists()
    ]


def _table(header: Sequence[str], rows: Sequence[Sequence[str]]) -> str:
    lines = [header, ["---"] * len(header)]
    lines += [[cell.replace("|", "\\|") for cell in row] for row in rows]
    return "\n".join(f"| {' | '.join(line)} |" for line in lines)


def concept_overview(concepts: Sequence[Page], results: Mapping[str, Page]) -> str:
    rows = []
    for page in sorted(concepts, key=lambda page: page.title.lower()):
        measured = [
            f"[{results[slug].title}](../results/{slug}.md)"
            for slug in page.items("reports")
            if slug in results
        ]
        if reason := page.text("not_measured"):
            measured.append(f"**Not measured yet:** {reason}")
        rows.append(
            [
                f"[{page.title}]({page.slug}.md)",
                page.text("summary"),
                THESIS.get(page.text("thesis"), ""),
                "<br>".join(measured),
            ]
        )
    return _table(("Concept", "Idea", "Against the thesis", "Results"), rows)


def result_overview(results: Sequence[Page]) -> str:
    return _table(
        ("Report", "Question", "Answer", "Measured"),
        [
            [
                f"[{page.title}]({page.slug}.md)",
                page.text("question"),
                page.text("answer"),
                page.text("measured"),
            ]
            for page in sorted(results, key=lambda page: page.title.lower())
        ],
    )


def with_overview(text: str, overview: str) -> str | None:
    """The README with the overview between its markers, or None without them."""
    before, start, rest = text.partition(START)
    _, end, after = rest.partition(END)
    if not start or not end:
        return None
    return f"{before}{START}\n\n{overview}\n\n{END}{after}"


def check(root: Path, *, write: bool = False) -> list[str]:
    """Every finding of the pages under `root`; `write` updates the overviews."""
    findings: list[str] = []
    pages: dict[str, dict[str, Page]] = {CONCEPTS: {}, RESULTS: {}}
    unread = False
    for folder, found in pages.items():
        for path in sorted((root / folder).glob("*.md")):
            if path.name in _NOT_PAGES:
                continue
            page = read_page(path, folder)
            if isinstance(page, str):
                findings.append(f"{folder}/{path.name}: {page}")
                unread = True
                continue
            found[page.slug] = page
            findings += [f"{page.file}: {it}" for it in check_page(page, folder, root)]

    # Without the unread page, the others would seem to name a report that is not
    # there, and an overview written now would lose its row.
    if not unread:
        findings += _check_together(root, pages[CONCEPTS], pages[RESULTS], write)

    documents = [root / "docs/README.md", root / "docs/since-the-thesis.md"]
    for folder in pages:
        documents += sorted((root / folder).glob("*.md"))
    for path in documents:
        shown = path.relative_to(root).as_posix()
        if path.is_file() and path.name != "template.md":
            findings += [f"{shown}: {it}" for it in check_links(path)]
    return findings


def _check_together(
    root: Path, concepts: Mapping[str, Page], results: Mapping[str, Page], write: bool
) -> list[str]:
    """What is wrong between the pages, and with the overviews of both folders."""
    findings: list[str] = []
    named = {slug for page in concepts.values() for slug in page.items("reports")}
    for page in concepts.values():
        findings += [
            f"{page.file}: names the report '{slug}', which {RESULTS} does not have"
            for slug in page.items("reports")
            if slug not in results
        ]
    findings += [
        f"{page.file}: is named in the 'reports' of no concept"
        for page in results.values()
        if page.slug not in named
    ]

    overviews = {
        CONCEPTS: concept_overview(list(concepts.values()), results),
        RESULTS: result_overview(list(results.values())),
    }
    for folder, overview in overviews.items():
        readme = root / folder / "README.md"
        if not readme.is_file():
            findings.append(f"{folder}/README.md: does not exist")
            continue
        text = readme.read_text(encoding="utf-8")
        wanted = with_overview(text, overview)
        if wanted is None:
            findings.append(f"{folder}/README.md: has no overview markers")
        elif wanted != text and write:
            readme.write_text(wanted, encoding="utf-8")
        elif wanted != text:
            findings.append(
                f"{folder}/README.md: has an overview that is not up to date; "
                "run: python3 -m tools.ci.targets run docs-pages"
            )
    return findings


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="docs_pages",
        description="Check the concept and result pages and their overviews.",
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="the repository whose docs/ is checked",
    )
    parser.add_argument(
        "--write", action="store_true", help="write the overviews before the check"
    )
    args = parser.parse_args(argv)
    findings = check(args.root, write=args.write)
    for finding in findings:
        print(finding, file=sys.stderr)
    if findings:
        return 1
    print("Concept and result pages passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
