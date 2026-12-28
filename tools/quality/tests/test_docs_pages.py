"""The check of the concept and result pages, on a small tree and on this one."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.quality import docs_pages
from tools.quality.docs_pages import CONCEPTS, END, RESULTS, START

ROOT = Path(__file__).resolve().parents[3]

CONCEPT = """---
summary: Lines from edges.
code:
  - libs/lsd
thesis: changed
reports:
  - scores
---
# Line detectors

## Idea
## How it works
## Limits
## Since the thesis
## Sources
"""
RESULT = """---
question: Which one finds most?
answer: The second.
measured: 2026-12-28
machine: one core
data: two photos
program: tools/measure.py
---
# Detector scores

## Results

| Detector | F1 |
|---|---|
| A | 0.5 |

## How to reproduce
"""
README = f"# Overview\n\n{START}\n{END}\n\nCopy the template.\n"


@pytest.fixture
def root(tmp_path: Path) -> Path:
    """A tree with one concept and its report, both overviews written."""
    for folder in (CONCEPTS, RESULTS, "libs/lsd", "tools"):
        (tmp_path / folder).mkdir(parents=True)
    (tmp_path / "tools/measure.py").touch()
    (tmp_path / CONCEPTS / "detectors.md").write_text(CONCEPT)
    (tmp_path / RESULTS / "scores.md").write_text(RESULT)
    for folder in (CONCEPTS, RESULTS):
        (tmp_path / folder / "README.md").write_text(README)
        (tmp_path / folder / "template.md").write_text("no page, never read\n")
    assert docs_pages.check(tmp_path, write=True) == []
    return tmp_path


def _edit(path: Path, old: str, new: str) -> None:
    text = path.read_text()
    assert old in text
    path.write_text(text.replace(old, new))


def test_the_repository_pages_pass() -> None:
    assert docs_pages.check(ROOT) == []


def test_the_overviews_link_each_page_and_its_report(root: Path) -> None:
    concepts = (root / CONCEPTS / "README.md").read_text()
    results = (root / RESULTS / "README.md").read_text()

    assert (
        "| [Line detectors](detectors.md) | Lines from edges. | Changed "
        "| [Detector scores](../results/scores.md) |" in concepts
    )
    assert (
        "| [Detector scores](scores.md) | Which one finds most? | The second. "
        "| 2026-12-28 |" in results
    )
    assert concepts.endswith(f"{END}\n\nCopy the template.\n")


def test_an_overview_that_lags_behind_is_reported_until_written(root: Path) -> None:
    _edit(root / CONCEPTS / "detectors.md", "Lines from edges.", "Lines | curves.")

    (finding,) = docs_pages.check(root)
    assert finding.startswith(f"{CONCEPTS}/README.md: has an overview")
    assert docs_pages.check(root, write=True) == []
    assert "Lines \\| curves." in (root / CONCEPTS / "README.md").read_text()


def test_a_concept_needs_a_report_or_a_reason(root: Path) -> None:
    concept = root / CONCEPTS / "detectors.md"
    _edit(concept, "reports:\n  - scores\n", "")
    findings = docs_pages.check(root, write=True)
    assert findings == [
        f"{CONCEPTS}/detectors.md: names no 'reports' and gives no reason in "
        "'not_measured'",
        f"{RESULTS}/scores.md: is named in the 'reports' of no concept",
    ]

    _edit(concept, "thesis: changed\n", "thesis: changed\nnot_measured:\n")
    assert docs_pages.check(root, write=True) == findings

    _edit(concept, "not_measured:\n", "reports: []\nnot_measured: No truth.\n")
    (root / RESULTS / "scores.md").unlink()
    assert docs_pages.check(root, write=True) == []
    overview = (root / CONCEPTS / "README.md").read_text()
    assert "**Not measured yet:** No truth." in overview


@pytest.mark.parametrize(
    ("page", "old", "new", "message"),
    [
        (CONCEPTS, "thesis: changed\n", "", "has no 'thesis'"),
        (CONCEPTS, "thesis: changed", "thesis: old", "has a 'thesis' that is none of"),
        (CONCEPTS, "summary:", "sumary: x\nsummary:", "has an unknown field 'sumary'"),
        (CONCEPTS, "libs/lsd", "libs/gone", "names libs/gone, which does not exist"),
        (
            CONCEPTS,
            "code:\n  - libs/lsd",
            "code: libs/lsd",
            "has a 'code' that is not a list",
        ),
        (CONCEPTS, "- scores", "- other", "names the report 'other'"),
        (CONCEPTS, "## Limits\n", "", "has no 'Limits' section"),
        (CONCEPTS, "## Limits", "```\n## Limits\n```", "has no 'Limits' section"),
        (CONCEPTS, "## Idea", "## Idea\n[a](gone.md#b)", "links to gone.md#b"),
        (CONCEPTS, "# Line detectors", "Line detectors", "has 0 '# ' titles"),
        (CONCEPTS, "---\nsummary", "summary", "does not open with front matter"),
        (CONCEPTS, "summary: L", "summary: [L", "front matter that does not parse"),
        (RESULTS, "2026-12-28", "in winter", "has a 'measured' that is not a date"),
        (RESULTS, "2026-12-28", "2026-02-30", "front matter that does not parse"),
        (RESULTS, "answer: The second.", "answer:", "has no 'answer'"),
        (RESULTS, "The second.", "[a, b]", "has a 'answer' that is a list"),
        (RESULTS, "tools/measure.py", "gone.py", "names gone.py, which does not"),
        (RESULTS, "answer: The second.\n", "", "has no 'answer'"),
    ],
)
def test_a_broken_page_is_reported(
    root: Path, page: str, old: str, new: str, message: str
) -> None:
    name = "detectors.md" if page == CONCEPTS else "scores.md"
    _edit(root / page / name, old, new)

    findings = docs_pages.check(root, write=True)
    assert any(f"{page}/{name}: " in it and message in it for it in findings)


def test_a_page_that_does_not_parse_leaves_the_overviews_alone(root: Path) -> None:
    readmes = [root / folder / "README.md" for folder in (CONCEPTS, RESULTS)]
    before = [readme.read_text() for readme in readmes]
    _edit(root / RESULTS / "scores.md", "answer: The", "answer: The: one")

    (finding,) = docs_pages.check(root, write=True)
    assert finding.startswith(f"{RESULTS}/scores.md: has front matter")
    assert [readme.read_text() for readme in readmes] == before


def test_a_dead_link_on_the_pages_beside_the_folders_is_reported(root: Path) -> None:
    (root / "docs/since-the-thesis.md").write_text("[a](concepts/gone.md)\n")
    assert docs_pages.check(root) == [
        "docs/since-the-thesis.md: links to concepts/gone.md, which does not exist"
    ]


def test_links_that_resolve_or_leave_the_tree_are_no_finding(root: Path) -> None:
    _edit(
        root / CONCEPTS / "detectors.md",
        "## Idea",
        "## Idea\n[a](../results/scores.md#results) [b](https://doi.org/x) [c](#idea)\n"
        "`[d](gone.md)`\n",
    )
    assert docs_pages.check(root) == []


def test_a_folder_without_its_readme_or_markers_is_reported(root: Path) -> None:
    (root / CONCEPTS / "README.md").unlink()
    (root / RESULTS / "README.md").write_text("# Results\n")
    assert docs_pages.check(root, write=True) == [
        f"{CONCEPTS}/README.md: does not exist",
        f"{RESULTS}/README.md: has no overview markers",
    ]


def test_the_command_exits_1_on_a_finding(
    root: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert docs_pages.main(["--root", str(root)]) == 0
    (root / RESULTS / "scores.md").unlink()
    assert docs_pages.main(["--root", str(root)]) == 1
    assert "names the report 'scores'" in capsys.readouterr().err
