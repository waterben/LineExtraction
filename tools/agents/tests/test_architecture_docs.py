"""The ARCHITECTURE.md contract: a title, then fixed sections in order.

Fixtures are built in a temporary directory: a committed fixture
ARCHITECTURE.md would itself be checked, and listed, as a real one.
"""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest

from tools.agents import architecture_docs

GOOD = "# `x` architecture\n\n" + "".join(
    f"## {section}\n\nNone.\n\n" for section in architecture_docs.ARCHITECTURE_SECTIONS
)


def _messages(text: str) -> list[str]:
    return [
        str(f) for f in architecture_docs.check_architecture(text, "x/ARCHITECTURE.md")
    ]


def test_sections(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    # Every section present, in order, each `None.`, passes.
    assert _messages(GOOD) == []

    # A missing section is reported by file and section.
    missing = GOOD.replace("## Invariants\n\nNone.\n\n", "")
    assert _messages(missing) == ["x/ARCHITECTURE.md:1: has no '## Invariants' section"]

    # Sections out of order.
    swapped = (
        GOOD.replace("## Structure", "## TEMP")
        .replace("## Data flow", "## Structure")
        .replace("## TEMP", "## Data flow")
    )
    line = swapped.splitlines().index("## Structure") + 1
    assert _messages(swapped) == [
        f"x/ARCHITECTURE.md:{line}: '## Structure' is out of order"
    ]

    # No first-level title.
    untitled = GOOD.replace("# `x` architecture\n\n", "")
    assert _messages(untitled) == ["x/ARCHITECTURE.md:1: has no first-level title"]

    # A comment in a fenced block is not a title, nor is a title after the
    # sections: the first non-blank line is the title.
    commented = "```sh\n# run the suite\n```\n\n" + untitled
    assert _messages(commented) == ["x/ARCHITECTURE.md:1: has no first-level title"]
    trailing = untitled + "# `x` architecture\n"
    assert _messages(trailing) == ["x/ARCHITECTURE.md:1: has no first-level title"]

    # A heading inside a fenced block is not a section.
    fenced = GOOD.replace(
        "## Invariants\n\nNone.\n\n", "```text\n## Invariants\n```\n\n"
    )
    assert _messages(fenced) == ["x/ARCHITECTURE.md:1: has no '## Invariants' section"]

    # The command line checks every tracked ARCHITECTURE.md in a repository.
    root = tmp_path / "repo"
    (root / "python/a").mkdir(parents=True)
    (root / "python/b").mkdir(parents=True)
    (root / "python/a/ARCHITECTURE.md").write_text(GOOD, encoding="utf-8")
    (root / "python/b/ARCHITECTURE.md").write_text(missing, encoding="utf-8")
    subprocess.run(["git", "-C", str(root), "init", "-q"], check=True)
    subprocess.run(["git", "-C", str(root), "add", "-A"], check=True)
    assert architecture_docs.main(["--root", str(root)]) == 1
    err = capsys.readouterr().err
    assert err == "python/b/ARCHITECTURE.md:1: has no '## Invariants' section\n"
    (root / "python/b/ARCHITECTURE.md").write_text(GOOD, encoding="utf-8")
    assert architecture_docs.main(["--root", str(root)]) == 0

    # A new file is checked before it is staged; a staged file deleted from
    # the working tree is skipped.
    (root / "python/c").mkdir()
    (root / "python/c/ARCHITECTURE.md").write_text(missing, encoding="utf-8")
    (root / "python/a/ARCHITECTURE.md").unlink()
    capsys.readouterr()
    assert architecture_docs.main(["--root", str(root)]) == 1
    err = capsys.readouterr().err
    assert err == "python/c/ARCHITECTURE.md:1: has no '## Invariants' section\n"


def test_without_git(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    # No git on PATH is a Git failure, exit 2, not a traceback.
    monkeypatch.setenv("PATH", str(tmp_path))
    assert architecture_docs.main(["--root", str(tmp_path)]) == 2
    assert capsys.readouterr().err.startswith("architecture_docs: ")
