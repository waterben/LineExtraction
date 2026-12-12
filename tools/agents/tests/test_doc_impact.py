"""The document lister: which tracked documents a change may have made stale.

The selection rules are pure, so each is a plain case over an in-memory
repository: a mapping from tracked path to text.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

from tools.agents import doc_impact


def _affected(
    documents: dict[str, str], paths: list[str], terms: list[str] | None = None
) -> dict[str, list[str]]:
    return doc_impact.affected_documents(documents, paths, terms or [])


def test_selection_rules() -> None:
    # A document naming a changed path.
    docs = {"docs/guide.md": "Run `tools/x/run.py` first.", "tools/x/run.py": ""}
    assert _affected(docs, ["tools/x/run.py"]) == {"docs/guide.md": ["tools/x/run.py"]}

    # Only on a word boundary: a longer path or name does not match.
    docs = {"docs/guide.md": "See tools/x/run.py-old and tools/x/run.pyc."}
    assert _affected(docs, ["tools/x/run.py"]) == {}

    # A document naming a changed skill, in backticks.
    docs = {"docs/guide.md": "Then run `openspec-verify`."}
    skill = ".agents/skills/openspec-verify/SKILL.md"
    assert _affected(docs, [skill]) == {"docs/guide.md": ["openspec-verify"]}

    # A relative link to a changed document, with a fragment.
    docs = {"docs/agents/a.md": "See [the guide](../development/b.md#part)."}
    assert _affected(docs, ["docs/development/b.md"]) == {
        "docs/agents/a.md": ["docs/development/b.md"]
    }

    # A reference definition is a link too.
    docs = {"docs/a.md": "[guide]: ../tools/x/run.py\n"}
    assert _affected(docs, ["tools/x/run.py"]) == {"docs/a.md": ["tools/x/run.py"]}

    # A skill name in plain prose is not a match; after skills/ it is.
    docs = {
        "docs/guide.md": "Before building, read this.",
        "docs/other.md": "Its adapter is .claude/skills/building/SKILL.md.",
    }
    building = ".agents/skills/building/SKILL.md"
    assert _affected(docs, [building]) == {"docs/other.md": ["building"]}

    # A changed file at the repository root; a link with a URL scheme is
    # no path.
    docs = {
        "docs/a.md": "Read docs/README.md.",
        "docs/b.md": "The README.md says so; see [it](README.md).",
        "docs/c/d.md": "See [the root](../../README.md).",
        "AGENTS.md": "Start with README.md.",
        "docs/e.md": "[remote](https://example.org/README.md)",
    }
    assert _affected(docs, ["README.md"]) == {
        "AGENTS.md": ["README.md"],
        "docs/c/d.md": ["README.md"],
    }

    # A skill naming a changed skill, but not that skill naming itself.
    docs = {
        ".agents/skills/a/SKILL.md": "Hand over to `b`.",
        ".agents/skills/b/SKILL.md": "This is `b`.",
    }
    assert _affected(docs, [".agents/skills/b/SKILL.md"]) == {
        ".agents/skills/a/SKILL.md": ["b"]
    }

    # An extra term.
    docs = {"docs/guide.md": "Pass --selected to narrow it."}
    assert _affected(docs, ["tools/x/run.py"], ["--selected"]) == {
        "docs/guide.md": ["--selected"]
    }

    # A planning home is not a document, and neither is a non-Markdown file.
    docs = {
        "docs/untracked/notes.md": "tools/x/run.py",
        "openspec/changes/x/README.md": "tools/x/run.py",
        "tools/x/notes.txt": "tools/x/run.py",
    }
    assert _affected(docs, ["tools/x/run.py"]) == {}

    # Every README.md and ARCHITECTURE.md, AGENTS.md, CLAUDE.md, skill
    # files and capability specs are documents.
    for path in (
        "tools/x/README.md",
        "python/lineextraction/ARCHITECTURE.md",
        "AGENTS.md",
        "CLAUDE.md",
        ".agents/skills/x/references/y.md",
        "openspec/specs/a-capability/spec.md",
    ):
        assert doc_impact.is_document(path), path
    assert not doc_impact.is_document("docs/untracked/notes.md")
    assert not doc_impact.is_document("openspec/changes/x/ARCHITECTURE.md")

    # The nearest README, but never the root's.
    docs = {"tools/README.md": "Tools.", "README.md": "The repository."}
    assert _affected(docs, ["tools/x/run.py"]) == {
        "tools/README.md": ["README of tools/x/run.py"]
    }

    # The nearest ARCHITECTURE.md, tagged.
    docs = {"python/lineextraction/ARCHITECTURE.md": "# lineextraction"}
    assert _affected(docs, ["python/lineextraction/__init__.py"]) == {
        "python/lineextraction/ARCHITECTURE.md": [
            "ARCHITECTURE of python/lineextraction/__init__.py"
        ]
    }
    # None outside a documented component.
    assert _affected(docs, ["tools/dev/x.sh"]) == {}

    # A document is not listed for its own path, nor as its own README.
    docs = {"tools/README.md": "This is tools/README.md."}
    assert _affected(docs, ["tools/README.md"]) == {}


def test_selection_edge_cases() -> None:
    # A term inside a longer word, on either side, does not match.
    docs = {
        "docs/a.md": "openspec-apply-loop and my-openspec-apply",
        "docs/b.md": "openspec_apply and openspec-apply2 and Xopenspec-apply",
        "docs/c.md": "Run openspec-apply, then stop.",
        "docs/d.md": "(openspec-apply)",
    }
    assert _affected(docs, [], ["openspec-apply"]) == {
        "docs/c.md": ["openspec-apply"],
        "docs/d.md": ["openspec-apply"],
    }

    # In a document at the root, a root-level path matches where no `/`
    # precedes it, or through a link; never as part of a longer path.
    docs = {
        "AGENTS.md": "Run the `Makefile` targets.",
        "CLAUDE.md": "See tools/Makefile only.",
        "README.md": "Read [t](tools/Makefile) first.",
    }
    assert _affected(docs, ["Makefile"]) == {"AGENTS.md": ["Makefile"]}
    docs = {"AGENTS.md": "Read [r](./Makefile).", "CLAUDE.md": "Read [b](/Makefile)."}
    assert _affected(docs, ["Makefile"]) == {
        "AGENTS.md": ["Makefile"],
        "CLAUDE.md": ["Makefile"],
    }

    # Link text with brackets and a parenthesized title still link; a
    # footnote definition is not a link definition.
    docs = {
        "docs/a.md": "[a [b] c](../README.md)",
        "docs/b.md": "[t](../README.md (Title))",
        "docs/c.md": "[a [b [c]]](../README.md)",
        "docs/d.md": "Text[^1]\n\n[^1]: ../README.md explains it.\n",
    }
    assert _affected(docs, ["README.md"]) == {
        "docs/a.md": ["README.md"],
        "docs/b.md": ["README.md"],
    }

    # A skill name counts in backticks or a skills/ path only, unless it is
    # also an extra term; a root-level path likewise.
    docs = {
        "docs/a.md": "Run `building` first.",
        "docs/b.md": "Read skills/building",
        "docs/c.md": "Run `building now` or my-skills/building or skills/building-x.",
    }
    building = ".agents/skills/building/SKILL.md"
    assert _affected(docs, [building]) == {
        "docs/a.md": ["building"],
        "docs/b.md": ["building"],
    }
    assert _affected(
        {"docs/g.md": "The building of it."}, [building], ["building"]
    ) == {"docs/g.md": ["building"]}
    docs = {"docs/a.md": "See docs/README.md for the index."}
    assert _affected(docs, ["README.md"], ["README.md"]) == {"docs/a.md": ["README.md"]}

    # A path term is escaped, not a regular expression; an empty term or
    # path matches nothing.
    docs = {"docs/a.md": "tools/xyrun.py", "docs/b.md": "tools/x.run.py"}
    assert _affected(docs, ["tools/x.run.py"]) == {"docs/b.md": ["tools/x.run.py"]}
    assert _affected({"docs/a.md": "text"}, [""], [""]) == {}

    # Matched terms are sorted and deduplicated, and a README tag joins the
    # terms the README names.
    docs = {"docs/guide.md": "zeta alpha zeta tools/a.py"}
    assert _affected(docs, ["tools/a.py"], ["zeta", "alpha", "zeta"]) == {
        "docs/guide.md": ["alpha", "tools/a.py", "zeta"]
    }
    docs = {"tools/README.md": "Run tools/x/run.py."}
    assert _affected(docs, ["tools/x/run.py"]) == {
        "tools/README.md": ["README of tools/x/run.py", "tools/x/run.py"]
    }

    # The nearest README and ARCHITECTURE.md win over farther ones; a path at
    # the root has none.
    docs = {
        "python/lineextraction/README.md": "The core.",
        "python/lineextraction/ARCHITECTURE.md": "Its map.",
        "python/README.md": "The packages.",
        "python/ARCHITECTURE.md": "A farther map.",
    }
    assert _affected(docs, ["python/lineextraction/__init__.py"]) == {
        "python/lineextraction/ARCHITECTURE.md": [
            "ARCHITECTURE of python/lineextraction/__init__.py"
        ],
        "python/lineextraction/README.md": [
            "README of python/lineextraction/__init__.py"
        ],
    }
    docs = {"README.md": "The repository.", "tools/README.md": "Tools."}
    assert _affected(docs, ["Makefile"]) == {}

    # Other Markdown outside the document homes is not a document.
    for path in (
        "openspec/changes/x/proposal.md",
        "python/lineextraction/CHANGELOG.md",
    ):
        assert not doc_impact.is_document(path), path


def test_root_manifests_match_in_prose() -> None:
    # A root-level manifest or lockfile matches by the plain rule, in prose or
    # backticks, though it has no directory.
    docs = {
        "docs/a.md": "Edit pyproject.toml first.",
        "docs/b.md": "Pins live in `uv.lock`.",
        "docs/c.md": "Not pyproject.toml-old and not xuv.lock.",
    }
    assert _affected(docs, ["pyproject.toml", "uv.lock"]) == {
        "docs/a.md": ["pyproject.toml"],
        "docs/b.md": ["uv.lock"],
    }

    # Every manifest and lockfile on the list is covered, and a link that
    # resolves to one still matches.
    names = [
        "pyproject.toml",
        "package.json",
        "pnpm-workspace.yaml",
        "MODULE.bazel",
        "uv.lock",
        "pnpm-lock.yaml",
        "MODULE.bazel.lock",
    ]
    docs = {f"docs/{n}.md": f"Mentions {n} here." for n in names}
    docs["docs/link.md"] = "See [lock](../uv.lock)."
    found = _affected(docs, names)
    for name in names:
        assert name in found[f"docs/{name}.md"], name
    assert found["docs/link.md"] == ["uv.lock"]

    # Any other root-level path keeps the link-only rule.
    docs = {
        "docs/a.md": "Read README.md and the Makefile in prose.",
        "docs/b.md": "See [it](../README.md).",
    }
    assert _affected(docs, ["README.md", "Makefile"]) == {"docs/b.md": ["README.md"]}


def test_a_readme_in_a_change_folder_is_never_the_nearest() -> None:
    # A README.md or ARCHITECTURE.md inside a planning home is no document, so
    # the walk skips it, whichever name it has and whether the home is an
    # archived change, an active one or the untracked workspace.
    archived = "openspec/changes/archive/2026-01-01-x"
    for home in (archived, "openspec/changes/x", "docs/untracked/notes"):
        docs = {f"{home}/README.md": "A plan.", f"{home}/ARCHITECTURE.md": "A plan."}
        assert _affected(docs, [f"{home}/notes/a.md"]) == {}, home
        assert doc_impact.nearest_document(f"{home}/a.md", docs) is None, home

    # It keeps climbing to a real document above the planning home.
    docs = {
        f"{archived}/README.md": "A plan.",
        f"{archived}/ARCHITECTURE.md": "A plan.",
        "openspec/README.md": "The specs.",
        "openspec/ARCHITECTURE.md": "Their map.",
    }
    assert _affected(docs, [f"{archived}/notes/a.md"]) == {
        "openspec/README.md": [f"README of {archived}/notes/a.md"],
        "openspec/ARCHITECTURE.md": [f"ARCHITECTURE of {archived}/notes/a.md"],
    }

    # Outside a planning home the walk is unchanged.
    docs = {"openspec/specs/README.md": "The specs.", f"{archived}/README.md": "x"}
    assert doc_impact.nearest_document("openspec/specs/a/spec.md", docs) == (
        "openspec/specs/README.md"
    )


def test_an_archived_change_folder_is_not_a_document() -> None:
    # The archive is tracked, so every file in it is tracked Markdown, and none
    # of it is a document: it is a dated record superseded by the spec it merged,
    # so naming an archived proposal as stale would ask for an edit to history.
    # The nested spec is the case worth pinning: it ends in `/spec.md` under a
    # `specs/` directory, so a suffix or basename rule would admit it, while the
    # real one requires the path to start at `openspec/specs/`.
    archived = "openspec/changes/archive/2026-10-13-a-change"
    for path in (
        f"{archived}/proposal.md",
        f"{archived}/tasks.md",
        f"{archived}/decisions.md",
        f"{archived}/review.md",
        f"{archived}/specs/a-capability/spec.md",
    ):
        assert not doc_impact.is_document(path), path
    assert doc_impact.is_document("openspec/specs/a-capability/spec.md")


def _git(root: Path, *args: str) -> None:
    subprocess.run(["git", "-C", str(root), *args], check=True, capture_output=True)


def _commit(root: Path, files: dict[str, str | None], message: str) -> None:
    """Writes `files` (None deletes) under `root` and commits them."""
    for name, text in files.items():
        target = root / name
        if text is None:
            target.unlink()
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text, encoding="utf-8")
    _git(root, "add", "-A")
    _git(root, "commit", "-q", "-m", message)


def _repository(root: Path, files: dict[str, str]) -> Path:
    """A throwaway repository whose first commit holds `files`, tagged
    `base`, with a `feature` branch checked out."""
    root.mkdir()
    _git(root, "init", "-q")
    _git(root, "config", "user.name", "Test")
    _git(root, "config", "user.email", "test@example.invalid")
    _git(root, "config", "commit.gpgsign", "false")
    _commit(root, dict(files), "base")
    _git(root, "tag", "base")
    _git(root, "checkout", "-q", "-b", "feature")
    return root


_BASE = {
    "tools/x/run.py": "print('v1')\n",
    "docs/a.md": "Run tools/x/run.py.\n",
    "docs/b.md": "Also tools/x/run.py.\n",
    "docs/c.md": "Nothing here.\n",
}


def test_cli_against_base(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    root = _repository(tmp_path / "repo", _BASE)
    monkeypatch.chdir(root)

    def run(*argv: str) -> tuple[int, str, str]:
        status = doc_impact.main(list(argv))
        captured = capsys.readouterr()
        return status, captured.out, captured.err

    # Without a base, the status is a dash; terms are joined by ", ".
    assert run("--path", "tools/x/run.py", "--term", "Also") == (
        0,
        "docs/a.md\t-\ttools/x/run.py\ndocs/b.md\t-\tAlso, tools/x/run.py\n",
        "",
    )
    # No match, or no input at all, prints nothing and exits 0.
    assert run("--path", "tools/y/other.py") == (0, "", "")
    assert run() == (0, "", "")

    # With a base, the branch's diff supplies the changed paths, and each
    # document is marked by whether the branch changed it.
    _commit(
        root,
        {"tools/x/run.py": "print('v2')\n", "docs/a.md": "Run tools/x/run.py!\n"},
        "change",
    )
    assert run("--base", "base") == (
        0,
        "docs/a.md\tchanged\ttools/x/run.py\ndocs/b.md\tunchanged\ttools/x/run.py\n",
        "",
    )

    # A Git call that fails exits 2 and says why.
    status, out, err = run("--base", "no-such-revision")
    assert (status, out) == (2, "")
    assert err.startswith("doc_impact:")


def test_cli_deleted_readme_climbs(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    root = _repository(
        tmp_path / "repo",
        {
            "tools/README.md": "The tools.\n",
            "tools/x/README.md": "The x tool.\n",
            "tools/x/run.py": "print('v1')\n",
        },
    )
    _commit(root, {"tools/x/README.md": None}, "drop the readme")
    monkeypatch.chdir(root)
    assert doc_impact.main(["--base", "base"]) == 0
    assert (
        capsys.readouterr().out
        == "tools/README.md\tunchanged\tREADME of tools/x/README.md\n"
    )


def test_cli_outside_a_repository(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    # Git never climbs into a ceiling directory, only stops below it.
    monkeypatch.setenv("GIT_CEILING_DIRECTORIES", str(tmp_path))
    outside = tmp_path / "outside"
    outside.mkdir()
    monkeypatch.chdir(outside)
    assert doc_impact.main([]) == 2
    captured = capsys.readouterr()
    assert captured.out == ""
    assert captured.err.startswith("doc_impact:")


def test_cli_runs_as_a_module(tmp_path: Path) -> None:
    root = _repository(tmp_path / "repo", _BASE)
    checkout = Path(__file__).resolve().parents[3]
    done = subprocess.run(
        [sys.executable, "-m", "tools.agents.doc_impact", "--path", "tools/x/run.py"],
        cwd=root,
        env={**os.environ, "PYTHONPATH": str(checkout)},
        capture_output=True,
        text=True,
        check=False,
    )
    assert (done.returncode, done.stderr) == (0, "")
    assert "docs/a.md\t-\ttools/x/run.py\n" in done.stdout
