"""The planning-proposal check: nothing under docs/planning/.

Fixtures are built in a temporary directory: a committed fixture proposal
would itself fail the check on this repository.
"""

from __future__ import annotations

import tomllib
from pathlib import Path

import pytest

from tools.agents import planning_proposals
from tools.ci import targets

ROOT = Path(__file__).resolve().parents[3]


def test_absent_or_empty_passes(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # No docs/planning/ at all.
    assert planning_proposals.loose_proposals(tmp_path) == []
    assert planning_proposals.main(["--root", str(tmp_path)]) == 0

    # An empty directory.
    (tmp_path / "docs" / "planning").mkdir(parents=True)
    assert planning_proposals.loose_proposals(tmp_path) == []
    assert planning_proposals.main(["--root", str(tmp_path)]) == 0
    assert capsys.readouterr().err == ""


def test_loose_proposal_fails(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    planning = tmp_path / "docs" / "planning"
    (planning / "nested").mkdir(parents=True)
    (planning / "idea.md").write_text("# Idea\n")
    (planning / "nested" / "other.md").write_text("# Other\n")

    assert planning_proposals.loose_proposals(tmp_path) == [
        "docs/planning/idea.md",
        "docs/planning/nested/other.md",
    ]
    assert planning_proposals.main(["--root", str(tmp_path)]) == 1
    err = capsys.readouterr().err
    assert "docs/planning/idea.md" in err
    assert "docs/planning/nested/other.md" in err
    # The message says where the file goes next.
    assert "docs/untracked/" in err


def _step(step: str) -> set[str]:
    """The targets the gate's `step` runs, from .github/ci.toml: this
    repository keeps no Makefile."""
    for line in targets.steps_text(ROOT).splitlines():
        name, *names = line.split()
        if name == step:
            return set(names)
    return set()


def test_runs_in_the_test_step_never_in_lint() -> None:
    # A draft pull request runs lint only and must be able to carry a
    # proposal for review; the gate on a ready one and on main must not.
    assert "proposals-check" in _step("test")
    assert "proposals-check" not in _step("lint")

    scopes_file = ROOT / ".github" / "ci-scopes.toml"
    if not scopes_file.is_file():  # the ci-scopes module is switched off
        return
    scopes = tomllib.loads(scopes_file.read_text())
    assert "proposals-check" in scopes["always"]["test"]
    lint_lists = [scopes["always"].get("lint", [])] + [
        area.get("lint", []) for area in scopes.get("areas", {}).values()
    ]
    assert all("proposals-check" not in lint for lint in lint_lists)
