"""The repository's own scope file: it loads, and names only targets
`.agents/project.toml` maps, since this repository keeps no Makefile."""

from __future__ import annotations

import subprocess
import tomllib
from pathlib import Path

import pytest

from tools.ci import scope

ROOT = Path(__file__).resolve().parents[3]


def test_the_repositorys_scope_file_names_only_make_targets_it_has() -> None:
    scopes = scope.load_scopes(ROOT / scope.SCOPES)
    if (ROOT / "Makefile").exists():
        make = subprocess.run(
            ["make", "-pn", "-f", "Makefile"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        ).stdout
        targets = {line.split(":", 1)[0] for line in make.splitlines() if ":" in line}
    else:
        # A repository without a Makefile runs the targets its overlay maps.
        overlay = tomllib.loads(
            (ROOT / ".agents/project.toml").read_text(encoding="utf-8")
        )
        targets = set(overlay["commands"]["make"])
    named = set(sum(scopes.always.values(), ()))
    for area in scopes.areas.values():
        named |= set(sum(area.targets.values(), ()))
    assert named, "the scope file names no target"
    assert sorted(named - targets) == []


def test_ci_only_table() -> None:
    config = scope.parse_config(
        '[ci_only]\nworkflows = [".github/workflows/deploy.yml"]\n', "ci.toml"
    )
    assert config.ci_only == (".github/workflows/deploy.yml",)
    # No table is no workflow, as no job table is no job.
    assert scope.parse_config("", "ci.toml").ci_only == ()
    for text, message in (
        ('[ci_only]\nworkflow = ["a.yml"]\n', r"\[ci_only\]: unknown key.*workflow"),
        ('[ci_only]\nworkflows = "a.yml"\n', r"\[ci_only\] workflows must be a list"),
        ("[ci_only]\nworkflows = [1]\n", r"\[ci_only\] workflows must be a list"),
        ('ci_only = "a.yml"\n', r"\[ci_only\] must be a table"),
    ):
        with pytest.raises(scope.ScopeError, match=message) as error:
            scope.parse_config(text, "ci.toml")
        # Every refusal names the file it read.
        assert str(error.value).startswith("ci.toml: ")
    # A push reads [proof] alone from main before the merge, and never looks
    # inside [ci_only], as it never looks inside the job table.
    stale = '[proof]\nmain = "full"\n[ci_only]\nworkflow = ["a.yml"]\n'
    assert scope.parse_proof(stale, "ci.toml") == scope.Settings(main="full")
