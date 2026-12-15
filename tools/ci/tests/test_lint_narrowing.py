"""The lint targets under `CHANGED_FILES`, run as this repository maps them in
`.agents/project.toml`: a narrowed run reads the listed files only, and an
unset variable runs each linter over the whole tree."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
NARROWED = {
    "lint-py": "tools.ci.changed run py",
    "lint-yaml": "tools.ci.changed run yaml",
    "lint-shell": "tools.ci.changed run shell",
    "lint-spell": "tools.ci.changed run spell",
    "lint-cpp": "tools.ci.changed run cpp",
}
WHOLE = ("lint-actions", "lint-web")
MAPPED = tomllib.loads((ROOT / ".agents/project.toml").read_text("utf-8"))["commands"][
    "make"
]
# Each linter a mapped command starts, replaced by a stub that only logs.
STUBBED = ("uv", "shellcheck", "buildifier", "actionlint")
STUB = '#!/bin/sh\necho "$(basename "$0") $*" >> "$STUB_LOG"\n'


def has_target(target: str) -> bool:
    """Whether this repository maps `target`: the cpp and web targets are
    there only when their modules are."""
    return target in MAPPED


def _run(
    root: Path, *words: str, env: dict[str, str] | None = None
) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-m", "tools.ci.targets", "run", *words],
        cwd=root,
        env={**os.environ, "PYTHONPATH": str(ROOT), **(env or {})},
        capture_output=True,
        text=True,
        check=False,
    )


@pytest.fixture
def scratch(tmp_path: Path) -> Path:
    """The command table and the yamllint configuration, with one invalid YAML
    file and one valid one. `uv` runs the repository's own project, and the
    repository's tools/ci/changed.py, since the scratch tree has neither."""
    tree = tmp_path / "tree"
    for name in (
        ".agents/project.toml",
        ".github/ci.toml",
        ".yamllint.yml",
        ".gitignore",
    ):
        (tree / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / name, tree / name)
    (tree / "bad.yml").write_text("key:  [1\n", encoding="utf-8")
    (tree / "good.yml").write_text("key: value\n", encoding="utf-8")
    real_uv = shutil.which("uv")
    assert real_uv, "uv is not on PATH"
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    uv = bin_dir / "uv"
    uv.write_text(
        f'#!/bin/sh\nshift 1\nexec "{real_uv}" run --project "{ROOT}" "$@"\n',
        encoding="utf-8",
    )
    uv.chmod(0o755)
    return tree


def _scratch_env(scratch: Path) -> dict[str, str]:
    return {"PATH": f"{scratch.parent / 'bin'}{os.pathsep}{os.environ['PATH']}"}


def test_lint_yaml_ignores_an_error_outside_the_list(scratch: Path) -> None:
    env = _scratch_env(scratch)
    listing = scratch / "list.json"
    listing.write_text(json.dumps(["good.yml"]), encoding="utf-8")
    # Both files are read without the list, and the invalid one fails the run.
    assert _run(scratch, "lint-yaml", env=env).returncode != 0
    narrowed = _run(scratch, f"CHANGED_FILES={listing}", "lint-yaml", env=env)
    assert narrowed.returncode == 0, narrowed.stdout + narrowed.stderr
    listing.write_text(json.dumps(["good.yml", "bad.yml"]), encoding="utf-8")
    listed = _run(scratch, f"CHANGED_FILES={listing}", "lint-yaml", env=env)
    assert listed.returncode != 0
    assert "bad.yml" in listed.stdout + listed.stderr


def test_lint_yaml_fails_closed_on_a_list_it_cannot_trust(scratch: Path) -> None:
    listing = scratch / "list.json"
    listing.write_text(json.dumps(["good.yml", "../bad.yml"]), encoding="utf-8")
    refused = _run(
        scratch, f"CHANGED_FILES={listing}", "lint-yaml", env=_scratch_env(scratch)
    )
    assert refused.returncode != 0
    assert "'..' segment" in refused.stdout + refused.stderr


def _stubbed(tmp_path: Path, *words: str) -> str:
    """What the mapped command starts, run in the repository with every
    linter replaced by a stub that logs its arguments."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir(exist_ok=True)
    for name in STUBBED:
        stub = bin_dir / name
        stub.write_text(STUB, encoding="utf-8")
        stub.chmod(0o755)
    log = tmp_path / "stub.log"
    log.write_text("", encoding="utf-8")
    done = _run(
        ROOT,
        *words,
        env={
            "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
            "STUB_LOG": str(log),
        },
    )
    assert done.returncode == 0, done.stdout + done.stderr
    return log.read_text(encoding="utf-8")


@pytest.mark.parametrize("target", sorted(NARROWED))
def test_a_narrowed_target_calls_changed_py_and_otherwise_the_whole_tree(
    target: str, tmp_path: Path
) -> None:
    if not has_target(target):
        pytest.skip(f"this repository has no {target}")
    whole = _stubbed(tmp_path, target)
    assert whole, f"{target} started no linter"
    assert "tools.ci.changed" not in whole
    assert "tools.ci.changed" not in _stubbed(tmp_path, "CHANGED_FILES=", target)
    narrowed = _stubbed(tmp_path, "CHANGED_FILES=list.json", target)
    assert NARROWED[target] in narrowed


@pytest.mark.parametrize("target", WHOLE)
def test_lint_actions_and_lint_web_ignore_changed_files(
    target: str, tmp_path: Path
) -> None:
    if not has_target(target):
        pytest.skip(f"this repository has no {target}")
    whole = _stubbed(tmp_path, target)
    narrowed = _stubbed(tmp_path, "CHANGED_FILES=list.json", target)
    assert whole == narrowed
    assert "tools.ci.changed" not in narrowed
