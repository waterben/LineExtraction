"""The Makefile's lint targets under `CHANGED_FILES`, run in a scratch copy of
just what they need: a narrowed run reads the listed files only, and an unset
variable leaves every recipe as it was."""

from __future__ import annotations

import json
import shutil
import subprocess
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
MAKEFILE = (ROOT / "Makefile").read_text(encoding="utf-8")


def has_target(target: str) -> bool:
    """Whether this repository's Makefile defines `target`: the cpp and web
    targets are there only when their modules are."""
    return f"\n{target}:" in MAKEFILE


@pytest.fixture
def scratch(tmp_path: Path) -> Path:
    """The Makefile, the yamllint configuration and tools/ci/changed.py, with
    one invalid YAML file and one valid one."""
    for name in ("Makefile", ".yamllint.yml", ".gitignore"):
        shutil.copy(ROOT / name, tmp_path / name)
    (tmp_path / "tools/ci").mkdir(parents=True)
    (tmp_path / "tools/__init__.py").write_text("", encoding="utf-8")
    shutil.copy(ROOT / "tools/ci/__init__.py", tmp_path / "tools/ci/__init__.py")
    shutil.copy(ROOT / "tools/ci/changed.py", tmp_path / "tools/ci/changed.py")
    (tmp_path / "bad.yml").write_text("key:  [1\n", encoding="utf-8")
    (tmp_path / "good.yml").write_text("key: value\n", encoding="utf-8")
    return tmp_path


def make(
    scratch: Path, *args: str, dry: bool = False
) -> subprocess.CompletedProcess[str]:
    # The scratch tree has no project of its own, so uv runs the repository's.
    command = ["make", "-C", str(scratch), f"UV=uv --project {ROOT}", *args]
    if dry:
        command.insert(1, "-n")
    return subprocess.run(command, capture_output=True, text=True, check=False)


def test_lint_yaml_ignores_an_error_outside_the_list(scratch: Path) -> None:
    listing = scratch / "list.json"
    listing.write_text(json.dumps(["good.yml"]), encoding="utf-8")
    # Both files are read without the list, and the invalid one fails the run.
    assert make(scratch, "lint-yaml").returncode != 0
    narrowed = make(scratch, "lint-yaml", f"CHANGED_FILES={listing}")
    assert narrowed.returncode == 0, narrowed.stdout + narrowed.stderr
    listing.write_text(json.dumps(["good.yml", "bad.yml"]), encoding="utf-8")
    listed = make(scratch, "lint-yaml", f"CHANGED_FILES={listing}")
    assert listed.returncode != 0
    assert "bad.yml" in listed.stdout + listed.stderr


def test_lint_yaml_fails_closed_on_a_list_it_cannot_trust(scratch: Path) -> None:
    listing = scratch / "list.json"
    listing.write_text(json.dumps(["good.yml", "../bad.yml"]), encoding="utf-8")
    refused = make(scratch, "lint-yaml", f"CHANGED_FILES={listing}")
    assert refused.returncode != 0
    assert "'..' segment" in refused.stdout + refused.stderr


@pytest.mark.parametrize("target", sorted(NARROWED))
def test_a_narrowed_target_calls_changed_py_and_otherwise_its_whole_tree_recipe(
    target: str,
) -> None:
    if not has_target(target):
        pytest.skip(f"this repository has no {target}")
    whole = make(ROOT, target, dry=True).stdout
    assert "tools.ci.changed" not in whole
    for value in ("", "  "):
        assert (
            "tools.ci.changed"
            not in make(ROOT, target, f"CHANGED_FILES={value}", dry=True).stdout
        )
    narrowed = make(ROOT, target, "CHANGED_FILES=list.json", dry=True).stdout
    assert NARROWED[target] in narrowed


@pytest.mark.parametrize("target", WHOLE)
def test_lint_actions_and_lint_web_ignore_changed_files(target: str) -> None:
    if not has_target(target):
        pytest.skip(f"this repository has no {target}")
    whole = make(ROOT, target, dry=True)
    narrowed = make(ROOT, target, "CHANGED_FILES=list.json", dry=True)
    assert whole.stdout == narrowed.stdout
    assert "tools.ci.changed" not in narrowed.stdout
