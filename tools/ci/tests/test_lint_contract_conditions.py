"""The lint contract holds each gate step's `if:` to `.github/ci.toml`'s
`[gate.conditions]`: the plan's condition, joined to the table's for a key it
names. Each test runs the contract over a scratch copy of the repository whose
`ci.toml` and `ci.yml` it edits, since the contract reads the checkout it sits
in."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
CONTRACT = Path("tools/quality/lint_contract_test.sh")
CI_TOML = Path(".github/ci.toml")
CI_YML = Path(".github/workflows/ci.yml")

OWNER = "github.repository_owner == 'acme'"


def _scratch_copy(destination: Path) -> Path:
    """The tracked files, and the ones not yet tracked or ignored, copied into a
    new repository: the contract asks git which files exist."""
    listed = subprocess.run(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
        cwd=ROOT,
        capture_output=True,
        check=True,
    ).stdout
    for name in filter(None, listed.decode().split("\0")):
        source = ROOT / name
        if not source.exists() and not source.is_symlink():
            continue  # tracked, and deleted in the working tree
        target = destination / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target, follow_symlinks=False)
    subprocess.run(["git", "init", "-q"], cwd=destination, check=True)
    subprocess.run(["git", "add", "-A"], cwd=destination, check=True)
    return destination


def _run_contract(copy: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["bash", str(CONTRACT)],
        cwd=copy,
        capture_output=True,
        text=True,
        check=False,
    )


def _replace(path: Path, old: str, new: str, count: int = 1) -> None:
    text = path.read_text(encoding="utf-8")
    assert text.count(old) >= count, f"{path} has no {old!r}"
    path.write_text(text.replace(old, new), encoding="utf-8")


@pytest.fixture(scope="module")
def pristine(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return _scratch_copy(tmp_path_factory.mktemp("repository"))


@pytest.fixture
def copy(pristine: Path, tmp_path: Path) -> Path:
    scratch = tmp_path / "repository"
    shutil.copytree(pristine, scratch, symlinks=True)
    return scratch


def _narrow(copy: Path, key: str, value: str) -> None:
    """Add `key = value` to the copy's `[gate.conditions]`."""
    _replace(
        copy / CI_TOML, "[gate.conditions]\n", f'[gate.conditions]\n{key} = "{value}"\n'
    )


def test_the_unnarrowed_repository_passes(copy: Path) -> None:
    result = _run_contract(copy)
    assert (result.returncode, result.stderr) == (0, "")


def test_a_joined_condition_passes(copy: Path) -> None:
    _narrow(copy, "lint", OWNER)
    _replace(
        copy / CI_YML,
        "        if: needs.plan.outputs.lint != ''\n",
        f"        if: needs.plan.outputs.lint != '' && ({OWNER})\n",
    )
    result = _run_contract(copy)
    assert (result.returncode, result.stderr) == (0, "")
    # The setup output steers two lines, the action and the checkout.
    _narrow(copy, "setup", "true")
    _replace(
        copy / CI_YML,
        "        if: needs.plan.outputs.setup != ''\n",
        "        if: needs.plan.outputs.setup != '' && (true)\n",
        count=2,
    )
    result = _run_contract(copy)
    assert (result.returncode, result.stderr) == (0, "")


def test_a_condition_that_drops_the_plans_fails(copy: Path) -> None:
    _narrow(copy, "lint", OWNER)
    _replace(
        copy / CI_YML,
        "        if: needs.plan.outputs.lint != ''\n",
        f"        if: {OWNER}\n",
    )
    result = _run_contract(copy)
    assert result.returncode == 1
    assert "'Lint' step does not run exactly" in result.stderr
    assert result.stderr.count("FAIL:") == 1


def test_a_named_condition_the_workflow_lacks_fails(copy: Path) -> None:
    _narrow(copy, "agents", "true")
    result = _run_contract(copy)
    assert result.returncode == 1
    assert "'Generated artifacts reproduce' step" in result.stderr
    assert result.stderr.count("FAIL:") == 1


def test_a_condition_the_table_does_not_name_fails(copy: Path) -> None:
    _replace(
        copy / CI_YML,
        "        if: needs.plan.outputs.lint != ''\n",
        f"        if: needs.plan.outputs.lint != '' && ({OWNER})\n",
    )
    result = _run_contract(copy)
    assert result.returncode == 1
    assert "'Lint' step does not run exactly" in result.stderr


def test_a_table_the_loader_refuses_fails(copy: Path) -> None:
    _narrow(copy, "e2e", "true")
    result = _run_contract(copy)
    assert result.returncode == 1
    assert "[gate.conditions] cannot be read" in result.stderr
    assert "unknown key" in result.stderr
