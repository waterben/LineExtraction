"""How a gate target runs: `make <target>`, or the command a repository
without a Makefile maps it to, with the gate's steps from `.github/ci.toml`."""

from __future__ import annotations

from pathlib import Path

import pytest

from tools.ci import targets
from tools.ci.proof import parse_steps
from tools.ci.scope import ScopeError, parse_config

STEPS = """
[gate]
runner = "commands"

[gate.steps]
agents = ["agents-check"]
lint = ["lint-py", "lint-cpp"]
format = ["format-check-cpp"]
typecheck = []
test = ["test-cpp"]
build = []
"""

OVERLAY = """
[commands.make]
agents-check = "true"
lint-py = "printf '%s' \\"$CHANGED_FILES\\" > seen.txt"
lint-cpp = "bazel run //tools/quality:lint -- {CHANGED_FILES:}"
test-cpp = "exit 3"
format-check-cpp = "bazel test //tools/quality:format_check"
"""


def _repo(tmp_path: Path, ci: str = STEPS, overlay: str | None = OVERLAY) -> Path:
    (tmp_path / ".github").mkdir()
    (tmp_path / ".github/ci.toml").write_text(ci, encoding="utf-8")
    if overlay is not None:
        (tmp_path / ".agents").mkdir()
        (tmp_path / ".agents/project.toml").write_text(overlay, encoding="utf-8")
    return tmp_path


def test_make_is_the_default_runner(tmp_path: Path) -> None:
    repo = _repo(tmp_path, ci="", overlay=None)
    assert targets.command(repo, "lint-py", {"CHANGED_FILES": "c.json"}) == [
        "make",
        "CHANGED_FILES=c.json",
        "lint-py",
    ]
    assert targets.describe(repo, "lint-py") == "make lint-py"


def test_commands_print_the_steps_the_ci_toml_lists(tmp_path: Path) -> None:
    text = targets.steps_text(_repo(tmp_path))
    assert parse_steps(text) == {
        "agents": ("agents-check",),
        "lint": ("lint-py", "lint-cpp"),
        "format": ("format-check-cpp",),
        "typecheck": (),
        "test": ("test-cpp",),
        "build": (),
    }


def test_a_mapped_target_runs_its_command(tmp_path: Path) -> None:
    repo = _repo(tmp_path)
    assert targets.describe(repo, "format-check-cpp") == (
        "bazel test //tools/quality:format_check"
    )


def test_a_variable_fills_the_mapping_and_the_environment(tmp_path: Path) -> None:
    repo = _repo(tmp_path)
    argv = targets.command(repo, "lint-cpp", {"CHANGED_FILES": "c.json"})
    assert argv == ["bash", "-c", "bazel run //tools/quality:lint -- c.json"]
    # A mapping that names no variable still sees it in its environment.
    status = targets.run(repo, ["lint-py"], {"CHANGED_FILES": "c.json"}, env={})
    assert status == 0
    assert (repo / "seen.txt").read_text(encoding="utf-8") == "c.json"


def test_a_run_stops_at_the_first_failure(tmp_path: Path) -> None:
    repo = _repo(tmp_path)
    assert targets.run(repo, ["agents-check", "test-cpp", "lint-py"], env={}) == 3
    assert not (repo / "seen.txt").exists()


def test_an_unmapped_target_is_refused_by_name(tmp_path: Path) -> None:
    with pytest.raises(targets.TargetError, match="maps no typecheck-py"):
        targets.command(_repo(tmp_path), "typecheck-py")


def test_commands_need_the_overlay(tmp_path: Path) -> None:
    with pytest.raises(targets.TargetError, match="is missing"):
        targets.command(_repo(tmp_path, overlay=None), "lint-py")


def test_the_cli_runs_and_lists(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(_repo(tmp_path))
    assert targets.main(["steps"]) == 0
    assert capsys.readouterr().out.splitlines()[0] == "agents agents-check"
    assert targets.main(["run", "CHANGED_FILES=x.json", "lint-py"]) == 0
    assert (tmp_path / "seen.txt").read_text(encoding="utf-8") == "x.json"
    assert targets.main(["run", "typecheck-py"]) == 2


@pytest.mark.parametrize(
    ("text", "message"),
    [
        ('[gate]\nrunner = "ninja"\n', "runner must be one of"),
        ('[gate]\nrunner = "commands"\n', r"\[gate.steps\] is required"),
        ("[gate.steps]\nlint = []\n", "read only with runner"),
        (
            '[gate]\nrunner = "commands"\n[gate.steps]\nlint = []\n',
            "no key for agents, format, typecheck, test, build",
        ),
        (
            STEPS.replace('lint = ["lint-py", "lint-cpp"]', 'lint = ["Lint"]'),
            "lint must",
        ),
        (STEPS.replace("build = []", 'build = ["b", "b"]'), "names a target twice"),
        (STEPS + "deploy = []\n", "unknown key"),
    ],
)
def test_the_gate_table_is_strict(text: str, message: str) -> None:
    with pytest.raises(ScopeError, match=message):
        parse_config(text, "ci.toml")


def test_the_repository_runs_its_gate_with_its_own_runner() -> None:
    """make where the repository keeps a Makefile, the mapped commands where
    it does not."""
    root = Path(__file__).resolve().parents[3]
    expected = "make" if (root / "Makefile").exists() else "commands"
    assert targets.config(root).runner == expected


def test_a_recipe_is_the_mapped_command(tmp_path: Path) -> None:
    repo = _repo(tmp_path)
    assert targets.recipe(repo, "test-cpp") == "exit 3"


def test_a_recipe_under_make_is_the_dry_run(tmp_path: Path) -> None:
    repo = _repo(tmp_path, ci="", overlay=None)
    (repo / "Makefile").write_text(
        ".PHONY: hello\nhello:\n\techo hello > out.txt\n", encoding="utf-8"
    )
    assert targets.recipe(repo, "hello") == "echo hello > out.txt\n"
    assert not (repo / "out.txt").exists()
    with pytest.raises(targets.TargetError, match="make -n missing"):
        targets.recipe(repo, "missing")
