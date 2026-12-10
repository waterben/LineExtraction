"""The Makefile's `test-cpp` under `CHANGED_FILES`: an unset or blank variable
leaves the recipe as it was, and a listed file asks tools/cpp/affected.py which
patterns to test, run in a scratch copy with a stub `affected` and a stub
Bazel."""

from __future__ import annotations

import os
import stat
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
MAKEFILE = (ROOT / "Makefile").read_text(encoding="utf-8")

pytestmark = pytest.mark.skipif(
    "\ntest-cpp:" not in MAKEFILE, reason="this repository has no test-cpp"
)

# Prints the patterns in $STUB_PATTERNS and exits with $STUB_EXIT, as the real
# module does.
AFFECTED = """\
import os, sys

print(os.environ["STUB_PATTERNS"], end="")
sys.exit(int(os.environ["STUB_EXIT"]))
"""
# Logs its arguments, one call per line.
BAZEL = f"""#!{sys.executable}
import os, sys

with open(os.environ["STUB_LOG"], "a", encoding="utf-8") as log:
    log.write(" ".join(sys.argv[1:]) + "\\n")
"""


@pytest.fixture
def scratch(tmp_path: Path) -> Path:
    (tmp_path / "Makefile").write_text(MAKEFILE, encoding="utf-8")
    (tmp_path / "tools/cpp").mkdir(parents=True)
    for init in ("tools/__init__.py", "tools/cpp/__init__.py"):
        (tmp_path / init).write_text("", encoding="utf-8")
    (tmp_path / "tools/cpp/affected.py").write_text(AFFECTED, encoding="utf-8")
    bazel = tmp_path / "bazel"
    bazel.write_text(BAZEL, encoding="utf-8")
    bazel.chmod(bazel.stat().st_mode | stat.S_IEXEC)
    (tmp_path / "log").write_text("", encoding="utf-8")
    return tmp_path


def make(
    directory: Path, *args: str, dry: bool = False, env: dict[str, str] | None = None
) -> subprocess.CompletedProcess[str]:
    command = ["make", "--no-print-directory", "-C", str(directory), "test-cpp", *args]
    if dry:
        command.insert(1, "-n")
    return subprocess.run(command, capture_output=True, text=True, check=False, env=env)


def calls(scratch: Path) -> list[str]:
    return (scratch / "log").read_text(encoding="utf-8").splitlines()


def run(scratch: Path, patterns: str, status: int) -> subprocess.CompletedProcess[str]:
    env = {
        **os.environ,
        "STUB_PATTERNS": patterns,
        "STUB_EXIT": str(status),
        "STUB_LOG": str(scratch / "log"),
    }
    return make(
        scratch,
        f"BAZEL={scratch / 'bazel'}",
        "BAZEL_FLAGS=--config=x",
        "CHANGED_FILES=list.json",
        env=env,
    )


@pytest.mark.parametrize("value", [None, "", "  "])
def test_without_a_list_the_recipe_runs_the_whole_tree(value: str | None) -> None:
    args = [] if value is None else [f"CHANGED_FILES={value}"]
    out = make(ROOT, *args, dry=True).stdout
    assert out.splitlines() == ["bazel test  //..."]
    assert "tools.cpp.affected" not in out
    flagged = make(ROOT, *args, "BAZEL_FLAGS=--config=x", dry=True).stdout
    assert flagged.splitlines() == ["bazel test --config=x //..."]


def test_a_listed_file_asks_affected_and_skips_incompatible_targets() -> None:
    out = make(ROOT, "CHANGED_FILES=list.json", dry=True).stdout
    assert "tools.cpp.affected" in out
    assert "--skip_incompatible_explicit_targets" in out


def test_the_patterns_affected_prints_are_what_bazel_tests(scratch: Path) -> None:
    done = run(scratch, "//a:a_test\n//b:b_test\n", 0)
    assert done.returncode == 0, done.stdout + done.stderr
    assert calls(scratch) == [
        "test --config=x --skip_incompatible_explicit_targets //a:a_test //b:b_test"
    ]


def test_no_pattern_starts_no_bazel(scratch: Path) -> None:
    done = run(scratch, "", 0)
    assert done.returncode == 0, done.stdout + done.stderr
    assert "no changed file reaches a Bazel test" in done.stdout
    assert calls(scratch) == []


def test_a_failing_affected_fails_the_run_and_starts_no_bazel(scratch: Path) -> None:
    done = run(scratch, "//a:a_test\n", 2)
    assert done.returncode != 0
    assert calls(scratch) == []
