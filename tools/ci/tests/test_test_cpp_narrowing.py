"""`test-cpp` under `CHANGED_FILES`, run as `.agents/project.toml` maps it: an
unset or empty variable tests the whole tree, and a listed file asks
tools/cpp/affected.py which patterns to test, run in a scratch tree with a stub
`affected` and a stub Bazel."""

from __future__ import annotations

import os
import shutil
import stat
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
MAPPED = tomllib.loads((ROOT / ".agents/project.toml").read_text("utf-8"))["commands"][
    "make"
]

pytestmark = pytest.mark.skipif(
    "test-cpp" not in MAPPED, reason="this repository has no test-cpp"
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
    """The command table, the repository's own tools/ci and tools/agents, a
    stub tools/cpp/affected.py, and a stub `bazel` on PATH."""
    for name in (".agents/project.toml", ".github/ci.toml"):
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / name, tmp_path / name)
    (tmp_path / "tools/cpp").mkdir(parents=True)
    for init in ("tools/__init__.py", "tools/cpp/__init__.py"):
        (tmp_path / init).write_text("", encoding="utf-8")
    for package in ("tools/ci", "tools/agents"):
        (tmp_path / package).symlink_to(ROOT / package)
    (tmp_path / "tools/cpp/affected.py").write_text(AFFECTED, encoding="utf-8")
    (tmp_path / "bin").mkdir()
    bazel = tmp_path / "bin/bazel"
    bazel.write_text(BAZEL, encoding="utf-8")
    bazel.chmod(bazel.stat().st_mode | stat.S_IEXEC)
    (tmp_path / "log").write_text("", encoding="utf-8")
    return tmp_path


def calls(scratch: Path) -> list[str]:
    return (scratch / "log").read_text(encoding="utf-8").splitlines()


def run(
    scratch: Path, *words: str, patterns: str = "", status: int = 0
) -> subprocess.CompletedProcess[str]:
    env = {
        **os.environ,
        "PATH": f"{scratch / 'bin'}{os.pathsep}{os.environ['PATH']}",
        "PYTHONPATH": str(scratch),
        "STUB_PATTERNS": patterns,
        "STUB_EXIT": str(status),
        "STUB_LOG": str(scratch / "log"),
    }
    return subprocess.run(
        [sys.executable, "-m", "tools.ci.targets", "run", *words, "test-cpp"],
        cwd=scratch,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )


@pytest.mark.parametrize("value", [None, ""])
def test_without_a_list_the_whole_tree_is_tested(
    scratch: Path, value: str | None
) -> None:
    words = [] if value is None else [f"CHANGED_FILES={value}"]
    done = run(scratch, *words, patterns="//a:a_test\n")
    assert done.returncode == 0, done.stdout + done.stderr
    assert calls(scratch) == ["test //..."]
    flagged = run(scratch, *words, "BAZEL_FLAGS=--config=x")
    assert flagged.returncode == 0, flagged.stdout + flagged.stderr
    assert calls(scratch)[-1] == "test --config=x //..."


def test_the_patterns_affected_prints_are_what_bazel_tests(scratch: Path) -> None:
    done = run(
        scratch,
        "BAZEL_FLAGS=--config=x",
        "CHANGED_FILES=list.json",
        patterns="//a:a_test\n//b:b_test\n",
    )
    assert done.returncode == 0, done.stdout + done.stderr
    assert calls(scratch) == [
        "test --config=x --skip_incompatible_explicit_targets //a:a_test //b:b_test"
    ]


def test_no_pattern_starts_no_bazel(scratch: Path) -> None:
    done = run(scratch, "CHANGED_FILES=list.json", patterns="")
    assert done.returncode == 0, done.stdout + done.stderr
    assert "no changed file reaches a Bazel test" in done.stdout
    assert calls(scratch) == []


def test_a_failing_affected_fails_the_run_and_starts_no_bazel(scratch: Path) -> None:
    done = run(scratch, "CHANGED_FILES=list.json", patterns="//a:a_test\n", status=2)
    assert done.returncode != 0
    assert calls(scratch) == []
