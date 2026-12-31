"""What the mapped `wheel` and `bench-cpp` commands ask of Bazel: which
targets they look for, and which command gets the caller's flags."""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

import pytest

from tools.ci import targets

# Notes each call and answers a query with one label.
BAZEL = """#!/usr/bin/env bash
printf '%s\\n' "$*" >>"$CALLS"
[[ "$1" != query ]] || echo //some:target
"""


def _calls(repo_root: Path, tmp_path: Path, target: str) -> list[str]:
    bazel = tmp_path / "bazel"
    bazel.write_text(BAZEL)
    bazel.chmod(0o755)
    calls = tmp_path / "calls"
    command = targets.command(repo_root, target, {"BAZEL_FLAGS": "--config=release"})
    env = {
        **os.environ,
        "PATH": f"{tmp_path}{os.pathsep}{os.environ['PATH']}",
        "CALLS": str(calls),
    }
    subprocess.run(command, cwd=repo_root, env=env, check=True)
    return calls.read_text().splitlines()


@pytest.mark.parametrize("target", ["wheel", "bench-cpp"])
def test_the_flags_go_to_the_build_and_not_to_the_query(
    repo_root: Path, tmp_path: Path, target: str
) -> None:
    query, *rest = _calls(repo_root, tmp_path, target)
    assert query.startswith("query ")
    assert "--config=release" not in query
    assert rest and all("--config=release" in call for call in rest)


def test_wheel_looks_where_the_wheels_are(repo_root: Path, tmp_path: Path) -> None:
    query, *_ = _calls(repo_root, tmp_path, "wheel")
    assert "//python/..." in query
