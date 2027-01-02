"""Tests of build.sh, with a stand-in for Bazel."""

import os
import subprocess
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]

# Answers what build.sh asks of Bazel, for two wheels, of which only the first
# names the CUDA toolkit in its version. Like the real one, `cquery` takes
# exactly one query expression.
FAKE_BAZEL = """#!/usr/bin/env bash
set -euo pipefail
command="$1"
shift
expressions=()
for argument in "$@"; do
  [[ "$argument" == --* ]] || expressions+=("$argument")
done
case "$command" in
  query)
    echo //python:first_wheel
    [[ "$*" == *'attr(version, "CUDA_LOCAL_VERSION", '* ]] || echo //python:second_wheel
    ;;
  build) ;;
  info) echo "$FAKE_EXECROOT" ;;
  cquery)
    if [[ ${#expressions[@]} -ne 1 ]]; then
      echo "ERROR: unexpected token after query expression" >&2
      exit 2
    fi
    for name in first second; do
      [[ "${expressions[0]}" != *"${name}_wheel"* ]] || echo "bin/$name.whl"
    done
    ;;
  *) exit 1 ;;
esac
"""


def build(tmp_path: Path, *options: str) -> Path:
    """Run build.sh with the stand-in and return the directory it filled."""
    tools = tmp_path / "tools"
    tools.mkdir()
    bazel = tools / "bazel"
    bazel.write_text(FAKE_BAZEL)
    bazel.chmod(0o755)
    execroot = tmp_path / "execroot"
    (execroot / "bin").mkdir(parents=True)
    for name in ("first", "second"):
        (execroot / "bin" / f"{name}.whl").write_text(name)
    out = tmp_path / "out"

    subprocess.run(
        [str(REPO_ROOT / "tools/release/build.sh"), *options, "2026.01.05.0", str(out)],
        check=True,
        env={
            **os.environ,
            "PATH": f"{tools}{os.pathsep}{os.environ['PATH']}",
            "FAKE_EXECROOT": str(execroot),
        },
    )
    return out


def test_every_wheel_is_copied_with_its_checksum(tmp_path: Path) -> None:
    out = build(tmp_path)

    assert sorted(path.name for path in out.iterdir()) == [
        "SHA256SUMS",
        "first.whl",
        "second.whl",
    ]
    assert len((out / "SHA256SUMS").read_text().splitlines()) == 2


def test_a_cuda_build_makes_only_the_wheels_of_the_toolkit(tmp_path: Path) -> None:
    out = build(tmp_path, "--cuda")

    assert [path.name for path in out.iterdir()] == ["first.whl"]
