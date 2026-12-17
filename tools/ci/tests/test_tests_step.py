"""The gate's Tests step, run as written in ci.yml against a stub `make`: only
test-cpp may see the changed-file list, because make exports a command-line
variable into every recipe and nested make, and the Python suites test the
narrowing itself. The step runs in a scratch directory with no
`.github/ci.toml`, so tools/ci/targets.py takes the default make runner
rather than this repository's mapped commands; tools/ci/tests/test_targets.py
covers those."""

from __future__ import annotations

import os
import stat
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
CI = ROOT / ".github/workflows/ci.yml"

MAKE = """#!/bin/sh
echo "args=$* env=${CHANGED_FILES-unset}" >> "$STUB_LOG"
"""


def _script(step: str) -> str:
    lines = CI.read_text(encoding="utf-8").splitlines()
    start = lines.index(f"      - name: {step}")
    body: list[str] = []
    inside = False
    for line in lines[start + 1 :]:
        if line.startswith("      - "):
            break
        if line == "        run: |":
            inside = True
            continue
        if inside:
            if not line.startswith("          ") and line.strip():
                break
            body.append(line[10:])
    return "\n".join(body) + "\n"


def _run(tmp_path: Path, targets: str, changed: str) -> list[str]:
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    make = bin_dir / "make"
    make.write_text(MAKE, encoding="utf-8")
    make.chmod(make.stat().st_mode | stat.S_IEXEC)
    log = tmp_path / "make.log"
    env = {
        "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
        "STUB_LOG": str(log),
        "RUNNER_TEMP": str(tmp_path),
        "TARGETS": targets,
        "CHANGED_JSON": changed,
        "PYTHONPATH": str(ROOT),
    }
    # From a scratch directory with no .github/ci.toml, so the runner is make
    # whichever runner this repository uses: the step's split is the same.
    subprocess.run(
        ["bash", "-eo", "pipefail", "-c", _script("Tests")],
        env=env,
        check=True,
        cwd=tmp_path,
    )
    return log.read_text(encoding="utf-8").splitlines()


def test_only_test_cpp_gets_the_changed_files(tmp_path: Path) -> None:
    calls = _run(tmp_path, "test-py test-cpp test-web", '["native/a.cc"]')
    listed = f"CHANGED_FILES={tmp_path}/changed.json"
    narrowed = [c for c in calls if listed in c]
    assert narrowed == [f"args={listed} test-cpp env=unset"]
    whole = [c for c in calls if listed not in c]
    assert whole == ["args=test-py test-web env=unset"]


def test_without_a_list_every_target_runs_whole(tmp_path: Path) -> None:
    calls = _run(tmp_path, "test-py test-cpp", "")
    assert calls == ["args=test-py test-cpp env=unset"]


def test_without_test_cpp_nothing_is_narrowed(tmp_path: Path) -> None:
    calls = _run(tmp_path, "test-py", '["docs/a.md"]')
    assert calls == ["args=test-py env=unset"]
