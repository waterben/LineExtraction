"""The command `.github/workflows/memory-checks.yml` runs for each sanitizer."""

from __future__ import annotations

import re
from pathlib import Path

import pytest

from tools.ci import targets

ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = ROOT / ".github" / "workflows" / "memory-checks.yml"


@pytest.mark.parametrize("sanitizer", ["asan", "ubsan"])
def test_builds_the_tests_only(sanitizer: str) -> None:
    """The runner fills a command from its arguments, never from the
    environment, so a flag passed the wrong way is dropped without a word."""
    text = WORKFLOW.read_text(encoding="utf-8")
    run = re.search(r"run: python3 -m tools\.ci\.targets run (.+)", text)
    assert run is not None
    words = run[1].replace("${{ matrix.sanitizer }}", sanitizer).split()
    variables = dict(word.split("=", 1) for word in words[:-1])

    command = targets.command(ROOT, words[-1], variables)[-1]

    assert f"--config={sanitizer} " in command
    assert " --build_tests_only " in command
