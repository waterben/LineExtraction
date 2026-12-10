"""Shared fixtures, for every test tree.

At the repository root rather than under ``python/`` so the tooling tests under
``tools/`` see the same fixtures as the package tests.

``repo_root`` is resolved from this file rather than from the working directory,
so a test sees the same tree however pytest was invoked.
"""

from __future__ import annotations

from pathlib import Path

import pytest


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return Path(__file__).resolve().parent
