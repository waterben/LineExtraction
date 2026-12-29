"""Tests of what the lsfm-analyzer wheel holds.

Bazel names the built wheel in ``LSFM_ANALYZER_WHEEL``; without it, as under a
plain ``pytest``, they skip.
"""

from __future__ import annotations

import os
import sys
import zipfile
from collections.abc import Iterator
from email import message_from_string
from pathlib import Path

import pytest

if "LSFM_ANALYZER_WHEEL" not in os.environ:
    pytest.skip("bazel test builds the wheel", allow_module_level=True)

#: The package's files in the wheel: the modules, the front end, the presets and
#: the examples with ground truth.
_PACKAGE = {
    "__init__.py",
    "comparison.py",
    "examples.py",
    "examples/synthetic_challenge.png",
    "examples/synthetic_challenge_gt.csv",
    "examples/synthetic_simple.png",
    "examples/synthetic_simple_gt.csv",
    "export.py",
    "installed.py",
    "jobs.py",
    "pair.py",
    "parameter_search.py",
    "presets/lsd_presets.json",
    "presets/lsd_search_spaces.json",
    "protocol.py",
    "py.typed",
    "results.py",
    "server.py",
    "session.py",
    "static/index.html",
    "static/pair.html",
    "static/viewer.js",
    "tools.py",
    "uploads.py",
    "views.py",
    "widget.py",
}


@pytest.fixture(scope="module")
def wheel() -> Iterator[zipfile.ZipFile]:
    with zipfile.ZipFile(Path(os.environ["LSFM_ANALYZER_WHEEL"])) as archive:
        yield archive


def _info(wheel: zipfile.ZipFile, name: str) -> str:
    """Read a file of the wheel's ``dist-info`` directory."""
    (path,) = [n for n in wheel.namelist() if n.endswith(f".dist-info/{name}")]
    return wheel.read(path).decode()


def test_the_package_holds_these_files(wheel: zipfile.ZipFile) -> None:
    held = {n for n in wheel.namelist() if ".dist-info/" not in n}
    assert held == {f"lsfm_analyzer/{name}" for name in _PACKAGE}


def test_it_requires_lsfm_of_its_own_version(wheel: zipfile.ZipFile) -> None:
    metadata = message_from_string(_info(wheel, "METADATA"))
    assert f"lsfm=={metadata['Version']}" in metadata.get_all("Requires-Dist", [])


def test_it_adds_the_command(wheel: zipfile.ZipFile) -> None:
    command = "lsfm-analyzer = lsfm_analyzer.server:main"
    assert command in _info(wheel, "entry_points.txt").splitlines()


def test_it_carries_the_license(wheel: zipfile.ZipFile) -> None:
    assert "MIT License" in _info(wheel, "LICENSE")


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
