""".bazelrc: the local registry comes before the central one on every platform.

Bazel applies a platform's `common:<os>` lines after every plain `common`
line, so a local registry set per platform behind a plain central registry
would be looked up second. Each platform names both, local first, and no
plain line names a registry.

A release compiles this repository's own files with fast-math, and no
dependency's: Bazel applies a per_file_copt where the label or the path of a
file matches, so the filter must match neither of a dependency's file.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
LOCAL = "%workspace%/tools/bazel/registry"
CENTRAL = "https://bcr.bazel.build"


def _registries(config: str) -> list[str]:
    lines = (ROOT / ".bazelrc").read_text(encoding="utf-8").splitlines()
    prefix = f"{config} --registry="
    return [line.removeprefix(prefix) for line in lines if line.startswith(prefix)]


def test_no_plain_line_names_a_registry() -> None:
    assert _registries("common") == []


@pytest.mark.parametrize(
    ("platform", "scheme"),
    [("linux", "file://"), ("macos", "file://"), ("windows", "file:///")],
)
def test_each_platform_looks_in_the_local_registry_first(
    platform: str, scheme: str
) -> None:
    assert _registries(f"common:{platform}") == [scheme + LOCAL, CENTRAL]


def test_only_own_files_are_compiled_with_fast_math() -> None:
    lines = (ROOT / ".bazelrc").read_text(encoding="utf-8").splitlines()
    fast = [
        line for line in lines if not line.startswith("#") and "-ffast-math" in line
    ]
    assert len(fast) == 1
    prefix = "build:release --per_file_copt="
    assert fast[0].startswith(prefix)
    pattern, _, options = fast[0].removeprefix(prefix).partition("@")
    assert "-fno-finite-math-only" in options.split(",")
    assert re.search(pattern, "//libs/edge:src/split.cpp")
    for name in (
        "@@opencv+//:modules/core/src/algorithm.cpp",
        "@opencv//:modules/core/src/algorithm.cpp",
        "external/opencv+/modules/core/src/algorithm.cpp",
    ):
        assert not re.search(pattern, name)
