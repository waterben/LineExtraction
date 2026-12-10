""".bazelrc: the local registry comes before the central one on every platform.

Bazel applies a platform's `common:<os>` lines after every plain `common`
line, so a local registry set per platform behind a plain central registry
would be looked up second. Each platform names both, local first, and no
plain line names a registry.
"""

from __future__ import annotations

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
