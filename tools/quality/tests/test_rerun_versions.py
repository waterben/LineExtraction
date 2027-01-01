"""The Rerun version the documents name is the one the build installs."""

from __future__ import annotations

import re
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]

# A three-part 0.x version that is not a lower bound ("0.29.0" after ">=") and
# not part of an address such as 127.0.0.1.
EXACT = re.compile(r"(?<!>=)(?<![\d.])0\.\d+\.\d+(?!\.?\d)")
SERIES = re.compile(r"(?<![\d.])(0\.\d+)\.x")


def read(path: str) -> str:
    return (ROOT / path).read_text(encoding="utf-8")


def found(pattern: str, text: str) -> str:
    match = re.search(pattern, text, re.MULTILINE)
    assert match, pattern
    return match.group(1)


def python_version() -> str:
    packages = tomllib.loads(read("uv.lock"))["package"]
    (version,) = [p["version"] for p in packages if p["name"] == "rerun-sdk"]
    return str(version)


def stray_versions(text: str, version: str) -> list[str]:
    series = version.rsplit(".", 1)[0]
    exact = [v for v in EXACT.findall(text) if v != version]
    return exact + [f"{v}.x" for v in SERIES.findall(text) if v != series]


def test_the_builds_install_one_version() -> None:
    lock = read("tools/bazel/python/requirements_lock.txt")
    assert found(r"^rerun-sdk==([\d.]+)", lock) == python_version()
    cpp = found(
        r"rerun/releases/download/([\d.]+)/rerun_cpp_sdk\.zip", read("MODULE.bazel")
    )
    assert cpp == python_version()


def test_the_rerun_guide_names_that_version() -> None:
    guide = read("docs/RERUN.md")
    assert python_version() in EXACT.findall(guide)
    assert stray_versions(guide, python_version()) == []


def test_the_license_ledger_names_that_version() -> None:
    ledger = read("docs/LICENSES.md")
    assert found(r"^\| rerun_sdk \| ([\d.]+) \|", ledger) == python_version()


def test_a_diverging_pin_is_reported() -> None:
    text = (
        "pip install rerun-sdk==0.1.0, version 0.1.x, then 0.2.3. Keep "
        "rerun-sdk>=0.1.0 and 127.0.0.1 and 0.0.0.0."
    )
    assert stray_versions(text, "0.2.3") == ["0.1.0", "0.1.x"]
