"""tools/dev/doctor.sh: what it says about a tool that is installed, absent, or
on PATH and unable to run."""

from __future__ import annotations

import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "tools/dev/doctor.sh"
UTILITIES = ("bash", "readlink", "dirname", "awk", "sed", "head", "grep")


def _pins() -> dict[str, str]:
    """The pinned versions, read from the one file the script reads."""
    text = (ROOT / "containers/packages/toolchain.env").read_text(encoding="utf-8")
    return dict(re.findall(r"^([A-Z_]+_VERSION)=(\S+)$", text, flags=re.MULTILINE))


def _stub(bin_dir: Path, name: str, body: str) -> Path:
    path = bin_dir / name
    path.write_text(f"#!/bin/sh\n{body}\n", encoding="utf-8")
    path.chmod(0o755)
    return path


def _working_tools(bin_dir: Path) -> None:
    """A stub for every tool the script reports, each at its pinned version."""
    pins = _pins()
    _stub(
        bin_dir,
        "uv",
        f'case "$1" in run) echo "Python {pins["PYTHON_VERSION"]}.3" ;;'
        f' *) echo "uv {pins["UV_VERSION"]}" ;; esac',
    )
    _stub(bin_dir, "node", f'echo "v{pins["NODE_VERSION"]}"')
    # The web and cpp pins sit in blocks a repository without those modules
    # strips, and so does the script's probe of their tools.
    if "PNPM_VERSION" in pins:
        _stub(bin_dir, "pnpm", f'echo "{pins["PNPM_VERSION"]}"')
    if "BAZEL_VERSION" in pins:
        _stub(bin_dir, "bazel", f'echo "bazel {pins["BAZEL_VERSION"]}"')
    if "BUILDIFIER_VERSION" in pins:
        _stub(
            bin_dir,
            "buildifier",
            f'echo "buildifier version: {pins["BUILDIFIER_VERSION"]}"',
        )
    _stub(
        bin_dir,
        "shellcheck",
        f'echo "ShellCheck"; echo "version: {pins["SHELLCHECK_VERSION"]}"',
    )
    _stub(bin_dir, "actionlint", f'echo "{pins["ACTIONLINT_VERSION"]}"')


@pytest.fixture
def bin_dir(tmp_path: Path) -> Path:
    """A PATH holding only stubs, plus the shell utilities the script uses."""
    path = tmp_path / "bin"
    path.mkdir()
    for tool in UTILITIES:
        found = shutil.which(tool)
        assert found is not None, tool
        (path / tool).symlink_to(found)
    _working_tools(path)
    return path


def _doctor(bin_dir: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["bash", str(SCRIPT)],
        env={"PATH": str(bin_dir), "HOME": str(bin_dir.parent)},
        capture_output=True,
        text=True,
        check=False,
    )


def _row(result: subprocess.CompletedProcess[str], tool: str) -> str:
    rows = [line for line in result.stdout.splitlines() if line.split()[:1] == [tool]]
    assert len(rows) == 1, result.stdout
    return rows[0]


def _needs_pnpm() -> None:
    if "PNPM_VERSION" not in _pins():
        pytest.skip("this repository has no web stack, so doctor does not report pnpm")


def test_tools_at_their_pinned_versions_are_ok(bin_dir: Path) -> None:
    result = _doctor(bin_dir)
    assert result.returncode == 0, result.stderr
    assert "MISSING" not in result.stdout
    assert "BROKEN" not in result.stdout
    assert _row(result, "node").endswith("ok")


def test_a_tool_that_fails_to_run_is_broken(bin_dir: Path) -> None:
    _needs_pnpm()
    shim = _stub(bin_dir, "pnpm", 'echo "cannot create a cache directory" >&2; exit 1')
    result = _doctor(bin_dir)
    row = _row(result, "pnpm")
    assert row.endswith("BROKEN"), row
    assert str(shim) in row
    assert "(not installed)" not in row
    assert "MISSING" not in result.stdout


def test_a_tool_that_prints_no_version_is_broken(bin_dir: Path) -> None:
    _needs_pnpm()
    _stub(bin_dir, "pnpm", "exit 0")
    assert _row(_doctor(bin_dir), "pnpm").endswith("BROKEN")


def test_a_tool_that_is_absent_is_missing(bin_dir: Path) -> None:
    _needs_pnpm()
    (bin_dir / "pnpm").unlink()
    row = _row(_doctor(bin_dir), "pnpm")
    assert row.endswith("MISSING"), row
    assert "(not installed)" in row


def test_a_broken_tool_fails_the_run(bin_dir: Path) -> None:
    _stub(bin_dir, "node", "exit 3")
    result = _doctor(bin_dir)
    assert _row(result, "node").endswith("BROKEN")
    assert result.returncode != 0
    assert "1 broken" in result.stderr


def test_a_tool_at_another_version_is_a_mismatch(bin_dir: Path) -> None:
    _stub(bin_dir, "node", 'echo "v1.0.0"')
    result = _doctor(bin_dir)
    assert _row(result, "node").endswith("MISMATCH")
    assert result.returncode != 0


CPP_PACKAGES = ROOT / "containers/packages/ubuntu-cpp.txt"


def _cpp_packages() -> list[str]:
    if not CPP_PACKAGES.exists():
        pytest.skip(
            "this repository has no C++ stack, so doctor checks no system package"
        )
    lines = CPP_PACKAGES.read_text(encoding="utf-8").splitlines()
    return [
        line.strip()
        for line in lines
        if line.strip() and not line.lstrip().startswith("#")
    ]


def _stub_dpkg(bin_dir: Path, absent: set[str]) -> None:
    """A dpkg-query that reports every package installed but those in `absent`."""
    cases = "".join(f"  {name}) exit 1 ;;\n" for name in sorted(absent))
    _stub(
        bin_dir,
        "dpkg-query",
        f'package="$3"\ncase "$package" in\n{cases}  *) printf installed ;;\nesac',
    )


def test_installed_cpp_packages_are_ok(bin_dir: Path) -> None:
    packages = _cpp_packages()
    _stub_dpkg(bin_dir, set())
    result = _doctor(bin_dir)
    assert result.returncode == 0, result.stderr
    for package in packages:
        assert _row(result, package).endswith("ok")


def test_a_missing_cpp_package_fails_the_run(bin_dir: Path) -> None:
    packages = _cpp_packages()
    _stub_dpkg(bin_dir, {packages[0]})
    result = _doctor(bin_dir)
    assert _row(result, packages[0]).endswith("MISSING")
    assert result.returncode != 0
    assert "1 missing" in result.stderr


def test_without_dpkg_the_package_check_is_skipped(bin_dir: Path) -> None:
    _cpp_packages()
    result = _doctor(bin_dir)
    assert result.returncode == 0, result.stderr
    assert "dpkg-query is not on PATH" in result.stdout
