"""tools/dev/check-available.sh: whether a validation command can run in this
session, answered without running it."""

from __future__ import annotations

import os
import subprocess
import tomllib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "tools/dev/check-available.sh"
UNAVAILABLE = 77


def _stub(bin_dir: Path, name: str, status: int = 0) -> None:
    path = bin_dir / name
    path.write_text(f"#!/bin/sh\nexit {status}\n", encoding="utf-8")
    path.chmod(0o755)


@pytest.fixture
def session(tmp_path: Path) -> tuple[Path, dict[str, str]]:
    """A PATH holding only stubs, plus the shell utilities the script uses."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    for tool in ("bash", "readlink", "dirname"):
        found = subprocess.run(
            ["bash", "-c", f"command -v {tool}"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
        (bin_dir / tool).symlink_to(found)
    _stub(bin_dir, "make")
    requirements = tmp_path / "requirements.txt"
    requirements.write_text(
        "# a comment\nimages docker\ntest-cpp bazel\n", encoding="utf-8"
    )
    env = {
        "PATH": str(bin_dir),
        "CHECK_REQUIREMENTS": str(requirements),
        "HOME": str(tmp_path),
    }
    return bin_dir, env


def _check(
    env: dict[str, str], command: str, target: str | None = None
) -> subprocess.CompletedProcess[str]:
    option = ["--target", target] if target else []
    return subprocess.run(
        [str(SCRIPT), *option, command],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )


def test_a_command_whose_program_is_installed_is_available(
    session: tuple[Path, dict[str, str]],
) -> None:
    _, env = session
    result = _check(env, "make lint-py")
    assert result.returncode == 0, result.stderr
    assert "available: make lint-py" in result.stdout


def test_a_command_whose_program_is_missing_is_unavailable(
    session: tuple[Path, dict[str, str]],
) -> None:
    _, env = session
    result = _check(env, "FOO=1 uv run pytest tools")
    assert result.returncode == UNAVAILABLE
    assert "uv is not installed in this session" in result.stderr


def test_a_target_needing_a_missing_program_is_unavailable(
    session: tuple[Path, dict[str, str]],
) -> None:
    bin_dir, env = session
    result = _check(env, "make test-cpp")
    assert result.returncode == UNAVAILABLE
    assert "make test-cpp needs bazel" in result.stderr
    _stub(bin_dir, "bazel")
    assert _check(env, "make test-cpp").returncode == 0


def test_a_target_needing_docker_needs_a_daemon_that_answers(
    session: tuple[Path, dict[str, str]],
) -> None:
    bin_dir, env = session
    _stub(bin_dir, "docker", status=1)
    result = _check(env, "make SANITIZER=asan images")
    assert result.returncode == UNAVAILABLE
    assert "no Docker daemon answers" in result.stderr
    (bin_dir / "docker").unlink()
    _stub(bin_dir, "docker")
    assert _check(env, "make images").returncode == 0


def test_a_mapped_target_is_checked_by_its_requirements(
    session: tuple[Path, dict[str, str]],
) -> None:
    """`--target` names the make target a mapped command stands for: its
    requirements decide, and the shell line's first word is not a program."""
    bin_dir, env = session
    (bin_dir / "make").unlink()
    line = 'patterns="$(python3 -m tools.cpp.roots --patterns)" && bazel test $patterns'
    result = _check(env, line, "test-cpp")
    assert result.returncode == UNAVAILABLE, result.stdout
    assert "test-cpp needs bazel" in result.stderr
    _stub(bin_dir, "bazel")
    result = _check(env, line, "test-cpp")
    assert result.returncode == 0, result.stderr
    assert result.stdout.startswith("available: ")
    assert (
        _check(env, "if true; then uv run ruff check .; fi", "lint-py").returncode == 0
    )


def test_a_target_option_without_a_target_is_a_usage_error(
    session: tuple[Path, dict[str, str]],
) -> None:
    _, env = session
    result = subprocess.run(
        [str(SCRIPT), "--target"], env=env, capture_output=True, text=True, check=False
    )
    assert result.returncode == 2


def test_the_command_is_never_run(
    session: tuple[Path, dict[str, str]], tmp_path: Path
) -> None:
    _, env = session
    marker = tmp_path / "ran"
    result = _check(env, f"bash -c 'touch {marker}'")
    assert result.returncode == 0
    assert not marker.exists()


def test_a_missing_command_is_a_usage_error(
    session: tuple[Path, dict[str, str]],
) -> None:
    _, env = session
    assert _check(env, "  ").returncode == 2


def _targets() -> set[str]:
    """The targets this repository runs: its Makefile's, or, without one, the
    ones its overlay maps."""
    if not (ROOT / "Makefile").exists():
        overlay = tomllib.loads(
            (ROOT / ".agents/project.toml").read_text(encoding="utf-8")
        )
        return set(overlay["commands"]["make"])
    make = subprocess.run(
        ["make", "-pn", "-f", "Makefile"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
        env={**os.environ, "MAKEFLAGS": ""},
    ).stdout
    return {line.split(":", 1)[0] for line in make.splitlines() if ":" in line}


def test_the_requirements_name_only_make_targets_the_makefile_has() -> None:
    targets = _targets()
    listed = [
        line.split()[0]
        for line in (ROOT / "tools/dev/check-requirements.txt")
        .read_text(encoding="utf-8")
        .splitlines()
        if line.strip() and not line.startswith("#")
    ]
    assert sorted(set(listed) - targets) == []


def test_the_bindings_bridge_needs_bazel(
    session: tuple[Path, dict[str, str]],
) -> None:
    """With the bindings and the Python stack on, `test-py`, `typecheck-py` and
    `bindings-env` run the Bazel build through the bridge, so a session
    without Bazel leaves them to CI. Without the bridge the targets do not
    exist, and neither does the requirement."""
    if "bindings-env" not in _targets():
        pytest.skip("this repository has no bindings bridge, so no target needs it")
    _, env = session
    env = {**env, "CHECK_REQUIREMENTS": str(ROOT / "tools/dev/check-requirements.txt")}
    for target in ("test-py", "typecheck-py", "bindings-env"):
        result = _check(env, f"make {target}")
        assert result.returncode == UNAVAILABLE, (target, result.stdout)
        assert f"make {target} needs bazel" in result.stderr


def test_the_image_scan_needs_a_docker_daemon(
    session: tuple[Path, dict[str, str]],
) -> None:
    """`images-scan` builds, saves and scans images, so a session without a
    Docker daemon leaves it to CI instead of failing it."""
    if "images-scan" not in _targets():
        pytest.skip("this repository has no containers module, so no scan target")
    bin_dir, env = session
    env = {**env, "CHECK_REQUIREMENTS": str(ROOT / "tools/dev/check-requirements.txt")}
    _stub(bin_dir, "docker", status=1)
    result = _check(env, "make images-scan")
    assert result.returncode == UNAVAILABLE, result.stdout
    assert "no Docker daemon answers" in result.stderr
    (bin_dir / "docker").unlink()
    _stub(bin_dir, "docker")
    assert _check(env, "make images-scan").returncode == 0


def test_the_dev_image_check_needs_a_docker_daemon(
    session: tuple[Path, dict[str, str]],
) -> None:
    """`dev-image-check` builds the dev image and runs the gate in it, so a
    session without a Docker daemon leaves it to CI instead of failing it."""
    assert "dev-image-check" in _targets()
    bin_dir, env = session
    env = {**env, "CHECK_REQUIREMENTS": str(ROOT / "tools/dev/check-requirements.txt")}
    _stub(bin_dir, "docker", status=1)
    result = _check(env, "make dev-image-check")
    assert result.returncode == UNAVAILABLE, result.stdout
    assert "no Docker daemon answers" in result.stderr
    (bin_dir / "docker").unlink()
    _stub(bin_dir, "docker")
    assert _check(env, "make dev-image-check").returncode == 0


def test_a_target_needing_several_commands_needs_each(
    session: tuple[Path, dict[str, str]], tmp_path: Path
) -> None:
    """`prefetch-cpp` clones with git and fetches with Bazel, so a session
    lacking either leaves it to CI."""
    if "prefetch-cpp" not in _targets():
        pytest.skip("this repository has no cpp stack, so no prefetch target")
    bin_dir, env = session
    env = {**env, "CHECK_REQUIREMENTS": str(ROOT / "tools/dev/check-requirements.txt")}
    _stub(bin_dir, "bazel")
    result = _check(env, "make prefetch-cpp")
    assert result.returncode == UNAVAILABLE, result.stdout
    assert "make prefetch-cpp needs git" in result.stderr
    _stub(bin_dir, "git")
    assert _check(env, "make prefetch-cpp").returncode == 0
    (bin_dir / "bazel").unlink()
    result = _check(env, "make prefetch-cpp")
    assert result.returncode == UNAVAILABLE, result.stdout
    assert "make prefetch-cpp needs bazel" in result.stderr
