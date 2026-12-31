"""The bridge that makes the bindings' extensions importable from the uv
environment: what it relies on uv for, what it copies, and what the bindings-env
target leaves behind."""

from __future__ import annotations

import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from tools.bazel.python import bridge
from tools.ci import targets

PROJECT = """\
[project]
name = "bridge-probe"
version = "0"
requires-python = ">=3.12"
dependencies = []
"""


def _uv(*args: str, cwd: Path) -> None:
    subprocess.run(
        ["uv", *args, "--python", sys.executable, "--quiet"], cwd=cwd, check=True
    )


@pytest.mark.skipif(shutil.which("uv") is None, reason="needs uv on the PATH")
def test_uv_sync_keeps_a_pth_file(tmp_path: Path) -> None:
    # The bridge is a .pth file no distribution owns. uv removes what it
    # installed and the lock no longer names, so the bridge only works if uv
    # leaves a file it never installed alone, under every sync the Makefile runs.
    (tmp_path / "pyproject.toml").write_text(PROJECT)
    _uv("sync", cwd=tmp_path)
    (site_packages,) = (tmp_path / ".venv" / "lib").glob("python3*/site-packages")
    pth = site_packages / bridge.PTH
    pth.write_text("/nonexistent\n")

    for sync in (["sync"], ["sync", "--frozen"], ["sync", "--reinstall"]):
        _uv(*sync, cwd=tmp_path)
        assert pth.exists(), f"uv {' '.join(sync)} removed it"
        assert pth.read_text() == "/nonexistent\n"


def test_names_each_modules_extension_and_stub() -> None:
    labels = ["//native/a/python:a_native_py", "//libs/b/python:b_native_py"]
    assert bridge.targets(labels) == [
        "//native/a/python:a_native",
        "//native/a/python:a_native_pyi",
        "//libs/b/python:b_native",
        "//libs/b/python:b_native_pyi",
    ]


def _built(root: Path, *names: str) -> list[Path]:
    out = root / "bazel-out" / "k8-fastbuild" / "bin" / "native" / "a" / "python"
    out.mkdir(parents=True)
    files = []
    for name in names:
        (out / name).write_text(name)
        # Bazel leaves its outputs read-only; the copy must still be replaceable.
        (out / name).chmod(0o555)
        files.append(out / name)
    return files


def test_copies_each_extension_and_stub(tmp_path: Path) -> None:
    files = _built(tmp_path, "a_native.so", "a_native.pyi")
    dest = tmp_path / "build" / "bindings"
    assert bridge.install(files, dest) == ["a_native.pyi", "a_native.so"]
    assert (dest / "a_native.so").read_text() == "a_native.so"
    assert (dest / "a_native.pyi").read_text() == "a_native.pyi"
    # A second run over a rebuilt extension replaces the read-only copy.
    bridge.install(files, dest)
    assert sorted(p.name for p in dest.iterdir()) == ["a_native.pyi", "a_native.so"]


def test_removes_a_copy_no_extension_produces(tmp_path: Path) -> None:
    dest = tmp_path / "build" / "bindings"
    dest.mkdir(parents=True)
    (dest / "gone_native.so").write_text("left over from a deleted package")
    files = _built(tmp_path, "a_native.so", "a_native.pyi")
    bridge.install(files, dest)
    assert not (dest / "gone_native.so").exists()


def test_leaves_what_is_not_an_extension_or_stub(tmp_path: Path) -> None:
    # A --dest pointed somewhere shared by mistake must not empty it.
    dest = tmp_path / "build"
    (dest / "doxygen").mkdir(parents=True)
    (dest / "notes.txt").write_text("someone else's")
    bridge.install(_built(tmp_path, "a_native.so"), dest)
    assert (dest / "notes.txt").exists()
    assert (dest / "doxygen").is_dir()


def test_refuses_two_extensions_with_one_name(tmp_path: Path) -> None:
    first = _built(tmp_path, "a_native.so")
    second = tmp_path / "elsewhere" / "a_native.so"
    second.parent.mkdir()
    second.write_text("another package's")
    with pytest.raises(SystemExit, match="a_native.so"):
        bridge.install([*first, second], tmp_path / "build" / "bindings")


def test_writes_the_pth_into_site_packages(tmp_path: Path) -> None:
    site_packages = tmp_path / ".venv" / "lib" / "python3.12" / "site-packages"
    site_packages.mkdir(parents=True)
    dest = tmp_path / "build" / "bindings"
    packages = tmp_path / "python"
    pth = bridge.write_pth(tmp_path / ".venv", dest, packages)
    assert pth == site_packages / bridge.PTH
    assert pth.read_text() == f"{dest.resolve()}\n{packages.resolve()}\n"


def test_runs_the_bazel_it_is_given_and_shows_its_errors(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    calls: list[tuple[list[str], dict[str, object]]] = []

    def run(command: list[str], **kwargs: object) -> subprocess.CompletedProcess[str]:
        calls.append((command, kwargs))
        return subprocess.CompletedProcess(command, 0, stdout="")

    monkeypatch.setattr(subprocess, "run", run)
    (tmp_path / ".venv" / "lib" / "python3.12" / "site-packages").mkdir(parents=True)
    bridge.main(
        [
            "--bazel",
            "/opt/bazelisk",
            "--venv",
            str(tmp_path / ".venv"),
            "--dest",
            str(tmp_path / "build" / "bindings"),
            "--config=release",
        ]
    )
    (command, kwargs), *_ = calls
    assert command[:2] == ["/opt/bazelisk", "query"]
    # `bazel query` refuses a configuration that only `build` defines.
    assert "--config=release" not in command
    # Bazel's own error, say from a broken BUILD file, reaches the terminal.
    assert "capture_output" not in kwargs
    assert "stderr" not in kwargs


def _bindings_env(root: Path) -> None:
    """Run `bindings-env` through the gate's runner: make, or the mapped
    command."""
    subprocess.run(
        [sys.executable, "-m", "tools.ci.targets", "run", "bindings-env"],
        cwd=root,
        check=True,
    )


def _imports_the_example(root: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [str(root / ".venv" / "bin" / "python"), "-c", "import le_geometry"],
        cwd=root,
        capture_output=True,
        text=True,
        check=False,
    )


def test_make_bindings_env_imports_the_example(repo_root: Path) -> None:
    _bindings_env(repo_root)
    names = {p.name for p in (repo_root / "build" / "bindings").iterdir()}
    assert {"le_geometry.pyi", "le_geometry.so"} <= names
    result = _imports_the_example(repo_root)
    assert result.returncode == 0, result.stderr


def test_the_venv_imports_copies_not_the_build(repo_root: Path) -> None:
    # bazel-bin follows the last build's configuration: after a sanitizer
    # build it names an instrumented extension, which cannot load into the
    # uninstrumented interpreter. The environment must name the copies.
    _bindings_env(repo_root)
    dest = (repo_root / "build" / "bindings").resolve()
    (pth,) = (repo_root / ".venv" / "lib").glob(f"python3*/site-packages/{bridge.PTH}")
    assert pth.read_text() == f"{dest}\n{(repo_root / 'python').resolve()}\n"
    for name in ("le_geometry.so", "le_geometry.pyi"):
        copy = dest / name
        assert copy.is_file()
        assert not copy.is_symlink()


def _dry_run(root: Path, target: str) -> list[str]:
    """What `target` runs, line by line: make's dry run, or the command the
    overlay maps it to where the repository keeps no Makefile."""
    return targets.recipe(root, target).splitlines()


def _first(lines: list[str], text: str) -> int:
    return next(i for i, line in enumerate(lines) if text in line)


@pytest.mark.parametrize(
    ("target", "after"),
    [("test-py", "pytest"), ("typecheck-py", "mypy"), ("setup", "uv sync")],
)
def test_the_python_targets_refresh_the_bridge_first(
    repo_root: Path, target: str, after: str
) -> None:
    # A dry run, since running test-py from inside test-py would recurse.
    lines = _dry_run(repo_root, target)
    bridge_at = _first(lines, "tools.bazel.python.bridge")
    if target == "setup":
        # The bridge writes into the .venv, so it runs once uv has synced it.
        assert _first(lines, after) < bridge_at
    else:
        assert bridge_at < _first(lines, after)


def test_ci_setup_builds_no_bindings(repo_root: Path) -> None:
    # CI's setup action runs setup-deps for every job, a draft's lint-only
    # run included; the Bazel build belongs to the targets that need it.
    assert not any(
        "tools.bazel.python.bridge" in line
        for line in _dry_run(repo_root, "setup-deps")
    )


def test_mypy_rejects_a_wrong_argument_type(repo_root: Path, tmp_path: Path) -> None:
    _bindings_env(repo_root)
    caller = tmp_path / "caller.py"
    caller.write_text("import le_geometry\n\nle_geometry.create_nms_color(1)\n")
    result = subprocess.run(
        [sys.executable, "-m", "mypy", "--config-file", "pyproject.toml", str(caller)],
        cwd=repo_root,
        capture_output=True,
        text=True,
        check=False,
    )
    assert "[arg-type]" in result.stdout, result.stdout
    assert "import-not-found" not in result.stdout


def test_the_venv_imports_the_python_packages(repo_root: Path) -> None:
    # A notebook kernel has no pytest `pythonpath`: it finds `python/` through
    # the bridge, so no notebook has to edit `sys.path`.
    _bindings_env(repo_root)
    result = subprocess.run(
        [str(repo_root / ".venv" / "bin" / "python"), "-I", "-c", "import lsfm"],
        cwd=repo_root / "docs",
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
