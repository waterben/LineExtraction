"""tools/dev/online-session-setup.sh: what a cloud session's setup runs, and
that no step of it can stop the steps after it."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "tools/dev/online-session-setup.sh"
CPP_PACKAGES = ROOT / "containers/packages/ubuntu-cpp.txt"
UTILITIES = ("bash", "readlink", "dirname", "grep", "env")
NONINTERACTIVE = "DEBIAN_FRONTEND=noninteractive"


def _stub(path: Path, body: str) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"#!/bin/sh\n{body}\n", encoding="utf-8")
    path.chmod(0o755)
    return path


def cpp_package_names() -> list[str]:
    """The packages the list names, as bootstrap.sh reads it."""
    return [
        line.strip()
        for line in CPP_PACKAGES.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]


class Session:
    """A copy of the setup in a scratch checkout, with stubs for what it runs."""

    def __init__(self, tmp_path: Path) -> None:
        self.checkout = tmp_path / "checkout"
        self.home = tmp_path / "home"
        self.home.mkdir()
        self.calls = tmp_path / "calls.log"
        self.calls.touch()
        script = self.checkout / "tools/dev/online-session-setup.sh"
        script.parent.mkdir(parents=True)
        shutil.copy(SCRIPT, script)
        self.script = script
        if CPP_PACKAGES.exists():
            listed = self.checkout / "containers/packages/ubuntu-cpp.txt"
            listed.parent.mkdir(parents=True)
            shutil.copy(CPP_PACKAGES, listed)
        _stub(
            self.checkout / "tools/dev/install-tools.sh",
            f'echo "install-tools $*" >>"{self.calls}"',
        )
        self.bin = tmp_path / "bin"
        self.bin.mkdir()
        for tool in UTILITIES:
            found = shutil.which(tool)
            assert found is not None, tool
            (self.bin / tool).symlink_to(found)
        self.stub_id(1000)
        self.stub_sudo()
        self.stub_make("")
        self.stub_dpkg()
        self.stub_apt("")

    def stub_id(self, uid: int) -> None:
        """An ``id`` that reports ``uid``, so the test picks the user."""
        _stub(self.bin / "id", f"echo {uid}")

    def stub_sudo(self) -> None:
        """A sudo that logs its arguments, drops a leading ``-n``, and runs the rest."""
        _stub(
            self.bin / "sudo",
            f'echo "sudo $*" >>"{self.calls}"\n[ "$1" = -n ] && shift\nexec "$@"',
        )

    def stub_make(self, extra: str) -> None:
        """A target runner, `python3 -m tools.ci.targets run`, that records
        its targets as the make call it stands for, from the directory it ran
        in, then runs ``extra``; any other python3 call fails."""
        _stub(
            self.bin / "python3",
            '[ "$1 $2 $3" = "-m tools.ci.targets run" ] || exit 127\n'
            "shift 3\n"
            f'echo "make -C $(pwd) $*" >>"{self.calls}"\n{extra}',
        )

    def stub_dpkg(self, status: dict[str, str | None] | None = None) -> None:
        """A dpkg-query that logs each package it is asked about and prints its
        db:Status-Status, or exits 1 for a name it does not know. Every listed
        package is installed unless ``status`` says otherwise; None is unknown."""
        known: dict[str, str | None] = {}
        if CPP_PACKAGES.exists():
            known.update(dict.fromkeys(cpp_package_names(), "installed"))
        known.update(status or {})
        arms = "".join(
            f"  {name}) printf '%s' '{state}' ;;\n"
            for name, state in known.items()
            if state is not None
        )
        _stub(
            self.bin / "dpkg-query",
            "for package do :; done\n"
            f'echo "dpkg-query $package" >>"{self.calls}"\n'
            f'case "$package" in\n{arms}  *) exit 1 ;;\nesac',
        )

    def stub_apt(self, extra: str) -> None:
        """An apt-get that records its arguments and its frontend, then runs ``extra``."""
        _stub(
            self.bin / "apt-get",
            f'echo "apt-get $* DEBIAN_FRONTEND=$DEBIAN_FRONTEND" >>"{self.calls}"\n{extra}',
        )

    def run(self, remote: str | None = "true") -> subprocess.CompletedProcess[str]:
        env = {"PATH": str(self.bin), "HOME": str(self.home)}
        if remote is not None:
            env["CLAUDE_CODE_REMOTE"] = remote
        return subprocess.run(
            ["bash", str(self.script)],
            env=env,
            capture_output=True,
            text=True,
            check=False,
            cwd=self.home,
        )

    def lines(self) -> list[str]:
        return self.calls.read_text(encoding="utf-8").splitlines()

    def made(self) -> list[str]:
        return [line for line in self.lines() if line.startswith("make ")]


@pytest.fixture
def session(tmp_path: Path) -> Session:
    return Session(tmp_path)


# The prefetch exists only in a repository with the C++ stack. Gate on the
# command itself: the scaffold's block markers do not survive generation.
needs_cpp = pytest.mark.skipif(
    "prefetch-cpp" not in SCRIPT.read_text(encoding="utf-8"),
    reason="this repository has no C++ stack, so its setup prefetches nothing",
)

# The package list exists only in a repository with the C++ stack.
needs_cpp_packages = pytest.mark.skipif(
    not CPP_PACKAGES.exists(),
    reason="this repository has no C++ package list, so its setup installs nothing",
)


@needs_cpp
def test_the_setup_prefetches_cpp(session: Session) -> None:
    result = session.run()
    assert result.returncode == 0, result.stderr
    prefetches = [call for call in session.made() if "prefetch-cpp" in call]
    assert len(prefetches) == 1, session.made()
    # From the repository root, and after the online configuration is selected.
    assert f"-C {session.checkout}" in prefetches[0]
    rc = (session.home / ".bazelrc").read_text(encoding="utf-8")
    assert "common --config=online" in rc.splitlines()


@needs_cpp
def test_the_session_gets_one_capped_disk_cache_once(session: Session) -> None:
    assert session.run().returncode == 0
    assert session.run().returncode == 0
    lines = (session.home / ".bazelrc").read_text(encoding="utf-8").splitlines()
    cache = f"common --disk_cache={session.home}/.cache/bazel-disk"
    assert lines.count(cache) == 1, lines
    assert lines.count("common --experimental_disk_cache_gc_max_size=10G") == 1


@needs_cpp
def test_the_prefetch_runs_after_the_tools_are_installed(session: Session) -> None:
    session.run()
    lines = session.calls.read_text(encoding="utf-8").splitlines()
    install = next(
        i for i, line in enumerate(lines) if line.startswith("install-tools")
    )
    prefetch = next(i for i, line in enumerate(lines) if "prefetch-cpp" in line)
    assert install < prefetch, lines


@needs_cpp
def test_a_failed_prefetch_does_not_stop_the_setup(session: Session) -> None:
    session.stub_make(
        'case "$*" in *prefetch-cpp*) echo "mismatch for @x" >&2; exit 1 ;; esac'
    )
    result = session.run()
    assert result.returncode == 0, result.stderr
    assert "prefetch-cpp" in result.stderr
    assert "mismatch for @x" in result.stderr
    assert any("setup-deps" in call for call in session.made()), session.made()


@needs_cpp
def test_a_failed_install_still_tries_the_prefetch(session: Session) -> None:
    _stub(session.checkout / "tools/dev/install-tools.sh", "exit 1")
    result = session.run()
    assert result.returncode == 0, result.stderr
    assert any("prefetch-cpp" in call for call in session.made()), session.made()


@needs_cpp_packages
def test_missing_cpp_packages_are_installed(session: Session) -> None:
    session.stub_dpkg(status={"g++": None, "gdb": None})
    result = session.run()
    assert result.returncode == 0, result.stderr
    lines = session.lines()
    update = f"apt-get update {NONINTERACTIVE}"
    install = f"apt-get install --yes --no-install-recommends g++ gdb {NONINTERACTIVE}"
    prefetch = next(i for i, line in enumerate(lines) if "prefetch-cpp" in line)
    assert lines.count(update) == 1, lines
    assert install in lines, lines
    assert lines.index(update) < lines.index(install) < prefetch, lines
    # A non-root user installs through sudo, and never blocks on a prompt.
    sudo_calls = [line for line in lines if line.startswith("sudo ")]
    assert sudo_calls, lines
    assert all(line.startswith("sudo -n ") for line in sudo_calls), lines


@needs_cpp_packages
def test_a_removed_package_is_installed_and_an_installed_one_is_not(
    session: Session,
) -> None:
    # config-files is a removed package: its configuration remains, so it is
    # missing. An installed package stays installed, even when it is held.
    session.stub_dpkg(status={"g++": "config-files", "gdb": "installed"})
    result = session.run()
    assert result.returncode == 0, result.stderr
    installs = [line for line in session.lines() if line.startswith("apt-get install")]
    assert installs == [
        f"apt-get install --yes --no-install-recommends g++ {NONINTERACTIVE}"
    ], session.lines()


@needs_cpp_packages
def test_the_root_path_needs_no_sudo(session: Session) -> None:
    session.stub_id(0)
    (session.bin / "sudo").unlink()
    session.stub_dpkg(status={"g++": None, "gdb": None})
    result = session.run()
    assert result.returncode == 0, result.stderr
    lines = session.lines()
    update = f"apt-get update {NONINTERACTIVE}"
    install = f"apt-get install --yes --no-install-recommends g++ gdb {NONINTERACTIVE}"
    assert update in lines, lines
    assert install in lines, lines
    assert lines.index(update) < lines.index(install), lines


@needs_cpp_packages
def test_installed_cpp_packages_cost_nothing(session: Session) -> None:
    result = session.run()
    assert result.returncode == 0, result.stderr
    lines = session.lines()
    queried = {
        line.removeprefix("dpkg-query ")
        for line in lines
        if line.startswith("dpkg-query ")
    }
    assert set(cpp_package_names()) <= queried, lines
    assert not any(line.startswith("apt-get") for line in lines), lines


@needs_cpp_packages
def test_a_failed_package_install_does_not_stop_the_setup(session: Session) -> None:
    session.stub_dpkg(status={"g++": None, "gdb": None})
    session.stub_apt('case "$*" in install*) echo "E: boom" >&2; exit 1 ;; esac')
    result = session.run()
    assert result.returncode == 0, result.stderr
    assert "E: boom" in result.stderr
    assert "failed" in result.stderr
    assert "g++ gdb" in result.stderr
    assert any("setup-deps" in call for call in session.made()), session.made()
    assert any("prefetch-cpp" in call for call in session.made()), session.made()


@pytest.mark.parametrize("remote", [None, "false"])
def test_outside_a_cloud_session_it_does_nothing(
    session: Session, remote: str | None
) -> None:
    result = session.run(remote)
    assert result.returncode == 0, result.stderr
    assert session.made() == []
    assert not (session.home / ".bazelrc").exists()
