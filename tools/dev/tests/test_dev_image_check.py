"""tools/dev/dev-image-check.sh: what it builds, how it runs the gate inside
the image, in which tree, and that it removes what it made, run against a
stub `docker` and a scratch repository holding a copy of the script."""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "tools/dev/dev-image-check.sh"
UTILITIES = (
    "bash",
    "readlink",
    "dirname",
    "id",
    "tr",
    "mktemp",
    "rm",
    "cat",
    "git",
)
# The system directories first: a cloud sandbox can put a guard named like a
# utility, `rm` among them, earlier on PATH, and the stand-in PATH needs the
# real one.
SYSTEM_PATH = os.pathsep.join(("/usr/local/bin", "/usr/bin", "/bin"))

# Records each call as one line, the run's multi-line command included. A
# `run` also records, as the container would see it, the directory mounted at
# /workspace and what the staged and the unstaged change look like there, then
# exits with $STUB_RUN_STATUS.
STUB = r"""#!/bin/sh
echo "$*" | tr '\n' ' ' >> "$STUB_LOG"
echo >> "$STUB_LOG"
case "$1" in
build | rmi) exit 0 ;;
run)
  for arg in "$@"; do
    case "$arg" in *:/workspace) src="${arg%:/workspace}" ;; esac
  done
  {
    echo "MOUNT $src"
    [ -e "$src/.git" ] && echo "HAS_GIT"
    [ -f "$src/staged.txt" ] && echo "STAGED $(cat "$src/staged.txt")"
    echo "TRACKED $(cat "$src/tracked.txt")"
    echo "UNSTAGED $(cat "$src/unstaged.txt")"
  } >> "$STUB_MOUNT"
  exit "${STUB_RUN_STATUS:-0}"
  ;;
esac
exit 2
"""


def _git(repo: Path, *args: str) -> None:
    subprocess.run(
        ["git", "-C", str(repo), *args],
        check=True,
        capture_output=True,
        env={
            **os.environ,
            "GIT_AUTHOR_NAME": "t",
            "GIT_AUTHOR_EMAIL": "t@example.com",
            "GIT_COMMITTER_NAME": "t",
            "GIT_COMMITTER_EMAIL": "t@example.com",
        },
    )


@pytest.fixture
def session(tmp_path: Path) -> tuple[Path, dict[str, str]]:
    """A scratch repository with the script, one staged and one unstaged
    change, and a PATH holding the stub `docker` and the utilities the script
    uses. The script finds its repository from its own location."""
    repo = tmp_path / "repo"
    (repo / "tools/dev").mkdir(parents=True)
    (repo / "containers").mkdir()
    shutil.copy2(SCRIPT, repo / "tools/dev/dev-image-check.sh")
    (repo / "containers/dev.Dockerfile").write_text("FROM scratch\n", encoding="utf-8")
    (repo / "tracked.txt").write_text("committed\n", encoding="utf-8")
    (repo / "unstaged.txt").write_text("committed\n", encoding="utf-8")
    _git(repo, "init", "--quiet")
    _git(repo, "add", "--all")
    _git(repo, "commit", "--quiet", "--message", "base")
    (repo / "tracked.txt").write_text("staged edit\n", encoding="utf-8")
    (repo / "staged.txt").write_text("staged new file\n", encoding="utf-8")
    _git(repo, "add", "tracked.txt", "staged.txt")
    (repo / "unstaged.txt").write_text("unstaged edit\n", encoding="utf-8")

    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    for tool in UTILITIES:
        found = shutil.which(tool, path=SYSTEM_PATH) or shutil.which(tool)
        if found:
            (bin_dir / tool).symlink_to(found)
    docker = bin_dir / "docker"
    docker.write_text(STUB, encoding="utf-8")
    docker.chmod(0o755)
    scratch = tmp_path / "scratch"
    scratch.mkdir()
    env = {
        "PATH": str(bin_dir),
        "HOME": str(tmp_path / "home"),
        "TMPDIR": str(scratch),
        "STUB_LOG": str(tmp_path / "calls.log"),
        "STUB_MOUNT": str(tmp_path / "mount.log"),
        "GIT_CONFIG_NOSYSTEM": "1",
    }
    return repo, env


def _run(repo: Path, env: dict[str, str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [str(repo / "tools/dev/dev-image-check.sh")],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )


def _calls(env: dict[str, str]) -> list[str]:
    return Path(env["STUB_LOG"]).read_text(encoding="utf-8").splitlines()


def _mount(env: dict[str, str]) -> list[str]:
    return Path(env["STUB_MOUNT"]).read_text(encoding="utf-8").splitlines()


def test_the_script_is_executable() -> None:
    assert os.access(SCRIPT, os.X_OK)


def test_the_gate_runs_inside_the_image(
    session: tuple[Path, dict[str, str]],
) -> None:
    repo, env = session
    result = _run(repo, env)
    assert result.returncode == 0, result.stderr
    assert "dev image check: ok" in result.stdout
    calls = _calls(env)
    builds = [c for c in calls if c.startswith("build ")]
    assert len(builds) == 1
    # The image is built from the staged copy, under a tag of its own, and
    # runs that same tag.
    build = builds[0].split()
    context = build[-1]
    assert context.endswith("/src")
    assert f"--file {context}/containers/dev.Dockerfile" in builds[0]
    tag = build[build.index("--tag") + 1]
    assert tag.startswith("dev-image-check:")
    assert tag != "dev-image-check:local"
    runs = [c for c in calls if c.startswith("run ")]
    assert len(runs) == 1
    run = runs[0]
    assert f"--user {os.getuid()}:{os.getgid()}" in run
    assert "HOME=/tmp/" in run
    assert "USER=ci" in run
    assert "npm_config_store_dir=/tmp/" in run
    assert "LINEEXTRACTION_REQUIRE_OPENSPEC=1" in run
    assert ":/workspace" in run
    # Through the targets runner: make, or the mapped commands where the
    # repository keeps no Makefile.
    runner = "python3 -m tools.ci.targets run"
    setup, doctor, check = (
        run.find(f"{runner} setup-deps"),
        run.find(f"{runner} doctor"),
        run.find(f"{runner} agents-check lint format-check"),
    )
    assert 0 < setup < doctor < check
    assert "set -euo pipefail" in run
    assert "docker.sock" not in run
    tag = builds[0].split("--tag ")[1].split()[0]
    assert any(c.startswith("rmi ") and tag in c for c in calls)


def test_the_gate_runs_in_a_copy_of_the_staged_tree(
    session: tuple[Path, dict[str, str]],
) -> None:
    """Mounting the live checkout would let the inner `setup-deps`
    rewrite the host's `.venv` and `node_modules`, so the container gets a
    clone with the index's changes applied: the staged ones are in it, the
    unstaged one is not."""
    repo, env = session
    result = _run(repo, env)
    assert result.returncode == 0, result.stderr
    mount = _mount(env)
    mounted = Path(mount[0].removeprefix("MOUNT "))
    assert mounted != repo
    assert repo not in mounted.parents
    assert "HAS_GIT" in mount
    assert "STAGED staged new file" in mount
    assert "TRACKED staged edit" in mount
    assert "UNSTAGED committed" in mount
    # Nothing was written into the live checkout.
    assert (repo / "unstaged.txt").read_text(encoding="utf-8") == "unstaged edit\n"


def test_an_empty_index_still_runs(session: tuple[Path, dict[str, str]]) -> None:
    repo, env = session
    _git(repo, "reset", "--quiet", "--hard")
    result = _run(repo, env)
    assert result.returncode == 0, result.stderr
    assert "TRACKED committed" in _mount(env)


def test_the_copy_is_removed_afterwards(
    session: tuple[Path, dict[str, str]],
) -> None:
    repo, env = session
    assert _run(repo, env).returncode == 0
    mounted = Path(_mount(env)[0].removeprefix("MOUNT "))
    assert not mounted.exists()
    assert list(Path(env["TMPDIR"]).iterdir()) == []


def test_a_failure_fails_and_removes_the_image_and_the_copy(
    session: tuple[Path, dict[str, str]],
) -> None:
    repo, env = session
    env["STUB_RUN_STATUS"] = "1"
    result = _run(repo, env)
    assert result.returncode != 0
    assert "dev image check: ok" not in result.stdout
    calls = _calls(env)
    builds = [c for c in calls if c.startswith("build ")]
    tag = builds[0].split("--tag ")[1].split()[0]
    assert any(c.startswith("rmi ") and tag in c for c in calls)
    assert list(Path(env["TMPDIR"]).iterdir()) == []
