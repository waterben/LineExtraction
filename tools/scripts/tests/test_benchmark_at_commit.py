"""tools/scripts/benchmark_at_commit.sh: what it puts into the worktree of an
older commit, what it runs there, and what it leaves behind."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "benchmark_at_commit.sh"


def _git(repo: Path, *args: str) -> str:
    done = subprocess.run(
        ["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@t", *args],
        check=True,
        capture_output=True,
        text=True,
    )
    return done.stdout.strip()


class Checkout:
    """A repository with two commits, and a bazel that records what it sees."""

    def __init__(self, tmp_path: Path) -> None:
        self.root = tmp_path / "checkout"
        self.tmp = tmp_path / "tmp"
        self.tmp.mkdir()
        self.calls = tmp_path / "calls.log"
        self.calls.touch()
        (self.root / "tools/scripts").mkdir(parents=True)
        shutil.copy(SCRIPT, self.root / "tools/scripts" / SCRIPT.name)
        self.write("library.txt", "old")
        _git(self.root, "init", "--quiet")
        _git(self.root, "add", "-A")
        _git(self.root, "commit", "--quiet", "-m", "before")
        self.old = _git(self.root, "rev-parse", "HEAD")
        self.write("library.txt", "new")
        self.write("evaluation/changes/program.cpp", "today")
        _git(self.root, "add", "-A")
        _git(self.root, "commit", "--quiet", "-m", "after")
        # what git does not have
        self.write("resources/datasets/MDB/scene.txt", "data")
        self.bazel = tmp_path / "bazel"
        self.bazel.write_text(
            "#!/bin/sh\n"
            f'echo "$*" >>"{self.calls}"\n'
            '[ "$1" = run ] || exit 0\n'
            f'find . -type f -not -name .git | sort | xargs grep . >>"{self.calls}"\n'
            f'cat resources/datasets/MDB/scene.txt >>"{self.calls}" 2>/dev/null\n'
            'exit "${BAZEL_STATUS:-0}"\n',
            encoding="utf-8",
        )
        self.bazel.chmod(0o755)

    def write(self, name: str, text: str) -> None:
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(f"{text}\n", encoding="utf-8")

    def run(self, *args: str, status: int = 0) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            ["bash", str(self.root / "tools/scripts" / SCRIPT.name), *args],
            capture_output=True,
            text=True,
            env={
                "PATH": "/usr/bin:/bin",
                "BAZEL": str(self.bazel),
                "BAZEL_STATUS": str(status),
                "TMPDIR": str(self.tmp),
            },
            check=False,
        )


@pytest.fixture
def checkout(tmp_path: Path) -> Checkout:
    return Checkout(tmp_path)


def test_runs_today_s_program_against_the_old_library(checkout: Checkout) -> None:
    done = checkout.run(checkout.old, "//a:b", "--", "--photos", "/p")

    assert done.returncode == 0, done.stderr
    seen = checkout.calls.read_text(encoding="utf-8")
    assert "run -c opt //a:b -- --photos /p\n" in seen
    assert "./library.txt:old\n" in seen
    assert "./evaluation/changes/program.cpp:today\n" in seen
    assert "data\n" in seen
    assert list(checkout.tmp.iterdir()) == []
    assert "clean --expunge" in seen


def test_copies_a_file_to_another_place(checkout: Checkout) -> None:
    checkout.write("evaluation/changes/old/x.BUILD", "uncommitted")

    done = checkout.run(
        "--overlay",
        "evaluation/changes/old/x.BUILD:pkg/BUILD.bazel",
        checkout.old,
        "//a:b",
    )

    assert done.returncode == 0, done.stderr
    seen = checkout.calls.read_text(encoding="utf-8")
    assert "./pkg/BUILD.bazel:uncommitted\n" in seen
    assert "program.cpp" not in seen


def test_passes_on_a_failure_and_still_cleans_up(checkout: Checkout) -> None:
    done = checkout.run(checkout.old, "//a:b", status=3)

    assert done.returncode == 3
    assert list(checkout.tmp.iterdir()) == []


def test_keeps_the_worktree_for_a_second_run(checkout: Checkout) -> None:
    for _ in range(2):
        done = checkout.run("--keep", checkout.old, "//a:b")
        assert done.returncode == 0, done.stderr

    (worktree,) = checkout.tmp.iterdir()
    assert (worktree / "library.txt").read_text(encoding="utf-8") == "old\n"


def test_a_second_run_starts_from_the_commit(checkout: Checkout) -> None:
    first = checkout.run(
        "--keep", "--overlay", "evaluation/changes/program.cpp:library.txt",
        checkout.old, "//a:b",
    )  # fmt: skip
    assert first.returncode == 0, first.stderr
    checkout.calls.write_text("", encoding="utf-8")

    done = checkout.run("--keep", "--no-overlay", checkout.old, "//a:b")

    assert done.returncode == 0, done.stderr
    seen = checkout.calls.read_text(encoding="utf-8")
    assert "./library.txt:old\n" in seen
    assert "program.cpp" not in seen


@pytest.mark.parametrize(
    "destination",
    ["resources/datasets/MDB/scene.txt", "resources/datasets/MDB/", "./."],
)
def test_never_removes_the_datasets_it_links(
    checkout: Checkout, destination: str
) -> None:
    assert checkout.run("--keep", checkout.old, "//a:b").returncode == 0

    checkout.run(
        "--keep", "--overlay", f"library.txt:{destination}", checkout.old, "//a:b"
    )

    scene = checkout.root / "resources/datasets/MDB/scene.txt"
    assert scene.read_text(encoding="utf-8") == "data\n"


def test_refuses_an_overlay_through_a_link_of_the_commit(checkout: Checkout) -> None:
    outside = checkout.tmp.parent / "outside"
    outside.mkdir()
    (outside / "file").write_text("mine", encoding="utf-8")
    (checkout.root / "link").symlink_to(outside)
    _git(checkout.root, "add", "link")
    _git(checkout.root, "commit", "--quiet", "-m", "a link")

    done = checkout.run("--overlay", "library.txt:link/file", "HEAD", "//a:b")

    assert done.returncode != 0
    assert (outside / "file").read_text(encoding="utf-8") == "mine"


@pytest.mark.parametrize(
    "overlay", ["/etc", "../checkout", "library.txt:../x", "library.txt:", "gone"]
)
def test_refuses_an_overlay_outside_the_repository(
    checkout: Checkout, overlay: str
) -> None:
    done = checkout.run("--overlay", overlay, checkout.old, "//a:b")

    assert done.returncode != 0
    assert checkout.calls.read_text(encoding="utf-8") == ""


def test_refuses_an_unknown_commit(checkout: Checkout) -> None:
    done = checkout.run("0" * 40, "//a:b")

    assert done.returncode != 0
    assert list(checkout.tmp.iterdir()) == []
