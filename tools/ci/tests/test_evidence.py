"""Verifying records each make target that passed, with the index's tree.

Every test runs the tool in a temporary Git repository, with the make runner
replaced by a fake that passes or fails per target and the gate's steps
replaced by a fixed list of leaves.
"""

from __future__ import annotations

import fcntl
import json
import os
import subprocess
import tempfile
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest

from tools.ci import evidence, proof, targets

Runner = Callable[[str], bool]
Checker = Callable[[str], str | None]

ROOT = Path(__file__).resolve().parents[3]

# The leaves a repository with Python, shell and C++ lists, as `make -s ci-steps`
# would print them; `agents-check` is its own step and also a test leaf.
FAKE_STEPS = {
    "agents": ("agents-check",),
    "lint": ("lint-py", "lint-shell"),
    "format": ("format-check-py",),
    "typecheck": ("typecheck-py", "typecheck-cpp"),
    "test": ("test-py", "agents-check", "test-cpp"),
    "build": ("build-cpp",),
}
FAKE_LEAVES = (
    "agents-check",
    "lint-py",
    "lint-shell",
    "format-check-py",
    "typecheck-py",
    "typecheck-cpp",
    "test-py",
    "test-cpp",
    "build-cpp",
)


def fake_steps() -> dict[str, tuple[str, ...]]:
    return dict(FAKE_STEPS)


class FakeMake:
    """Stands in for `make <target>`: records the calls, fails the named targets."""

    def __init__(self, failing: tuple[str, ...] = (), on_run: Runner | None = None):
        self.failing = failing
        self.calls: list[str] = []
        self.on_run = on_run

    def __call__(self, target: str) -> bool:
        self.calls.append(target)
        if self.on_run is not None:
            self.on_run(target)
        return target not in self.failing


class FakeCheck:
    """Stands in for the availability check: names the reason per target."""

    def __init__(self, unavailable: dict[str, str] | None = None):
        self.unavailable = unavailable or {}
        self.calls: list[str] = []

    def __call__(self, target: str) -> str | None:
        self.calls.append(target)
        return self.unavailable.get(target)


def git(root: Path, *args: str) -> str:
    done = subprocess.run(
        ["git", "-c", "commit.gpgsign=false", *args],
        cwd=root,
        check=True,
        capture_output=True,
        text=True,
    )
    return done.stdout.strip()


@pytest.fixture
def repo(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """A repository with one commit and a staged change to `a.txt`."""
    # A hook that runs the tests exports GIT_DIR and GIT_INDEX_FILE.
    for name in [name for name in os.environ if name.startswith("GIT_")]:
        monkeypatch.delenv(name)
    # The developer's own Git configuration (signing, a global hooks path) must
    # not reach the commits these tests make.
    monkeypatch.setenv("GIT_CONFIG_GLOBAL", os.devnull)
    monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")
    root = tmp_path / "repo"
    root.mkdir()
    git(root, "init", "--quiet")
    git(root, "config", "user.name", "Test")
    git(root, "config", "user.email", "test@example.org")
    git(root, "config", "commit.gpgsign", "false")
    (root / "a.txt").write_text("one\n", encoding="utf-8")
    (root / ".gitignore").write_text("ignored.log\n", encoding="utf-8")
    git(root, "add", ".")
    git(root, "commit", "--quiet", "-m", "Start")
    (root / "a.txt").write_text("two\n", encoding="utf-8")
    git(root, "add", "a.txt")
    monkeypatch.chdir(root)
    return root


def record_file(root: Path) -> Path:
    return root / git(root, "rev-parse", "--git-path", "ci-verified")


def lock_file(root: Path) -> Path:
    return root / git(root, "rev-parse", "--git-path", "ci-verified.lock")


def verify(*targets: str, make: FakeMake, check: Checker | None = None) -> int:
    # Every target is available unless a test says otherwise.
    return evidence.main(
        ["verify", *targets],
        runner=make,
        checker=check or FakeCheck(),
        steps=fake_steps,
    )


def test_records_each_passed_target_with_its_tree(repo: Path) -> None:
    make = FakeMake()

    assert verify("lint-py", "test-py", make=make) == 0

    assert make.calls == ["lint-py", "test-py"]
    record = record_file(repo)
    assert record.is_relative_to(repo / ".git")
    assert json.loads(record.read_text(encoding="utf-8")) == {
        "tree": git(repo, "write-tree"),
        "targets": ["lint-py", "test-py"],
    }
    # The record is not in the tree: the run left the staged change as it was.
    assert git(repo, "status", "--porcelain") == "M  a.txt"


@pytest.mark.parametrize(
    ("change", "named"),
    [
        (lambda root: (root / "a.txt").write_text("three\n"), "a.txt"),
        (lambda root: (root / "a.txt").unlink(), "a.txt"),
        (lambda root: (root / "new file.txt").write_text("x\n"), "new file.txt"),
    ],
    ids=["unstaged change", "unstaged deletion", "untracked file"],
)
def test_refuses_a_dirty_tree(
    repo: Path,
    capsys: pytest.CaptureFixture[str],
    change: Callable[[Path], object],
    named: str,
) -> None:
    record = record_file(repo)
    record.write_text('{"old": true}\n', encoding="utf-8")
    change(repo)
    make = FakeMake()

    assert verify("lint-py", make=make) == 2

    assert make.calls == []
    assert named in capsys.readouterr().err
    assert record.read_text(encoding="utf-8") == '{"old": true}\n'


def test_a_failing_target_is_left_out(repo: Path) -> None:
    make = FakeMake(failing=("test-py",))

    assert verify("lint-py", "test-py", "build-cpp", make=make) == 1

    # The run goes on after the failure, so the later target is still proved.
    assert make.calls == ["lint-py", "test-py", "build-cpp"]
    assert json.loads(record_file(repo).read_text(encoding="utf-8")) == {
        "tree": git(repo, "write-tree"),
        "targets": ["lint-py", "build-cpp"],
    }


def test_a_run_where_everything_failed_removes_the_old_record(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    record = record_file(repo)
    record.write_text('{"old": true}\n', encoding="utf-8")

    assert verify("lint-py", make=FakeMake(failing=("lint-py",))) == 1

    # A target that failed now must not stay proved by a run that passed it before.
    assert not record.exists()
    assert "nothing passed, so no record exists" in capsys.readouterr().out


def test_a_run_replaces_the_old_record(repo: Path) -> None:
    record = record_file(repo)
    record.write_text('{"old": true}\n', encoding="utf-8")

    assert verify("lint-py", make=FakeMake()) == 0

    assert json.loads(record.read_text(encoding="utf-8"))["targets"] == ["lint-py"]


def test_a_rerun_on_the_same_tree_adds_to_the_record(repo: Path) -> None:
    assert verify("lint-py", "test-py", make=FakeMake(failing=("test-py",))) == 1
    assert json.loads(record_file(repo).read_text(encoding="utf-8"))["targets"] == [
        "lint-py"
    ]

    assert verify("test-py", make=FakeMake()) == 0

    assert json.loads(record_file(repo).read_text(encoding="utf-8")) == {
        "tree": git(repo, "write-tree"),
        "targets": ["lint-py", "test-py"],
    }


def test_a_failed_rerun_takes_the_target_out(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert verify("lint-py", "test-py", make=FakeMake()) == 0
    capsys.readouterr()

    assert verify("test-py", make=FakeMake(failing=("test-py",))) == 1

    # Only the target that ran changes; the one it left alone stays proved.
    assert json.loads(record_file(repo).read_text(encoding="utf-8")) == {
        "tree": git(repo, "write-tree"),
        "targets": ["lint-py"],
    }
    # Nothing passed this time, but the record still exists and keeps lint-py.
    out = capsys.readouterr().out
    assert "no record exists" not in out
    assert "nothing passed; the record keeps lint-py" in out


def test_a_run_on_another_tree_starts_a_new_record(repo: Path) -> None:
    assert verify("lint-py", make=FakeMake()) == 0
    (repo / "a.txt").write_text("three\n", encoding="utf-8")
    git(repo, "add", "a.txt")

    assert verify("test-py", make=FakeMake()) == 0

    assert json.loads(record_file(repo).read_text(encoding="utf-8")) == {
        "tree": git(repo, "write-tree"),
        "targets": ["test-py"],
    }


def test_an_interrupted_rerun_leaves_no_pass_for_the_target_it_reran(
    repo: Path,
) -> None:
    assert verify("lint-py", "test-py", make=FakeMake()) == 0
    record = record_file(repo)
    seen: list[list[str]] = []

    def interrupt(target: str) -> bool:
        seen.append(json.loads(record.read_text(encoding="utf-8"))["targets"])
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        verify("test-py", make=FakeMake(on_run=interrupt))

    # While test-py ran again, the record no longer named it.
    assert seen == [["lint-py"]]
    assert json.loads(record.read_text(encoding="utf-8"))["targets"] == ["lint-py"]


def test_a_tree_changed_by_a_rerun_removes_the_record(repo: Path) -> None:
    assert verify("lint-py", make=FakeMake()) == 0

    def touch(target: str) -> bool:
        (repo / "a.txt").write_text("changed by a target\n", encoding="utf-8")
        return True

    assert verify("test-py", make=FakeMake(on_run=touch)) == 2

    assert not record_file(repo).exists()


def test_an_unavailable_target_leaves_its_earlier_pass_alone(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert verify("lint-py", "test-py", make=FakeMake()) == 0
    capsys.readouterr()

    check = FakeCheck({"test-py": "no pytest"})
    assert verify("test-py", "build-cpp", make=FakeMake(), check=check) == 0

    assert json.loads(record_file(repo).read_text(encoding="utf-8"))["targets"] == [
        "lint-py",
        "test-py",
        "build-cpp",
    ]
    # CI will not run it: the record still proves it, and the output says so.
    out = capsys.readouterr().out
    assert "left to CI: test-py" not in out
    assert "kept from an earlier pass: test-py -- no pytest" in out


def test_a_run_where_nothing_could_run_names_the_passes_it_keeps(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert verify("lint-py", "test-py", make=FakeMake()) == 0
    capsys.readouterr()
    make = FakeMake()
    check = FakeCheck({"test-py": "no pytest", "build-cpp": "no compiler"})

    assert verify("test-py", "build-cpp", make=make, check=check) == 0

    assert make.calls == []
    assert json.loads(record_file(repo).read_text(encoding="utf-8"))["targets"] == [
        "lint-py",
        "test-py",
    ]
    out = capsys.readouterr().out
    assert "kept from an earlier pass: test-py -- no pytest" in out
    assert "left to CI: build-cpp -- no compiler" in out


def test_a_second_run_is_refused_while_one_holds_the_lock(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert verify("lint-py", make=FakeMake()) == 0
    record = record_file(repo)
    before = record.read_bytes()
    lock = lock_file(repo)
    make, check = FakeMake(), FakeCheck()
    capsys.readouterr()

    with lock.open("a") as held:
        fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
        status = verify("lint-py", "test-py", make=make, check=check)

    assert status == 2
    assert make.calls == [] and check.calls == []
    assert record.read_bytes() == before
    err = capsys.readouterr().err
    assert str(lock) in err
    assert "another make ci-verify is running" in err

    # The lock is released with the holder: the next run goes through.
    assert verify("test-py", make=make) == 0
    assert make.calls == ["test-py"]


def test_a_refused_run_releases_the_lock(repo: Path) -> None:
    (repo / "untracked.txt").write_text("x\n", encoding="utf-8")
    assert verify("lint-py", make=FakeMake()) == 2
    (repo / "untracked.txt").unlink()

    assert verify("lint-py", make=FakeMake()) == 0


def test_a_staged_change_and_an_ignored_file_are_not_dirty(repo: Path) -> None:
    (repo / "ignored.log").write_text("noise\n", encoding="utf-8")
    git(repo, "mv", "a.txt", "b.txt")

    assert verify("lint-py", make=FakeMake()) == 0

    assert json.loads(record_file(repo).read_text(encoding="utf-8"))["targets"] == [
        "lint-py"
    ]


@pytest.mark.parametrize("targets", [("lint-py", "lint-py"), ("Lint",), ("lint;ls",)])
def test_a_bad_target_name_is_refused_before_anything_runs(
    repo: Path, targets: tuple[str, ...]
) -> None:
    make = FakeMake()

    assert verify(*targets, make=make) == 2

    assert make.calls == []
    assert not record_file(repo).exists()


def test_verify_refuses_changed_files(
    repo: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setenv("CHANGED_FILES", "changed.json")
    make = FakeMake()
    check = FakeCheck()

    assert verify("lint-py", make=make, check=check) == 2

    assert make.calls == []
    assert check.calls == []
    assert not record_file(repo).exists()
    assert "unset CHANGED_FILES" in capsys.readouterr().err


@pytest.mark.parametrize("value", ["", "  ", "\t\n"])
def test_verify_treats_an_empty_changed_files_as_unset(
    repo: Path, monkeypatch: pytest.MonkeyPatch, value: str
) -> None:
    monkeypatch.setenv("CHANGED_FILES", value)
    make = FakeMake()

    assert verify("lint-py", make=make) == 0

    assert make.calls == ["lint-py"]


def test_a_tree_changed_by_a_target_is_not_recorded(repo: Path) -> None:
    record = record_file(repo)
    record.write_text('{"old": true}\n', encoding="utf-8")

    def touch(target: str) -> bool:
        (repo / "a.txt").write_text("changed by a target\n", encoding="utf-8")
        return True

    assert verify("lint-py", make=FakeMake(on_run=touch)) == 2

    assert not record.exists()


def test_an_index_changed_by_a_target_is_not_recorded(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    record = record_file(repo)
    record.write_text('{"old": true}\n', encoding="utf-8")

    def stage(target: str) -> bool:
        # The worktree stays clean: only the tree a commit would have moves.
        (repo / "a.txt").write_text("staged by a target\n", encoding="utf-8")
        git(repo, "add", "a.txt")
        return True

    assert verify("lint-py", make=FakeMake(on_run=stage)) == 2

    assert "a target changed the tree during the run" in capsys.readouterr().err
    assert not record.exists()


def test_an_unavailable_target_is_left_to_ci(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    make = FakeMake()
    check = FakeCheck({"images-smoke": "no Docker daemon answers in this session"})

    assert verify("lint-py", "images-smoke", "test-py", make=make, check=check) == 0

    assert check.calls == ["lint-py", "images-smoke", "test-py"]
    assert make.calls == ["lint-py", "test-py"]
    assert json.loads(record_file(repo).read_text(encoding="utf-8")) == {
        "tree": git(repo, "write-tree"),
        "targets": ["lint-py", "test-py"],
    }
    out = capsys.readouterr().out
    assert "left to CI: images-smoke -- no Docker daemon answers" in out


def test_an_unavailable_target_does_not_hide_a_failure(repo: Path) -> None:
    check = FakeCheck({"images-smoke": "no Docker daemon answers in this session"})

    assert (
        verify(
            "lint-py",
            "images-smoke",
            make=FakeMake(failing=("lint-py",)),
            check=check,
        )
        == 1
    )


def test_a_run_where_nothing_could_run_leaves_the_record_alone(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    record = record_file(repo)
    record.write_text('{"old": true}\n', encoding="utf-8")
    make = FakeMake()
    check = FakeCheck({"images-smoke": "no Docker daemon answers in this session"})

    assert verify("images-smoke", make=make, check=check) == 0

    # No target ran, so nothing was proved or disproved: the older record stands.
    assert make.calls == []
    assert record.read_text(encoding="utf-8") == '{"old": true}\n'
    out = capsys.readouterr().out
    assert "left to CI: images-smoke" in out
    assert "nothing was run" in out


def test_a_check_that_cannot_answer_refuses_before_anything_runs(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    record = record_file(repo)
    record.write_text('{"old": true}\n', encoding="utf-8")
    make = FakeMake()

    def broken(target: str) -> str | None:
        if target == "test-py":
            raise evidence.EvidenceError("check-available.sh exited 2")
        return None

    assert verify("lint-py", "test-py", make=make, check=broken) == 2

    assert make.calls == []
    assert "check-available.sh exited 2" in capsys.readouterr().err
    assert record.read_text(encoding="utf-8") == '{"old": true}\n'


def test_the_default_check_reads_the_requirements_file(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    requirements = tmp_path / "requirements.txt"
    requirements.write_text("images-smoke no-such-program-xyz\n", encoding="utf-8")
    monkeypatch.setenv("CHECK_REQUIREMENTS", str(requirements))
    check = evidence.script_checker(repo)

    assert check("lint") is None
    reason = check("images-smoke")
    assert reason == (
        "make images-smoke needs no-such-program-xyz: "
        "no-such-program-xyz is not installed in this session"
    )


def test_the_default_check_reads_a_mapped_targets_requirements(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Under `runner = "commands"` the check is asked about the mapped command
    with the target's name, so the target's requirements still decide and the
    mapped line's first word, a shell keyword here, is never taken for its
    program."""
    (repo / ".github").mkdir(exist_ok=True)
    (repo / ".github/ci.toml").write_text(
        '[gate]\nrunner = "commands"\n\n[gate.steps]\n'
        + "".join(f"{step} = []\n" for step in proof.STEP_NAMES),
        encoding="utf-8",
    )
    (repo / ".agents").mkdir(exist_ok=True)
    (repo / ".agents/project.toml").write_text(
        "[commands.make]\n"
        "lint = 'if true; then echo lint; fi'\n"
        "images-smoke = 'if true; then docker images; fi'\n",
        encoding="utf-8",
    )
    requirements = tmp_path / "requirements.txt"
    requirements.write_text("images-smoke no-such-program-xyz\n", encoding="utf-8")
    monkeypatch.setenv("CHECK_REQUIREMENTS", str(requirements))
    check = evidence.script_checker(repo)

    assert check("lint") is None
    assert check("images-smoke") == (
        "images-smoke needs no-such-program-xyz: "
        "no-such-program-xyz is not installed in this session"
    )


def test_the_default_check_refuses_when_the_script_is_missing(
    repo: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The script is found beside the package, at <root>/tools/dev/.
    monkeypatch.setattr(evidence, "__file__", str(tmp_path / "tools/ci/evidence.py"))
    check = evidence.script_checker(repo)

    with pytest.raises(evidence.EvidenceError, match="check-available.sh"):
        check("lint")


def test_the_real_reader_parses_under_an_inherited_directory_flag(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # `make -w` (or MAKEFLAGS=w) announces each directory on stdout, which must
    # not reach the parser.
    monkeypatch.setenv("MAKEFLAGS", "w")

    steps = evidence.make_steps(ROOT)()

    assert tuple(steps) == proof.STEP_NAMES
    assert "lint-py" in steps["lint"]


def test_the_default_targets_are_every_steps_leaves(repo: Path) -> None:
    make = FakeMake()

    assert verify(make=make) == 0

    # In step order, and `agents-check`, a test leaf too, once.
    assert make.calls == list(FAKE_LEAVES)
    assert json.loads(record_file(repo).read_text(encoding="utf-8")) == {
        "tree": git(repo, "write-tree"),
        "targets": list(FAKE_LEAVES),
    }


def test_an_aggregate_is_verified_as_its_leaves(repo: Path) -> None:
    make = FakeMake()
    check = FakeCheck()

    assert verify("test", make=make, check=check) == 0

    assert check.calls == ["test-py", "agents-check", "test-cpp"]
    assert make.calls == ["test-py", "agents-check", "test-cpp"]
    assert json.loads(record_file(repo).read_text(encoding="utf-8"))["targets"] == [
        "test-py",
        "agents-check",
        "test-cpp",
    ]


def test_aggregates_and_leaves_mix_without_repeating_a_leaf(repo: Path) -> None:
    make = FakeMake()

    assert verify("lint-shell", "lint", "images-smoke", make=make) == 0

    assert make.calls == ["lint-shell", "lint-py", "images-smoke"]


def test_a_missing_toolchain_leaves_only_its_leaves_to_ci(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    make = FakeMake()
    check = FakeCheck(
        {
            "test-cpp": "no C++ toolchain",
            "typecheck-cpp": "no C++ toolchain",
            "build-cpp": "no C++ toolchain",
        }
    )

    assert verify(make=make, check=check) == 0

    rest = [
        leaf
        for leaf in FAKE_LEAVES
        if leaf not in ("test-cpp", "typecheck-cpp", "build-cpp")
    ]
    assert make.calls == rest
    assert json.loads(record_file(repo).read_text(encoding="utf-8"))["targets"] == rest
    out = capsys.readouterr().out
    for leaf in ("test-cpp", "typecheck-cpp", "build-cpp"):
        assert f"left to CI: {leaf} -- no C++ toolchain" in out


def test_unreadable_steps_refuse_before_anything_runs(repo: Path) -> None:
    make = FakeMake()

    def broken() -> dict[str, tuple[str, ...]]:
        raise evidence.EvidenceError("make -s ci-steps exited 2")

    code = evidence.main(["verify"], runner=make, checker=FakeCheck(), steps=broken)

    assert code == 2
    assert make.calls == []


def test_check_is_an_aggregate_of_every_step(repo: Path) -> None:
    make = FakeMake()

    assert verify("check", make=make) == 0

    assert make.calls == list(FAKE_LEAVES)


def test_check_mixes_with_a_leaf_without_repeating_it(repo: Path) -> None:
    make = FakeMake()

    assert verify("images-smoke", "check", make=make) == 0

    assert make.calls == ["images-smoke", *FAKE_LEAVES]


def test_an_aggregate_with_no_leaves_verifies_nothing(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    record = record_file(repo)
    record.write_text('{"old": true}\n', encoding="utf-8")
    make = FakeMake()
    check = FakeCheck()
    no_build = {**FAKE_STEPS, "build": ()}

    code = evidence.main(
        ["verify", "build"], runner=make, checker=check, steps=lambda: no_build
    )

    assert code == 0
    assert make.calls == []
    assert check.calls == []
    assert record.read_text(encoding="utf-8") == '{"old": true}\n'
    captured = capsys.readouterr()
    assert "nothing to verify: build has no leaves here" in captured.out
    # The record is not one, so the verdict still ends the output, as unknown.
    lines = captured.out.splitlines()
    assert lines[-2] == "verify: ci:skip cannot be judged:"
    assert lines[-1].startswith("verify:   the record ")
    assert captured.err == ""


# --- the slow jobs a plain verify adds -----------------------------------------

# A job table as `.github/ci.toml` holds one: a web job and a second one, so the
# order and the path rule are both visible.
JOB_TABLE = """\
[jobs.e2e]
paths = ["apps/**", "packages/**"]
targets = ["test-e2e"]

[jobs.images]
paths = ["containers/**"]
targets = ["images-smoke"]
"""


def on_a_branch(repo: Path) -> None:
    """Commit the job table and point `origin/main` at that commit, so what is
    staged or committed after it is the branch's change."""
    (repo / ".github").mkdir()
    (repo / ".github" / "ci.toml").write_text(JOB_TABLE, encoding="utf-8")
    git(repo, "add", ".github/ci.toml")
    git(repo, "commit", "--quiet", "-m", "The job table", "--", ".github/ci.toml")
    git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")


SELF_LISTED = """\
# The slow jobs.
[jobs.images]
paths = ["containers/**", ".github/ci.toml"]
targets = ["images-smoke"]
"""


@pytest.mark.parametrize(
    ("edited", "reached"),
    [
        (SELF_LISTED.replace("# The slow jobs.", "# The slow jobs, by name."), {}),
        (
            SELF_LISTED.replace('".github/ci.toml"]', '".github/ci.toml", "x/**"]'),
            {"images": ("images-smoke",)},
        ),
    ],
)
def test_a_comment_edit_to_the_settings_reaches_no_slow_job(
    repo: Path, edited: str, reached: dict[str, tuple[str, ...]]
) -> None:
    (repo / ".github").mkdir()
    settings = repo / ".github" / "ci.toml"
    settings.write_text(SELF_LISTED, encoding="utf-8")
    git(repo, "add", ".github/ci.toml")
    git(repo, "commit", "--quiet", "-m", "The job table", "--", ".github/ci.toml")
    git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    settings.write_text(edited, encoding="utf-8")
    git(repo, "add", ".github/ci.toml")

    assert evidence.slow_jobs(repo) == (reached, "")
    git(repo, "commit", "--quiet", "-m", "Edit", "--", ".github/ci.toml")
    tree = git(repo, "rev-parse", "HEAD^{tree}")
    assert evidence.slow_jobs(repo, tree) == (reached, "")


def add(repo: Path, path: str) -> None:
    file = repo / path
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text("x\n", encoding="utf-8")
    git(repo, "add", path)


def test_a_web_change_verifies_the_e2e_suite(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    on_a_branch(repo)
    # One web change committed on the branch, the staged `a.txt` beside it.
    add(repo, "apps/web/src/main.ts")
    git(repo, "commit", "--quiet", "-m", "Web", "--", "apps/web/src/main.ts")
    make = FakeMake()

    assert verify(make=make) == 0

    # The gate's leaves first, then the job's targets; the other job is not reached.
    assert make.calls == [*FAKE_LEAVES, "test-e2e"]
    assert json.loads(record_file(repo).read_text(encoding="utf-8")) == {
        "tree": git(repo, "write-tree"),
        "targets": [*FAKE_LEAVES, "test-e2e"],
    }
    captured = capsys.readouterr()
    assert "verify: slow job e2e: test-e2e" in captured.out
    assert captured.err == ""


def test_a_staged_change_reaches_a_job_and_each_job_runs_in_table_order(
    repo: Path,
) -> None:
    on_a_branch(repo)
    # `images` first, so the table's order is not the jobs' names sorted.
    (repo / ".github" / "ci.toml").write_text(
        '[jobs.images]\npaths = ["containers/**"]\ntargets = ["images-smoke"]\n\n'
        '[jobs.e2e]\npaths = ["apps/**", "packages/**"]\ntargets = ["test-e2e"]\n',
        encoding="utf-8",
    )
    git(repo, "add", ".github/ci.toml")
    add(repo, "containers/app.Dockerfile")
    add(repo, "packages/ui/index.ts")
    make = FakeMake()

    assert verify(make=make) == 0

    assert make.calls == [*FAKE_LEAVES, "images-smoke", "test-e2e"]


def test_a_file_moved_out_of_a_jobs_paths_still_reaches_it(repo: Path) -> None:
    add(repo, "apps/web/old.ts")
    git(repo, "commit", "--quiet", "-m", "Old", "--", "apps/web/old.ts")
    on_a_branch(repo)
    (repo / "docs").mkdir()
    git(repo, "mv", "apps/web/old.ts", "docs/old.ts")
    make = FakeMake()

    assert verify(make=make) == 0

    assert make.calls == [*FAKE_LEAVES, "test-e2e"]


def test_a_job_target_the_gate_runs_too_runs_once(repo: Path) -> None:
    on_a_branch(repo)
    (repo / ".github" / "ci.toml").write_text(
        '[jobs.e2e]\npaths = ["apps/**"]\ntargets = ["test-cpp", "test-e2e"]\n',
        encoding="utf-8",
    )
    git(repo, "add", ".github/ci.toml")
    add(repo, "apps/web/src/main.ts")
    make = FakeMake()

    assert verify(make=make) == 0

    assert make.calls == [*FAKE_LEAVES, "test-e2e"]


def test_a_docs_change_verifies_the_gate_alone(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    on_a_branch(repo)
    add(repo, "docs/development/ci.md")
    make = FakeMake()

    assert verify(make=make) == 0

    assert make.calls == list(FAKE_LEAVES)
    captured = capsys.readouterr()
    assert "slow job" not in captured.out
    assert captured.err == ""


def test_a_change_main_made_since_the_merge_base_is_not_the_branchs(
    repo: Path,
) -> None:
    on_a_branch(repo)
    # `origin/main` moves on with a web change the branch does not have.
    git(repo, "checkout", "--quiet", "-b", "upstream")
    add(repo, "apps/web/src/main.ts")
    git(repo, "commit", "--quiet", "-m", "Web", "--", "apps/web/src/main.ts")
    git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    git(repo, "checkout", "--quiet", "-")
    make = FakeMake()

    assert verify(make=make) == 0

    assert make.calls == list(FAKE_LEAVES)


@pytest.mark.parametrize(
    ("base", "said"),
    [
        (None, "origin/main does not resolve"),
        ("unrelated", "HEAD has no merge base with origin/main"),
    ],
    ids=["no origin/main", "no merge base"],
)
def test_no_origin_main_verifies_the_gate_only(
    repo: Path, capsys: pytest.CaptureFixture[str], base: str | None, said: str
) -> None:
    on_a_branch(repo)
    add(repo, "apps/web/src/main.ts")
    if base is None:
        git(repo, "update-ref", "-d", "refs/remotes/origin/main")
    else:
        root = git(repo, "commit-tree", "HEAD^{tree}", "-m", "Another history")
        git(repo, "update-ref", "refs/remotes/origin/main", root)
    make = FakeMake()

    assert verify(make=make) == 0

    assert make.calls == list(FAKE_LEAVES)
    err = capsys.readouterr().err
    assert said in err
    assert "the gate's leaves only" in err
    assert len(err.splitlines()) == 1


def test_named_targets_add_no_slow_job(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    on_a_branch(repo)
    add(repo, "apps/web/src/main.ts")
    make = FakeMake()

    assert verify("lint-py", "test", make=make) == 0

    assert make.calls == ["lint-py", "test-py", "agents-check", "test-cpp"]
    captured = capsys.readouterr()
    assert "slow job" not in captured.out
    assert captured.err == ""


def test_a_repository_with_no_slow_job_says_nothing_of_origin_main(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # The fixture has no `.github/ci.toml` and no `origin/main`.
    make = FakeMake()

    assert verify(make=make) == 0

    assert make.calls == list(FAKE_LEAVES)
    assert capsys.readouterr().err == ""


def test_a_malformed_job_table_refuses_before_anything_runs(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    on_a_branch(repo)
    (repo / ".github" / "ci.toml").write_text(
        '[jobs.e2e]\npaths = ["apps/**"]\ntargets = ["test"]\n', encoding="utf-8"
    )
    git(repo, "add", ".github/ci.toml")
    make = FakeMake()

    assert verify(make=make) == 2

    assert make.calls == []
    assert "gate aggregate" in capsys.readouterr().err


# --- the ci:skip verdict -------------------------------------------------------

CI_ONLY_WORKFLOW_TEXT = """\
name: Deploy
"on":
  pull_request:
    types: [opened, synchronize]
    paths:
      - "containers/**"
      - "tools/dev/**"
  push:
    branches: [main]
"""
CI_ONLY_WORKFLOW = ".github/workflows/deploy.yml"


def with_ci_only(repo: Path, workflows: tuple[str, ...] = (CI_ONLY_WORKFLOW,)) -> None:
    """Commit the job table with a `[ci_only]` table and `deploy.yml`, and point
    `origin/main` at that commit."""
    (repo / ".github" / "workflows").mkdir(parents=True)
    (repo / CI_ONLY_WORKFLOW).write_text(CI_ONLY_WORKFLOW_TEXT, encoding="utf-8")
    listed = ", ".join(f'"{name}"' for name in workflows)
    (repo / ".github" / "ci.toml").write_text(
        f"{JOB_TABLE}\n[ci_only]\nworkflows = [{listed}]\n", encoding="utf-8"
    )
    git(repo, "add", ".github")
    git(repo, "commit", "--quiet", "-m", "The settings", "--", ".github")
    git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")


def verdict_now(repo: Path) -> evidence.Verdict:
    return evidence.judge(
        repo, evidence.leaves([], fake_steps()), git(repo, "write-tree")
    )


def test_verdict_safe_for_a_full_record(repo: Path) -> None:
    with_ci_only(repo)
    add(repo, "apps/web/src/main.ts")
    assert verify(make=FakeMake()) == 0

    got = verdict_now(repo)

    assert got.state == "safe"
    assert got.reasons == ()
    assert got.lines() == ["verify: ci:skip is safe -- only security.yml still runs"]


def test_verdict_names_every_reason(repo: Path) -> None:
    with_ci_only(repo)
    # `origin/main` moves on with a commit the branch does not contain.
    git(repo, "checkout", "--quiet", "-b", "upstream")
    add(repo, "docs/news.md")
    git(repo, "commit", "--quiet", "-m", "News", "--", "docs/news.md")
    git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    git(repo, "checkout", "--quiet", "-")
    add(repo, "containers/dev.Dockerfile")
    check = FakeCheck({"test-cpp": "no bazel"})
    assert verify(make=FakeMake(), check=check) == 0

    got = verdict_now(repo)

    assert got.state == "not-safe"
    assert got.lines() == [
        "verify: ci:skip is not safe:",
        "verify:   test-cpp is not in the record (left to CI, or failed)",
        f"verify:   {CI_ONLY_WORKFLOW} runs only in CI, and containers/dev.Dockerfile reaches it",
        "verify:   the branch does not contain origin/main",
    ]


def test_verdict_without_a_base_cannot_tell(repo: Path) -> None:
    with_ci_only(repo)
    add(repo, "apps/web/src/main.ts")
    assert verify(make=FakeMake()) == 0
    git(repo, "update-ref", "-d", "refs/remotes/origin/main")

    got = verdict_now(repo)

    assert got.state == "unknown"
    assert got.reasons == ("origin/main does not resolve",)
    assert got.lines() == [
        "verify: ci:skip cannot be judged:",
        "verify:   origin/main does not resolve",
    ]


def test_a_record_for_another_tree_is_named(repo: Path) -> None:
    with_ci_only(repo)
    add(repo, "apps/web/src/main.ts")
    assert verify(make=FakeMake()) == 0
    tree = git(repo, "write-tree")
    add(repo, "apps/web/src/other.ts")

    got = verdict_now(repo)

    assert got.state == "not-safe"
    assert got.reasons == (
        f"the record is for {tree}, the tree is {git(repo, 'write-tree')}",
    )


def test_no_record_is_not_safe(repo: Path) -> None:
    with_ci_only(repo)

    got = verdict_now(repo)

    assert got.state == "not-safe"
    assert len(got.reasons) == 1
    assert got.reasons[0].startswith("no record for this worktree")


def test_a_workflow_that_cannot_be_read_is_never_safe(repo: Path) -> None:
    with_ci_only(repo, (CI_ONLY_WORKFLOW, ".github/workflows/gone.yml"))
    add(repo, "docs/news.md")
    assert verify(make=FakeMake()) == 0

    got = verdict_now(repo)

    assert got.state == "unknown"
    assert got.reasons == (
        ".github/workflows/gone.yml: cannot read its pull_request paths: "
        "the file does not exist",
    )


def test_a_workflow_with_a_filter_it_cannot_read_is_never_safe(repo: Path) -> None:
    with_ci_only(repo)
    (repo / CI_ONLY_WORKFLOW).write_text(
        '"on":\n  pull_request:\n    paths-ignore:\n      - "docs/**"\n',
        encoding="utf-8",
    )
    git(repo, "add", CI_ONLY_WORKFLOW)
    git(repo, "commit", "--quiet", "-m", "Ignore", "--", CI_ONLY_WORKFLOW)
    git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    add(repo, "docs/news.md")
    assert verify(make=FakeMake()) == 0

    got = verdict_now(repo)

    assert got.state == "unknown"
    assert "paths-ignore" in got.reasons[0]


def test_a_workflow_without_a_filter_is_reached_by_any_change(repo: Path) -> None:
    with_ci_only(repo)
    (repo / CI_ONLY_WORKFLOW).write_text('"on":\n  pull_request:\n', encoding="utf-8")
    git(repo, "add", CI_ONLY_WORKFLOW)
    git(repo, "commit", "--quiet", "-m", "No filter", "--", CI_ONLY_WORKFLOW)
    git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    add(repo, "docs/news.md")
    assert verify(make=FakeMake()) == 0

    got = verdict_now(repo)

    assert got.state == "not-safe"
    assert got.reasons == (f"{CI_ONLY_WORKFLOW} runs only in CI, and a.txt reaches it",)


def test_a_malformed_settings_file_cannot_be_judged(repo: Path) -> None:
    with_ci_only(repo)
    add(repo, "docs/news.md")
    assert verify(make=FakeMake()) == 0
    (repo / ".github" / "ci.toml").write_text("[ci_only]\nworkflow = []\n")
    git(repo, "add", ".github/ci.toml")

    got = verdict_now(repo)

    assert got.state == "unknown"
    assert "workflow" in got.reasons[0]


def test_a_missing_slow_job_target_is_named(repo: Path) -> None:
    with_ci_only(repo)
    add(repo, "apps/web/src/main.ts")
    assert verify(make=FakeMake(), check=FakeCheck({"test-e2e": "no browser"})) == 0

    got = verdict_now(repo)

    assert got.state == "not-safe"
    assert got.reasons == ("test-e2e is not in the record (left to CI, or failed)",)


def test_unknown_lists_the_definite_reasons_after_the_unknown_ones(
    repo: Path,
) -> None:
    with_ci_only(repo)
    add(repo, "docs/news.md")
    assert verify(make=FakeMake(), check=FakeCheck({"test-cpp": "no bazel"})) == 0
    git(repo, "update-ref", "-d", "refs/remotes/origin/main")

    got = verdict_now(repo)

    assert got.state == "unknown"
    assert got.reasons == (
        "origin/main does not resolve",
        "test-cpp is not in the record (left to CI, or failed)",
    )
    assert got.lines() == [
        "verify: ci:skip cannot be judged:",
        "verify:   origin/main does not resolve",
        "verify:   test-cpp is not in the record (left to CI, or failed)",
    ]


def committed_dockerfile(repo: Path) -> str:
    """Commit `containers/dev.Dockerfile` on the branch; `HEAD`'s tree."""
    with_ci_only(repo)
    add(repo, "containers/dev.Dockerfile")
    git(repo, "commit", "--quiet", "-m", "Image", "--", "containers/dev.Dockerfile")
    return git(repo, "rev-parse", "HEAD^{tree}")


def test_the_changes_are_those_of_the_tree_asked_for(repo: Path) -> None:
    head = committed_dockerfile(repo)
    git(repo, "rm", "--quiet", "containers/dev.Dockerfile")

    assert evidence.branch_changes(repo) == (["a.txt"], "")
    assert evidence.branch_changes(repo, head) == (["containers/dev.Dockerfile"], "")


def test_a_staged_revert_does_not_hide_a_workflow_from_heads_verdict(
    repo: Path,
) -> None:
    head = committed_dockerfile(repo)
    git(repo, "rm", "--quiet", "containers/dev.Dockerfile")

    got = evidence.judge(repo, evidence.leaves([], fake_steps()), head)

    assert got.state == "unknown"
    assert got.reasons == (
        f"the tree is {head} but the index is {git(repo, 'write-tree')}; "
        "commit or unstage the change",
    )


def test_a_dirty_tree_cannot_be_judged(repo: Path) -> None:
    with_ci_only(repo)
    (repo / "a.txt").write_text("three\n", encoding="utf-8")

    got = verdict_now(repo)

    assert got.state == "unknown"
    assert got.reasons == ("the working tree is not clean: a.txt",)


def test_verify_ends_with_the_verdict(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with_ci_only(repo)
    add(repo, "containers/dev.Dockerfile")

    # Every target passes, so the exit code is 0 whatever the verdict says.
    assert verify(make=FakeMake()) == 0

    out = capsys.readouterr().out.splitlines()
    assert out[-2:] == [
        "verify: ci:skip is not safe:",
        f"verify:   {CI_ONLY_WORKFLOW} runs only in CI, and containers/dev.Dockerfile reaches it",
    ]
    assert out[-3].startswith("verify: passed ")


def test_verify_says_when_ci_skip_is_safe(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with_ci_only(repo)
    add(repo, "apps/web/src/main.ts")

    assert verify(make=FakeMake()) == 0

    assert capsys.readouterr().out.splitlines()[-1] == (
        "verify: ci:skip is safe -- only security.yml still runs"
    )


def test_a_failed_run_still_gets_a_verdict_and_exits_1(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with_ci_only(repo)
    add(repo, "docs/news.md")

    assert verify(make=FakeMake(failing=("lint-py",))) == 1

    out = capsys.readouterr().out.splitlines()
    assert out[-2] == "verify: ci:skip is not safe:"
    assert out[-1] == "verify:   lint-py is not in the record (left to CI, or failed)"


def test_verify_with_targets_ends_with_the_verdict(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with_ci_only(repo)
    add(repo, "docs/news.md")

    assert verify("lint-py", make=FakeMake()) == 0

    out = capsys.readouterr().out.splitlines()
    assert out[-1].startswith("verify:   ")
    assert out[-1].endswith("is not in the record (left to CI, or failed)")
    assert "verify: ci:skip is not safe:" in out


def test_verify_without_a_base_ends_with_cannot_tell(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # The fixture has no `origin/main`.
    assert verify(make=FakeMake()) == 0

    assert capsys.readouterr().out.splitlines()[-2:] == [
        "verify: ci:skip cannot be judged:",
        "verify:   origin/main does not resolve",
    ]


def covers(capsys: pytest.CaptureFixture[str]) -> tuple[int, list[str], str]:
    code = evidence.main(["covers"], steps=fake_steps)
    captured = capsys.readouterr()
    return code, captured.out.splitlines(), captured.err


def test_covers_after_record_is_safe(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with_ci_only(repo)
    add(repo, "apps/web/src/main.ts")
    git(repo, "commit", "--quiet", "-m", "Web")
    assert verify(make=FakeMake()) == 0
    # The proof is committed as an empty commit, which keeps HEAD's tree.
    assert evidence.main(["record"]) == 0
    capsys.readouterr()
    before = git(repo, "rev-parse", "HEAD")

    code, out, err = covers(capsys)

    assert code == 0
    assert out == ["covers: ci:skip is safe -- only security.yml still runs"]
    assert err == ""
    # Nothing ran and nothing changed.
    assert git(repo, "rev-parse", "HEAD") == before
    assert git(repo, "status", "--porcelain") == ""


def test_covers_after_a_new_commit_is_not(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with_ci_only(repo)
    add(repo, "apps/web/src/main.ts")
    git(repo, "commit", "--quiet", "-m", "Web")
    assert verify(make=FakeMake()) == 0
    recorded = git(repo, "rev-parse", "HEAD^{tree}")
    add(repo, "docs/news.md")
    git(repo, "commit", "--quiet", "-m", "News")
    capsys.readouterr()

    code, out, _ = covers(capsys)

    assert code == 1
    assert out == [
        "covers: ci:skip is not safe:",
        f"covers:   the record is for {recorded}, "
        f"the tree is {git(repo, 'rev-parse', 'HEAD^{tree}')}",
    ]


def test_covers_without_a_base_exits_2(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with_ci_only(repo)
    add(repo, "apps/web/src/main.ts")
    git(repo, "commit", "--quiet", "-m", "Web")
    assert verify(make=FakeMake()) == 0
    git(repo, "update-ref", "-d", "refs/remotes/origin/main")
    capsys.readouterr()

    code, out, _ = covers(capsys)

    assert code == 2
    assert out == [
        "covers: ci:skip cannot be judged:",
        "covers:   origin/main does not resolve",
    ]


def test_covers_with_malformed_settings_exits_2(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with_ci_only(repo)
    (repo / ".github" / "ci.toml").write_text("[ci_only]\nworkflow = []\n")
    git(repo, "add", ".github/ci.toml")
    git(repo, "commit", "--quiet", "-m", "Break the settings")

    code, out, _ = covers(capsys)

    assert code == 2
    assert out[0] == "covers: ci:skip cannot be judged:"
    assert "workflow" in out[1]


def test_covers_with_unreadable_steps_exits_2(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    def broken() -> dict[str, tuple[str, ...]]:
        raise evidence.EvidenceError("make ci-steps exited 2")

    code = evidence.main(["covers"], steps=broken)

    assert code == 2
    assert "make ci-steps exited 2" in capsys.readouterr().err


# --- the trailer ---------------------------------------------------------------


def trailer(capsys: pytest.CaptureFixture[str]) -> tuple[int, str, str]:
    """Run `trailer`; the exit code, what it wrote to stdout and to stderr."""
    capsys.readouterr()
    code = evidence.main(["trailer"], steps=fake_steps)
    captured = capsys.readouterr()
    return code, captured.out, captured.err


def test_the_trailer_names_the_index_tree(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert verify("lint-py", "test-py", make=FakeMake()) == 0
    capsys.readouterr()
    tree = git(repo, "write-tree")

    code, out, err = trailer(capsys)

    assert (code, err) == (0, "")
    assert out == f"CI-Verified: {tree} lint-py test-py\n"
    # Put on the commit the way the documentation says, it proves that commit.
    git(repo, "commit", "--quiet", "-m", "Change a", "--trailer", out.strip())
    message = git(repo, "log", "-1", "--format=%B")
    assert message.splitlines()[-1] == out.strip()
    found = proof.find_proof(message)
    assert found.malformed == ()
    assert found.for_tree(git(repo, "rev-parse", "HEAD^{tree}")) == proof.Proof(
        tree, ("lint-py", "test-py")
    )


def test_a_staged_change_voids_the_trailer(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert verify("lint-py", make=FakeMake()) == 0
    recorded = git(repo, "write-tree")
    (repo / "a.txt").write_text("staged after the run\n", encoding="utf-8")
    git(repo, "add", "a.txt")
    now = git(repo, "write-tree")

    code, out, err = trailer(capsys)

    assert code == 1
    # A message on stdout would become a bogus trailer in `git commit --trailer`.
    assert out == ""
    assert recorded in err
    assert now in err
    assert "make ci-verify" in err


def test_an_unstaged_change_does_not_void_the_trailer(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert verify("lint-py", make=FakeMake()) == 0
    tree = git(repo, "write-tree")
    # A commit without `-a` records the index, so the working tree is not asked.
    (repo / "a.txt").write_text("not staged\n", encoding="utf-8")
    (repo / "new file.txt").write_text("x\n", encoding="utf-8")

    code, out, _ = trailer(capsys)

    assert (code, out) == (0, f"CI-Verified: {tree} lint-py\n")


def test_no_record_prints_no_trailer(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    tree = git(repo, "write-tree")

    code, out, err = trailer(capsys)

    assert (code, out) == (1, "")
    assert "no record" in err
    assert tree in err
    assert "make ci-verify" in err


@pytest.mark.parametrize(
    "text",
    [
        "not json",
        "[]",
        '{"tree": "abc", "targets": ["lint-py"]}',
        '{"tree": "%s", "targets": []}',
        '{"tree": "%s"}',
        '{"tree": "%s", "targets": "lint-py"}',
        '{"tree": "%s", "targets": ["Lint"]}',
        # json.loads raises a plain ValueError for an integer this long ...
        pytest.param('{"tree": ' + "1" * 5000 + "}", id="long-integer"),
        # ... and a RecursionError for JSON nested this deep.
        pytest.param("[" * 100_000 + "]" * 100_000, id="deeply-nested"),
    ],
)
def test_a_malformed_record_prints_no_trailer(
    repo: Path, capsys: pytest.CaptureFixture[str], text: str
) -> None:
    record = record_file(repo)
    record.write_text(text.replace("%s", git(repo, "write-tree")), encoding="utf-8")

    code, out, err = trailer(capsys)

    assert (code, out) == (2, "")
    assert str(record) in err


# --- the record commit ---------------------------------------------------------


def committed(repo: Path) -> str:
    """Commit the fixture's staged change, so the tree is clean and HEAD's."""
    git(repo, "commit", "--quiet", "-m", "Change a")
    return git(repo, "rev-parse", "HEAD^{tree}")


def publish(repo: Path) -> None:
    """Make HEAD look pushed: a remote-tracking branch contains it."""
    git(repo, "update-ref", "refs/remotes/origin/work", "HEAD")


def record_commit(
    capsys: pytest.CaptureFixture[str], *args: str, published: bool = True
) -> tuple[int, str, str]:
    """Run `record`, on a HEAD that was pushed unless `published` is False; the
    exit code, what it wrote to stdout and to stderr."""
    if published and evidence._resolves(Path.cwd(), "HEAD"):
        publish(Path.cwd())
    capsys.readouterr()
    code = evidence.main(["record", *args], steps=fake_steps)
    captured = capsys.readouterr()
    return code, captured.out, captured.err


def test_a_record_commit_carries_heads_tree(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    tree = committed(repo)
    assert verify("lint-py", "test-py", make=FakeMake()) == 0
    before = git(repo, "rev-parse", "HEAD")

    code, _, err = record_commit(capsys)

    assert (code, err) == (0, "")
    assert git(repo, "rev-parse", "HEAD^") == before
    # Empty: its tree is the previous HEAD's, so the proof is exact for it.
    assert git(repo, "rev-parse", "HEAD^{tree}") == tree
    assert git(repo, "log", "-1", "--format=%s") == "Record the local checks"
    found = proof.find_proof(git(repo, "log", "-1", "--format=%B"))
    assert found.malformed == ()
    assert found.for_tree(tree) == proof.Proof(tree, ("lint-py", "test-py"))
    assert git(repo, "status", "--porcelain") == ""


def test_a_hook_that_drops_the_proof_is_reported(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    committed(repo)
    assert verify("lint-py", make=FakeMake()) == 0
    hook = repo / ".git" / "hooks" / "commit-msg"
    hook.write_text(
        '#!/bin/sh\ngrep -v "^CI-Verified" "$1" > "$1.tmp"\nmv "$1.tmp" "$1"\n',
        encoding="utf-8",
    )
    hook.chmod(0o755)
    before = git(repo, "rev-parse", "HEAD")

    code, out, err = record_commit(capsys)

    # The commit exists, and the command says it does not prove HEAD.
    assert (code, out) == (2, "")
    assert git(repo, "rev-parse", "HEAD") != before
    assert git(repo, "rev-parse", "HEAD") in err
    assert "does not carry the proof" in err


def test_a_hook_that_stages_a_change_is_reported(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    committed(repo)
    assert verify("lint-py", make=FakeMake()) == 0
    hook = repo / ".git" / "hooks" / "pre-commit"
    hook.write_text(
        "#!/bin/sh\necho staged > hooked.txt\ngit add hooked.txt\n", encoding="utf-8"
    )
    hook.chmod(0o755)
    before = git(repo, "rev-parse", "HEAD")

    code, out, err = record_commit(capsys)

    # The commit exists with another tree, and the command says so.
    assert (code, out) == (2, "")
    assert git(repo, "rev-parse", "HEAD") != before
    assert git(repo, "rev-parse", "HEAD") in err
    assert "its tree is" in err


def test_a_hook_that_moves_head_is_reported(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    committed(repo)
    assert verify("lint-py", make=FakeMake()) == 0
    hook = repo / ".git" / "hooks" / "post-commit"
    hook.write_text("#!/bin/sh\ngit reset --quiet --soft HEAD~\n", encoding="utf-8")
    hook.chmod(0o755)

    code, out, err = record_commit(capsys)

    # HEAD no longer sits on the old HEAD, so the new commit is not its child.
    assert (code, out) == (2, "")
    assert "parents" in err


@pytest.mark.parametrize(
    ("head_file", "setup"),
    [("MERGE_HEAD", "merge"), ("CHERRY_PICK_HEAD", "pick"), ("REVERT_HEAD", "revert")],
)
def test_no_record_commit_during_an_unfinished_operation(
    repo: Path, capsys: pytest.CaptureFixture[str], head_file: str, setup: str
) -> None:
    committed(repo)
    if setup == "merge":
        # Already in HEAD, so the index equals HEAD's tree and only MERGE_HEAD
        # says a merge is unfinished.
        own = git(repo, "rev-parse", "--abbrev-ref", "HEAD")
        git(repo, "checkout", "--quiet", "-b", "side", "HEAD~")
        (repo / "a.txt").write_text("two\n", encoding="utf-8")
        git(repo, "commit", "--quiet", "-am", "The same change")
        git(repo, "checkout", "--quiet", own)
        git(repo, "merge", "--quiet", "--no-commit", "--no-ff", "side")
    else:
        own = git(repo, "rev-parse", "--abbrev-ref", "HEAD")
        git(repo, "checkout", "--quiet", "-b", "side")
        (repo / "a.txt").write_text("side\n", encoding="utf-8")
        git(repo, "commit", "--quiet", "-am", "Side")
        git(repo, "checkout", "--quiet", own)
        (repo / "a.txt").write_text("own\n", encoding="utf-8")
        git(repo, "commit", "--quiet", "-am", "Own")
        command = ["cherry-pick", "side"] if setup == "pick" else ["revert", "HEAD~"]
        # It conflicts and stops; resolving to HEAD's content stages nothing.
        subprocess.run(["git", *command], cwd=repo, check=False, capture_output=True)
        git(repo, "checkout", "--quiet", "HEAD", "--", "a.txt")
    assert git(repo, "rev-parse", "-q", "--verify", head_file)
    assert verify("lint-py", make=FakeMake()) == 0
    before = git(repo, "rev-parse", "HEAD")

    code, out, err = record_commit(capsys)

    assert (code, out) == (2, "")
    assert head_file in err
    assert git(repo, "rev-parse", "HEAD") == before


def test_no_record_commit_on_an_unborn_branch(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    git(repo, "checkout", "--quiet", "--orphan", "fresh")
    git(repo, "rm", "--quiet", "-rf", ".")

    code, out, err = record_commit(capsys)

    assert (code, out) == (2, "")
    assert "nothing is committed yet" in err
    assert "git rev-parse" not in err


def test_no_record_commit_for_a_moved_head(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    recorded = committed(repo)
    assert verify("lint-py", make=FakeMake()) == 0
    (repo / "a.txt").write_text("moved on\n", encoding="utf-8")
    git(repo, "commit", "--quiet", "-am", "Move on")
    moved = git(repo, "rev-parse", "HEAD^{tree}")
    before = git(repo, "rev-parse", "HEAD")

    code, out, err = record_commit(capsys)

    assert (code, out) == (1, "")
    assert recorded in err
    assert moved in err
    assert git(repo, "rev-parse", "HEAD") == before


def test_no_record_commit_for_a_staged_change(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    committed(repo)
    assert verify("lint-py", make=FakeMake()) == 0
    (repo / "a.txt").write_text("staged after the run\n", encoding="utf-8")
    git(repo, "add", "a.txt")
    before = git(repo, "rev-parse", "HEAD")

    code, out, err = record_commit(capsys)

    assert (code, out) == (2, "")
    assert "staged" in err
    assert git(repo, "rev-parse", "HEAD") == before


@pytest.mark.parametrize(
    ("change", "named"),
    [
        (lambda root: (root / "a.txt").write_text("three\n"), "a.txt"),
        (lambda root: (root / "new file.txt").write_text("x\n"), "new file.txt"),
    ],
    ids=["unstaged change", "untracked file"],
)
def test_no_record_commit_for_a_dirty_tree(
    repo: Path,
    capsys: pytest.CaptureFixture[str],
    change: Callable[[Path], object],
    named: str,
) -> None:
    committed(repo)
    assert verify("lint-py", make=FakeMake()) == 0
    change(repo)
    before = git(repo, "rev-parse", "HEAD")

    code, out, err = record_commit(capsys)

    assert (code, out) == (2, "")
    assert named in err
    assert git(repo, "rev-parse", "HEAD") == before


def test_no_record_commit_without_a_record(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    tree = committed(repo)
    before = git(repo, "rev-parse", "HEAD")

    code, out, err = record_commit(capsys)

    assert (code, out) == (1, "")
    assert "no record" in err
    assert tree in err
    assert "make ci-verify" in err
    assert git(repo, "rev-parse", "HEAD") == before


def test_the_nothing_to_verify_message_agrees_with_the_names(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    empty = {**FAKE_STEPS, "lint": (), "build": ()}

    code = evidence.main(
        ["verify", "lint", "build"],
        runner=FakeMake(),
        checker=FakeCheck(),
        steps=lambda: empty,
    )

    assert code == 0
    assert "nothing to verify: lint, build have no leaves here" in (
        capsys.readouterr().out
    )


def make_dry_run(
    *arguments: str, environment: dict[str, str] | None = None
) -> list[str]:
    """The commands a target runs, without running the tool: `make -n`'s
    lines, or, in a repository without a Makefile, the mapped command run
    with a `uv` that prints its own command line instead."""
    # Scrubbed of what a make that runs pytest exports, so the test holds there.
    scrubbed = {
        name: value
        for name, value in os.environ.items()
        if name not in {"MAKEFLAGS", "MFLAGS", "MAKELEVEL", "TARGETS"}
    }
    env = {**scrubbed, **(environment or {})}
    if not (ROOT / "Makefile").exists():
        target = next(word for word in arguments if "=" not in word)
        variables = dict(word.split("=", 1) for word in arguments if "=" in word)
        with tempfile.TemporaryDirectory() as stubs:
            uv = Path(stubs) / "uv"
            uv.write_text('#!/bin/sh\necho "uv $*"\n', encoding="utf-8")
            uv.chmod(0o755)
            done = subprocess.run(
                targets.command(ROOT, target, variables),
                cwd=ROOT,
                env={**env, "PATH": f"{stubs}{os.pathsep}{env.get('PATH', '')}"},
                check=True,
                capture_output=True,
                text=True,
            )
        return [line.rstrip() for line in done.stdout.splitlines()]
    done = subprocess.run(
        ["make", "-n", "--no-print-directory", "UV=uv", *arguments],
        cwd=ROOT,
        env=env,
        check=True,
        capture_output=True,
        text=True,
    )
    return done.stdout.splitlines()


def test_the_make_targets_run_the_tool() -> None:
    assert make_dry_run("ci-verify") == ["uv run python -m tools.ci.evidence verify"]
    assert make_dry_run("ci-verify", "TARGETS=lint-py") == [
        "uv run python -m tools.ci.evidence verify lint-py"
    ]
    assert make_dry_run("ci-verify", "TARGETS=lint-py test-py") == [
        "uv run python -m tools.ci.evidence verify lint-py test-py"
    ]
    assert make_dry_run("ci-record") == ["uv run python -m tools.ci.evidence record"]
    assert make_dry_run("ci-record", "AMEND=1") == [
        "uv run python -m tools.ci.evidence record --amend"
    ]
    assert make_dry_run("ci-covers") == ["uv run python -m tools.ci.evidence covers"]


def test_an_environment_targets_does_not_choose_the_targets() -> None:
    # CI sets TARGETS on its gate steps; only the command line chooses here.
    environment = {"TARGETS": "lint-py"}
    assert make_dry_run("ci-verify", environment=environment) == [
        "uv run python -m tools.ci.evidence verify"
    ]
    assert make_dry_run("ci-verify", "TARGETS=test-py", environment=environment) == [
        "uv run python -m tools.ci.evidence verify test-py"
    ]


def test_the_default_runner_makes_a_skipped_openspec_contract_a_failure(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    seen: list[tuple[list[str], dict[str, str]]] = []

    def fake_run(
        command: list[str], **kwargs: object
    ) -> subprocess.CompletedProcess[bytes]:
        env = kwargs["env"]
        assert isinstance(env, dict)
        seen.append((command, env))
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setenv("LINEEXTRACTION_KEEP", "inherited")
    monkeypatch.delenv("LINEEXTRACTION_REQUIRE_OPENSPEC", raising=False)
    monkeypatch.setattr(subprocess, "run", fake_run)
    assert evidence.make_runner(tmp_path)("test-py") is True
    [(command, env)] = seen
    assert command == ["make", "test-py"]
    assert env["LINEEXTRACTION_REQUIRE_OPENSPEC"] == "1"
    assert env["LINEEXTRACTION_KEEP"] == "inherited"


def _narrowing_repo(repo: Path, settings: str) -> None:
    """A `.github/ci.toml` on `origin/main`, then a staged C++ change."""
    (repo / ".github").mkdir(exist_ok=True)
    (repo / ".github" / "ci.toml").write_text(settings, encoding="utf-8")
    git(repo, "add", ".github/ci.toml")
    git(repo, "commit", "-q", "-m", "Add the settings")
    git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    (repo / "native").mkdir(exist_ok=True)
    (repo / "native" / "a.cpp").write_text("int a;\n", encoding="utf-8")
    git(repo, "add", "native/a.cpp")


def _runs(
    repo: Path, monkeypatch: pytest.MonkeyPatch, target: str
) -> tuple[list[str], str | None]:
    seen: list[tuple[list[str], str | None]] = []
    real_run = subprocess.run

    def fake_run(command: list[str], **kwargs: Any) -> Any:
        if command[0] != "make":
            return real_run(command, **kwargs)
        env = kwargs["env"]
        assert isinstance(env, dict)
        listing = env.get("CHANGED_FILES")
        text = None if listing is None else Path(listing).read_text(encoding="utf-8")
        seen.append((command, text))
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(subprocess, "run", fake_run)
    assert evidence.make_runner(repo)(target) is True
    [(command, text)] = seen
    return command, text


@pytest.mark.parametrize("target", evidence.NARROWED)
def test_the_runner_narrows_each_narrowed_target_to_the_branchs_changes(
    repo: Path, monkeypatch: pytest.MonkeyPatch, target: str
) -> None:
    _narrowing_repo(repo, "[narrow]\nwiden = []\n")
    monkeypatch.setenv("CHANGED_FILES", "inherited.json")
    assert _runs(repo, monkeypatch, target) == (["make", target], '["native/a.cpp"]')


def test_the_runner_keeps_every_other_target_whole(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    _narrowing_repo(repo, "[narrow]\nwiden = []\n")
    # Whatever the caller set.
    monkeypatch.setenv("CHANGED_FILES", "inherited.json")
    for target in ("lint-actions", "lint-web", "doc-check-cpp", "typecheck-py"):
        assert _runs(repo, monkeypatch, target) == (["make", target], None)


SCOPE_STEPS: dict[str, tuple[str, ...]] = {
    "agents": ("agents-check",),
    "lint": ("lint-py", "lint-spell", "lint-web"),
    "format": ("format-py", "format-web"),
    "typecheck": ("typecheck-py", "typecheck-web"),
    "test": ("test-py", "test-web", "adr-check"),
    "build": ("build-web",),
}

SCOPE_FILE = """[always]
lint = ["lint-spell"]
test = ["adr-check"]
[widen]
paths = ["Makefile"]
[areas.python]
description = "python"
paths = ["python/**"]
lint = ["lint-py"]
format = ["format-py"]
typecheck = ["typecheck-py"]
test = ["test-py"]
[areas.web]
description = "web"
paths = ["apps/**"]
lint = ["lint"]
test = ["test-web"]
build = ["build-web"]
[areas.docs]
description = "docs"
paths = ["docs/**"]
"""


def _scoped_repo(repo: Path, *changed: str) -> None:
    """A scope file on `origin/main`, then each path in `changed` staged."""
    (repo / ".github").mkdir(exist_ok=True)
    (repo / ".github" / "ci-scopes.toml").write_text(SCOPE_FILE, encoding="utf-8")
    git(repo, "add", ".github/ci-scopes.toml")
    git(repo, "commit", "-q", "-m", "Add the scopes")
    git(repo, "update-ref", "refs/remotes/origin/main", "HEAD")
    for name in changed:
        path = repo / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("x\n", encoding="utf-8")
        git(repo, "add", name)


def test_scoped_keeps_the_full_gate_without_a_scope_file(repo: Path) -> None:
    scope = evidence.scoped(repo, SCOPE_STEPS)
    assert scope.leaves == tuple(evidence.leaves([], SCOPE_STEPS))
    assert scope.areas == ()


def test_scoped_runs_only_the_always_leaves_and_the_touched_areas(repo: Path) -> None:
    _scoped_repo(repo, "docs/a.md")
    scope = evidence.scoped(repo, SCOPE_STEPS)
    assert scope.areas == ("docs",)
    assert scope.labels == ("ci:docs",)
    assert scope.leaves == ("agents-check", "lint-spell", "adr-check")
    assert "ci:docs" in scope.note


def test_scoped_expands_an_areas_aggregate(repo: Path) -> None:
    _scoped_repo(repo, "apps/a.ts", "python/a.py")
    scope = evidence.scoped(repo, SCOPE_STEPS)
    assert scope.areas == ("python", "web")
    assert set(scope.leaves) == {
        "agents-check",
        "lint-spell",
        "lint-py",
        "lint-web",
        "format-py",
        "typecheck-py",
        "adr-check",
        "test-py",
        "test-web",
        "build-web",
    }


@pytest.mark.parametrize("path", ["Makefile", "elsewhere/a.txt"])
def test_scoped_keeps_the_full_gate_for_a_widening_or_unowned_change(
    repo: Path, path: str
) -> None:
    _scoped_repo(repo, "docs/a.md", path)
    scope = evidence.scoped(repo, SCOPE_STEPS)
    assert scope.leaves == tuple(evidence.leaves([], SCOPE_STEPS))
    assert scope.areas == ()
    assert path in scope.note


def test_scoped_keeps_the_full_gate_without_a_base(repo: Path) -> None:
    _scoped_repo(repo, "docs/a.md")
    git(repo, "update-ref", "-d", "refs/remotes/origin/main")
    scope = evidence.scoped(repo, SCOPE_STEPS)
    assert scope.leaves == tuple(evidence.leaves([], SCOPE_STEPS))
    assert "full gate" in scope.note


def test_the_runner_keeps_typecheck_cpp_whole_where_the_plan_would(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # A path under `widen`, as CI would widen it.
    _narrowing_repo(repo, '[narrow]\nwiden = ["native/**"]\n')
    assert _runs(repo, monkeypatch, "typecheck-cpp")[1] is None


def test_the_runner_keeps_typecheck_cpp_whole_without_a_base(
    repo: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    _narrowing_repo(repo, "[narrow]\nwiden = []\n")
    git(repo, "update-ref", "-d", "refs/remotes/origin/main")
    assert _runs(repo, monkeypatch, "typecheck-cpp")[1] is None


def test_a_repository_without_a_makefile_proves_its_mapped_commands(
    tmp_path: Path,
) -> None:
    """With `[gate] runner = "commands"`, the steps come from ci.toml and a
    target runs as the command .agents/project.toml maps it to."""
    (tmp_path / ".github").mkdir()
    (tmp_path / ".github/ci.toml").write_text(
        '[gate]\nrunner = "commands"\n[gate.steps]\nagents = []\nlint = []\n'
        'format = []\ntypecheck = []\ntest = ["test-cpp"]\nbuild = []\n',
        encoding="utf-8",
    )
    (tmp_path / ".agents").mkdir()
    (tmp_path / ".agents/project.toml").write_text(
        '[commands.make]\ntest-cpp = "touch ran"\n', encoding="utf-8"
    )
    assert evidence.make_steps(tmp_path)()["test"] == ("test-cpp",)
    assert evidence._make(tmp_path, "test-cpp", {"PATH": os.environ["PATH"]})
    assert (tmp_path / "ran").exists()


def test_a_mapped_command_gets_the_changed_files_as_its_placeholder(
    tmp_path: Path,
) -> None:
    """A narrowed target's mapping that names `{CHANGED_FILES:}` gets the
    listing locally too, not an empty value, so a proof narrows as CI does."""
    (tmp_path / ".github").mkdir()
    (tmp_path / ".github/ci.toml").write_text(
        '[gate]\nrunner = "commands"\n[gate.steps]\nagents = []\n'
        'lint = ["lint-py"]\nformat = []\ntypecheck = []\ntest = []\nbuild = []\n',
        encoding="utf-8",
    )
    (tmp_path / ".agents").mkdir()
    (tmp_path / ".agents/project.toml").write_text(
        '[commands.make]\nlint-py = "printf %s {CHANGED_FILES:} > seen"\n',
        encoding="utf-8",
    )
    env = {"PATH": os.environ["PATH"], "CHANGED_FILES": "changed.json"}
    assert evidence._make(tmp_path, "lint-py", env)
    assert (tmp_path / "seen").read_text(encoding="utf-8") == "changed.json"


def test_an_unpushed_head_carries_the_proof_itself(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    tree = committed(repo)
    assert verify("lint-py", make=FakeMake()) == 0
    before = git(repo, "rev-parse", "HEAD")
    parent = git(repo, "rev-parse", "HEAD^")

    code, out, err = record_commit(capsys, published=False)

    # No commit of its own: a rebase that drops empty commits keeps this one.
    assert (code, err) == (0, "")
    assert out == f"record: amended {before} as {git(repo, 'rev-parse', 'HEAD')}\n"
    assert git(repo, "rev-parse", "HEAD^") == parent
    assert git(repo, "rev-parse", "HEAD^{tree}") == tree
    assert git(repo, "log", "-1", "--format=%s") == "Change a"
    found = proof.find_proof(git(repo, "log", "-1", "--format=%B"))
    assert found.for_tree(tree) == proof.Proof(tree, ("lint-py",))


def test_amend_writes_the_proof_onto_a_pushed_head(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    tree = committed(repo)
    assert verify("lint-py", make=FakeMake()) == 0
    parent = git(repo, "rev-parse", "HEAD^")

    code, out, err = record_commit(capsys, "--amend")

    assert (code, err) == (0, "")
    assert out.startswith("record: amended ")
    assert git(repo, "rev-parse", "HEAD^") == parent
    assert git(repo, "log", "-1", "--format=%s") == "Change a"
    assert proof.find_proof(git(repo, "log", "-1", "--format=%B")).for_tree(tree)


def test_an_amend_replaces_an_older_proof_on_head(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    old = "0" * 40
    git(
        repo,
        "commit",
        "--quiet",
        "-m",
        "Change a",
        "--trailer",
        f"CI-Verified: {old} lint-py",
    )
    tree = git(repo, "rev-parse", "HEAD^{tree}")
    assert verify("lint-py", make=FakeMake()) == 0

    code, _, err = record_commit(capsys, published=False)

    assert (code, err) == (0, "")
    found = proof.find_proof(git(repo, "log", "-1", "--format=%B"))
    assert [p.tree for p in found.proofs] == [tree]


def test_a_hook_that_drops_the_proof_from_an_amend_is_reported(
    repo: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    committed(repo)
    assert verify("lint-py", make=FakeMake()) == 0
    hook = repo / ".git" / "hooks" / "commit-msg"
    hook.write_text(
        '#!/bin/sh\ngrep -v "^CI-Verified" "$1" > "$1.tmp"\nmv "$1.tmp" "$1"\n',
        encoding="utf-8",
    )
    hook.chmod(0o755)

    code, out, err = record_commit(capsys, published=False)

    assert (code, out) == (2, "")
    assert git(repo, "rev-parse", "HEAD") in err
    assert "does not carry the proof" in err
