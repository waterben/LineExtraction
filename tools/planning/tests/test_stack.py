"""The review budget of a change, and the layers its cuts make."""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest

from tools.planning import stack


def _git(repo: Path, *args: str) -> str:
    done = subprocess.run(
        ["git", "-C", str(repo), *args],
        capture_output=True,
        text=True,
        check=True,
    )
    return done.stdout.strip()


def _repo(tmp_path: Path, name: str = "repo") -> Path:
    """A repository with `main` at one commit and a change branch checked
    out, the change folder in it."""
    repo = tmp_path / name
    repo.mkdir(parents=True)
    _git(repo, "init", "-q", "-b", "main")
    _git(repo, "config", "user.email", "test@example.com")
    _git(repo, "config", "user.name", "Test")
    (repo / "tools").mkdir()
    (repo / "tools/a.py").write_text("x = 1\n", encoding="utf-8")
    _git(repo, "add", "-A")
    _git(repo, "commit", "-qm", "first")
    change = repo / "openspec/changes/c"
    change.mkdir(parents=True)
    (change / ".openspec.yaml").write_text("schema: lean\n", encoding="utf-8")
    _git(repo, "checkout", "-q", "-b", "feature")
    return repo


def _commit(repo: Path, message: str = "work") -> str:
    _git(repo, "add", "-A")
    _git(repo, "commit", "-qm", message)
    return _git(repo, "rev-parse", "HEAD")


def _write(repo: Path, path: str, text: str) -> None:
    target = repo / path
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text, encoding="utf-8")


def test_budget(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    repo = _repo(tmp_path)
    change = repo / "openspec/changes/c"

    # Added plus deleted lines, counted from the merge base with main: 30
    # lines added to a one-line file (the line it already held is context),
    # and a file added and then emptied again, which nets nothing.
    _write(repo, "tools/a.py", "".join(f"x = {n}\n" for n in range(31)))
    _write(repo, "docs/b.md", "".join(f"line {n}\n" for n in range(10)))
    _commit(repo, "add b")
    _write(repo, "docs/b.md", "")
    _commit(repo, "empty b")
    assert stack.budget(change, "main") == (30, "ok", None)

    # The excluded paths count nothing: the change's own folder, a fixture
    # directory, and the default exclusions, the template's lockfiles, in any
    # directory.
    for path in (
        "openspec/changes/c/tasks.md",
        "python/lineextraction/tests/fixtures/x.csv",
        "tools/testdata/y.txt",
        "uv.lock",
        "tools/openspec/package-lock.json",
        "pnpm-lock.yaml",
        "MODULE.bazel.lock",
        "tools/bazel/python/requirements_lock.txt",
    ):
        _write(repo, path, "".join(f"row {n}\n" for n in range(100)))
    _commit(repo, "excluded")
    assert stack.budget(change, "main")[0] == 30

    # Anything else counts until an exclusion names it: a name pattern
    # matches in any directory, a path pattern the whole path.
    _write(repo, "tests/golden/x.result.json", "".join(f"g {n}\n" for n in range(7)))
    _write(repo, "tools/x.lock", "".join(f"l {n}\n" for n in range(5)))
    _commit(repo, "recorded")
    assert stack.budget(change, "main")[0] == 42
    assert stack.budget(change, "main", extra_exclusions=["tests/golden/*"])[0] == 35
    assert stack.budget(change, "main", extra_exclusions=["*.lock"])[0] == 37
    assert not stack.reviewable("tools/x.lock", ["*.lock"])
    assert stack.reviewable("tools/x.lock", ["x.lock/*"])
    assert (
        stack.main(
            ["budget", str(change), "--exclude", "tests/golden/*", "--exclude=*.lock"]
        )
        == 0
    )
    assert capsys.readouterr().out == "30\tok\n"
    for path in ("tests/golden/x.result.json", "tools/x.lock"):
        (repo / path).unlink()
    _commit(repo, "drop recorded")
    assert stack.budget(change, "main")[0] == 30

    # The thresholds: ok below warn, warn from it, cut from the cut value.
    assert stack.budget(change, "main", warn=30, cut=5000)[1] == "warn"
    assert stack.budget(change, "main", warn=20, cut=30)[1] == "cut"

    # The remote-tracking branch is preferred, since a clone's local branch
    # can be stale or absent.
    _git(
        repo, "update-ref", "refs/remotes/origin/main", _git(repo, "rev-parse", "main")
    )
    _git(repo, "branch", "-f", "main", "HEAD")
    assert stack.budget(change, "main")[0] == 30

    # A folder that is not a change, and a base branch that is not there.
    plain = repo / "tools"
    with pytest.raises(stack.StackError):
        stack.budget(plain, "main")
    with pytest.raises(stack.StackError) as error:
        stack.budget(change, "release")
    assert "release" in str(error.value)

    # The command prints the lines and the status, and exits 2 on a refusal.
    assert stack.main(["budget", str(change)]) == 0
    assert capsys.readouterr().out == "30\tok\n"
    assert stack.main(["budget", str(change), "--base-branch=release"]) == 2
    assert "release" in capsys.readouterr().err


def test_budget_base_after_a_cut(tmp_path: Path) -> None:
    """Once a cut is recorded the budget counts from the later of the cut
    and the merge base, so the lines a base-branch merge brought in count
    nothing."""
    repo = _repo(tmp_path)
    change = repo / "openspec/changes/c"

    def record(commit: str) -> None:
        (change / "stack.md").write_text(
            f"# Stack\n\n- L1 {commit[:10]} -- after WP-001 -- 30 reviewable lines\n",
            encoding="utf-8",
        )

    # Twelve lines after the cut are twelve, not the whole branch.
    _write(repo, "tools/a.py", "".join(f"x = {n}\n" for n in range(31)))
    cut = _commit(repo, "layer one")
    record(cut)
    _write(repo, "tools/c.py", "".join(f"y = {n}\n" for n in range(12)))
    _commit(repo, "after the cut")
    assert stack.budget(change, "main")[0] == 12

    # main gains 900 lines and is merged in: still twelve.
    _git(repo, "checkout", "-q", "main")
    _write(repo, "tools/big.py", "".join(f"z = {n}\n" for n in range(900)))
    _commit(repo, "main moves")
    _git(repo, "checkout", "-q", "feature")
    _git(repo, "merge", "-q", "--no-edit", "main")
    assert stack.budget(change, "main")[0] == 12

    # The layer at the cut reaches main, main gains other lines and is
    # merged in again: the base is the merge base, and the lines after the
    # cut are still the change's own.
    _git(repo, "checkout", "-q", "main")
    _git(repo, "merge", "-q", "--no-edit", cut)
    _write(repo, "tools/more.py", "".join(f"w = {n}\n" for n in range(40)))
    _commit(repo, "main moves again")
    _git(repo, "checkout", "-q", "feature")
    _git(repo, "merge", "-q", "--no-edit", "main")
    assert stack.budget(change, "main")[0] == 12

    # A cut that is not an ancestor of HEAD, and a malformed cut line.
    _git(repo, "checkout", "-q", "main")
    stray = _git(repo, "rev-parse", "HEAD")
    _write(repo, "tools/stray.py", "s = 1\n")
    stray = _commit(repo, "not on the branch")
    _git(repo, "checkout", "-q", "feature")
    record(stray)
    with pytest.raises(stack.StackError) as error:
        stack.budget(change, "main")
    assert "ancestor" in str(error.value)

    (change / "stack.md").write_text(
        "# Stack\n\n- L1 deadbeef -- after WP-001\n", encoding="utf-8"
    )
    with pytest.raises(stack.StackError) as error:
        stack.budget(change, "main")
    assert "malformed" in str(error.value)

    # A layer out of order.
    (change / "stack.md").write_text(
        f"# Stack\n\n- L2 {cut[:10]} -- after WP-001 -- 30 reviewable lines\n",
        encoding="utf-8",
    )
    with pytest.raises(stack.StackError) as error:
        stack.budget(change, "main")
    assert "out of order" in str(error.value)


def test_default_thresholds(tmp_path: Path) -> None:
    """A caller that passes no threshold gets the documented ones, so the
    defaults cannot drift from what the guides and the spec state."""
    assert (stack.DEFAULT_WARN, stack.DEFAULT_CUT) == (2500, 5000)
    repo = _repo(tmp_path)
    change = repo / "openspec/changes/c"
    _write(repo, "tools/d.py", "".join(f"q = {n}\n" for n in range(2499)))
    _commit(repo, "just below the warning")
    assert stack.budget(change, "main") == (2499, "ok", None)
    _write(repo, "tools/d.py", "".join(f"q = {n}\n" for n in range(2500)))
    _commit(repo, "at the warning")
    assert stack.budget(change, "main")[1] == "warn"


def test_budget_base_when_the_merge_conflicts(tmp_path: Path) -> None:
    """Where merging the last cut with the merge base conflicts, the base is
    the cut and the note says the base branch's lines are counted. The
    conflicted tree `git merge-tree` prints holds neither side, so counting
    from it charges the branch for work it resolved away: measured here, it
    gives 919 of the 947 lines `main` brought in, against the 16 the branch
    actually added."""
    repo = _repo(tmp_path)
    change = repo / "openspec/changes/c"

    # The cut rewrites a file main then rewrites too, so the two trees
    # conflict.
    _write(repo, "tools/a.py", "".join(f"x = {n}\n" for n in range(31)))
    cut = _commit(repo, "layer one")
    (change / "stack.md").write_text(
        f"# Stack\n\n- L1 {cut[:10]} -- after WP-001 -- 30 reviewable lines\n",
        encoding="utf-8",
    )
    _git(repo, "checkout", "-q", "main")
    _write(repo, "tools/a.py", "".join(f"other = {n}\n" for n in range(900)))
    _commit(repo, "main rewrites the same file")

    # main is merged into the branch, the conflict resolved in the branch's
    # favor, and the branch then adds 16 lines of its own.
    _git(repo, "checkout", "-q", "feature")
    subprocess.run(
        ["git", "-C", str(repo), "merge", "--no-edit", "-q", "main"],
        capture_output=True,
        text=True,
    )
    _git(repo, "checkout", "--ours", "tools/a.py")
    _commit(repo, "merge main")
    _write(repo, "tools/c.py", "".join(f"y = {n}\n" for n in range(16)))
    _commit(repo, "after the cut")

    base, note = stack.budget_base(change, "main")
    assert base == cut
    assert note is not None and "conflicted" in note
    assert stack.budget(change, "main") == (16, "ok", note)

    # What the conflicted tree would have charged instead, and what the
    # merge base would: both the branch's work plus most of main's rewrite.
    merged = subprocess.run(
        ["git", "-C", str(repo), "merge-tree", "--write-tree", cut, "main"],
        capture_output=True,
        text=True,
    )
    assert merged.returncode == 1
    assert stack.reviewable_lines(change, merged.stdout.split()[0]) > 900


def test_layers(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """The layers the recorded cuts make: a branch and a base for each, and
    the change branch as the top layer."""
    repo = _repo(tmp_path)
    change = repo / "openspec/changes/c"

    # No cut is one layer, the change branch based on the base branch.
    _write(repo, "tools/a.py", "x = 2\n")
    first = _commit(repo, "one")
    assert stack.layers(change, "feature", "main") == [("L1", "feature", first, "main")]

    # Two cuts make three layers, each based on the one below, and a cut
    # recorded by an abbreviated SHA prints in full.
    _write(repo, "tools/b.py", "y = 1\n")
    second = _commit(repo, "two")
    _write(repo, "tools/c.py", "z = 1\n")
    third = _commit(repo, "three")
    (change / "stack.md").write_text(
        f"# Stack\n\n"
        f"- L1 {first[:8]} -- after WP-001 -- 10 reviewable lines\n"
        f"- L2 {second[:8]} -- after WP-002 -- 12 reviewable lines\n",
        encoding="utf-8",
    )
    assert stack.layers(change, "feature", "main") == [
        ("L1", "stack/c/L1", first, "main"),
        ("L2", "stack/c/L2", second, "stack/c/L1"),
        ("L3", "feature", third, "stack/c/L2"),
    ]

    # The head must be the checked-out branch, and a detached HEAD is the
    # same refusal: layers reads HEAD and the working tree's stack.md.
    with pytest.raises(stack.StackError) as error:
        stack.layers(change, "other", "main")
    assert "checked-out" in str(error.value)
    _git(repo, "checkout", "-q", "--detach")
    with pytest.raises(stack.StackError) as error:
        stack.layers(change, "feature", "main")
    assert "detached" in str(error.value)
    _git(repo, "checkout", "-q", "feature")

    # A cut that is not after the previous cut's commit.
    (change / "stack.md").write_text(
        f"# Stack\n\n"
        f"- L1 {second[:8]} -- after WP-001 -- 10 reviewable lines\n"
        f"- L2 {first[:8]} -- after WP-002 -- 12 reviewable lines\n",
        encoding="utf-8",
    )
    with pytest.raises(stack.StackError) as error:
        stack.layers(change, "feature", "main")
    assert "after" in str(error.value)

    # The command prints one tab-separated row per layer.
    (change / "stack.md").write_text(
        f"# Stack\n\n- L1 {first[:8]} -- after WP-001 -- 10 reviewable lines\n",
        encoding="utf-8",
    )
    assert stack.main(["layers", str(change), "--head=feature"]) == 0
    assert capsys.readouterr().out == (
        f"L1\tstack/c/L1\t{first}\tmain\nL2\tfeature\t{third}\tstack/c/L1\n"
    )
