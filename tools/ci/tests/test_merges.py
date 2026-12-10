"""The merge method `make merge-method` prints for a pull request."""

from __future__ import annotations

import json
import os
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import NamedTuple

import pytest

from tools.ci import merges
from tools.ci.merges import PullRequest, Runner

ROOT = Path(__file__).resolve().parents[3]

SQUASH = "squash"
NOTHING_BUILDS = "no open pull request builds on it"


def pr(number: int, head: str, base: str = "main") -> PullRequest:
    """A pull request whose head commit is named after its number."""
    return PullRequest(number, head, base, f"sha-{number}")


def never_contains(head_sha: str, other: PullRequest) -> bool:
    """A contains check that must not be asked."""
    raise AssertionError(f"contains asked about {head_sha} and #{other.number}")


def nothing_contains(head_sha: str, other: PullRequest) -> bool:
    """A contains check that finds no pull request containing the head."""
    return False


def gh_fake(
    view: dict[str, object],
    listed: list[dict[str, object]],
    statuses: dict[str, str] | None = None,
    merge_bases: dict[str, str] | None = None,
    base_sha: str = "sha-base",
) -> tuple[Runner, list[list[str]]]:
    """A runner answering the gh calls the method makes, and the calls it saw.

    `statuses` maps a compare span `<base>...<head>` to its status and
    `merge_bases` maps it to the merge base its compare names. A span whose
    two sides are equal reads `identical`; any other span not named reads
    `diverged` with main's head as its merge base, so a pull request that
    shares nothing with this one needs no entry. `base_sha` is main's head.
    """
    calls: list[list[str]] = []
    statuses = statuses or {}
    merge_bases = merge_bases or {}

    def run(args: Sequence[str]) -> str:
        argv = list(args)
        calls.append(argv)
        if argv[:3] == ["gh", "pr", "view"]:
            return json.dumps(view)
        if argv[:3] == ["gh", "pr", "list"]:
            return json.dumps(listed)
        if argv[:2] == ["gh", "api"]:
            endpoint = argv[2]
            if "/commits/" in endpoint:
                return f"{base_sha}\n"
            span = endpoint.split("/compare/", 1)[1]
            base, head = span.split("...", 1)
            if argv[argv.index("--jq") + 1] == ".merge_base_commit.sha":
                return f"{merge_bases.get(span, base_sha)}\n"
            if base == head:
                return "identical\n"
            return f"{statuses.get(span, 'diverged')}\n"
        raise AssertionError(f"unexpected command: {argv}")

    return run, calls


def view(
    number: int, head: str, state: str = "OPEN", cross: bool = False
) -> dict[str, object]:
    """One pull request as `gh pr view --json` prints it, based on main."""
    return {
        "number": number,
        "headRefName": head,
        "baseRefName": "main",
        "headRefOid": f"sha-{number}",
        "isCrossRepository": cross,
        "state": state,
    }


def row(
    number: int, head: str, base: str = "main", cross: bool = False
) -> dict[str, object]:
    """One pull request as `gh pr list --json` prints it."""
    return {
        "number": number,
        "headRefName": head,
        "baseRefName": base,
        "headRefOid": f"sha-{number}",
        "isCrossRepository": cross,
    }


def test_merge_method_squashes_when_nothing_builds_on_it() -> None:
    pull = pr(5, "feature/a")
    others = [pull, pr(6, "feature/b")]

    assert merges.merge_method(pull, others, nothing_contains) == (
        SQUASH,
        NOTHING_BUILDS,
    )


def test_merge_method_merges_a_stack_layer() -> None:
    pull = pr(5, "stack/merge-rules/L1")

    method, reason = merges.merge_method(pull, [pull], never_contains)

    assert method == "merge"
    assert "stack/merge-rules/L1" in reason


def test_merge_method_merges_when_a_pull_request_is_based_on_it() -> None:
    pull = pr(5, "feature/a")
    based = pr(6, "feature/b", base="feature/a")

    method, reason = merges.merge_method(pull, [pull, based], nothing_contains)

    assert method == "merge"
    assert "#6" in reason


def test_merge_method_merges_when_a_pull_request_contains_its_head() -> None:
    pull = pr(5, "feature/a")
    other = pr(6, "feature/b")
    asked: list[tuple[str, int]] = []

    def contains(head_sha: str, candidate: PullRequest) -> bool:
        asked.append((head_sha, candidate.number))
        return candidate.number == 6

    method, reason = merges.merge_method(pull, [pull, other], contains)

    assert method == "merge"
    assert "#6" in reason
    assert asked == [("sha-5", 6)]


def test_method_command_prints_the_method_and_reason(
    capsys: pytest.CaptureFixture[str],
) -> None:
    # Branch 6 shares only main's history with branch 5: diverged, merge base main.
    run, calls = gh_fake(
        view=view(5, "feature/a"),
        listed=[row(5, "feature/a"), row(6, "feature/b")],
        statuses={"sha-5...sha-6": "diverged"},
        merge_bases={"sha-5...sha-6": "sha-base"},
    )

    assert merges.main(["method", "5"], run=run) == 0

    assert capsys.readouterr().out == f"{SQUASH}\t{NOTHING_BUILDS}\n"
    assert [
        "gh",
        "pr",
        "view",
        "5",
        "--json",
        "number,headRefName,baseRefName,headRefOid,isCrossRepository,state",
    ] in calls
    assert [
        "gh",
        "pr",
        "list",
        "--state",
        "open",
        "--limit",
        "1000",
        "--json",
        "number,headRefName,baseRefName,headRefOid,isCrossRepository",
    ] in calls


MERGE_6 = "merge\topen pull request #6 holds a commit of this branch\n"
SQUASH_OUT = f"{SQUASH}\t{NOTHING_BUILDS}\n"


@pytest.mark.parametrize(
    ("status", "expected"),
    [
        ("ahead", MERGE_6),
        ("identical", MERGE_6),
        # Shares no commit beyond main: the merge base is main's head.
        ("behind", SQUASH_OUT),
        ("diverged", SQUASH_OUT),
    ],
)
def test_method_command_reads_the_compare_status_of_the_other_head(
    status: str,
    expected: str,
    capsys: pytest.CaptureFixture[str],
) -> None:
    run, calls = gh_fake(
        view=view(5, "feature/a"),
        listed=[row(5, "feature/a"), row(6, "feature/b")],
        statuses={"sha-5...sha-6": status},
        merge_bases={"sha-5...sha-6": "sha-base"},
    )

    assert merges.main(["method", "5"], run=run) == 0

    assert capsys.readouterr().out == expected
    assert [
        "gh",
        "api",
        "repos/{owner}/{repo}/compare/sha-5...sha-6",
        "--jq",
        ".status",
    ] in calls


@pytest.mark.parametrize(
    ("merge_base", "base_status", "expected"),
    [
        # Cut from an earlier commit of branch 5, main unmoved since.
        ("sha-earlier", "ahead", MERGE_6),
        # Cut from an earlier commit of branch 5, main moved since.
        ("sha-earlier", "diverged", MERGE_6),
        # Cut from an older commit of main: the merge base is on main's history.
        ("sha-oldmain", "behind", SQUASH_OUT),
        # The merge base is main's head; the fake reads an equal span `identical`.
        ("sha-base", None, SQUASH_OUT),
    ],
)
def test_merge_method_merges_when_a_pull_request_holds_an_earlier_commit_of_it(
    merge_base: str,
    base_status: str | None,
    expected: str,
    capsys: pytest.CaptureFixture[str],
) -> None:
    # Branch 6 was cut before branch 5's last fix: the heads diverge.
    run, calls = gh_fake(
        view=view(5, "feature/a"),
        listed=[row(5, "feature/a"), row(6, "feature/b")],
        statuses={"sha-5...sha-6": "diverged"}
        | ({f"sha-base...{merge_base}": base_status} if base_status else {}),
        merge_bases={"sha-5...sha-6": merge_base},
    )

    assert merges.main(["method", "5"], run=run) == 0

    assert capsys.readouterr().out == expected
    assert [
        "gh",
        "api",
        "repos/{owner}/{repo}/compare/sha-5...sha-6",
        "--jq",
        ".merge_base_commit.sha",
    ] in calls
    assert [
        "gh",
        "api",
        f"repos/{{owner}}/{{repo}}/compare/sha-base...{merge_base}",
        "--jq",
        ".status",
    ] in calls


def test_a_full_pull_request_list_refuses_as_possibly_incomplete(
    capsys: pytest.CaptureFixture[str],
) -> None:
    listed = [row(number, f"feature/{number}") for number in range(1, 1001)]
    run, _ = gh_fake(view=view(5, "feature/a"), listed=listed)

    assert merges.main(["method", "5"], run=run) == 2

    assert "1000" in capsys.readouterr().err


def test_a_fork_pull_request_named_main_does_not_build_on_main(
    capsys: pytest.CaptureFixture[str],
) -> None:
    # The fork's branch is named main, but it lives in the fork: another pull
    # request based on the upstream main is not based on the fork's branch.
    run, _ = gh_fake(
        view=view(5, "main", cross=True),
        listed=[
            row(5, "main", cross=True),
            row(6, "feature/b", base="main"),
        ],
    )

    assert merges.main(["method", "5"], run=run) == 0

    assert capsys.readouterr().out == SQUASH_OUT


def test_a_pull_request_based_on_a_fork_pull_request_branch_makes_it_merge(
    capsys: pytest.CaptureFixture[str],
) -> None:
    run, _ = gh_fake(
        view=view(5, "feature/a"),
        listed=[
            row(5, "feature/a"),
            row(6, "feature/b", base="feature/a", cross=True),
        ],
    )

    assert merges.main(["method", "5"], run=run) == 0

    assert (
        capsys.readouterr().out
        == "merge\topen pull request #6 is based on this branch\n"
    )


def test_run_command_reports_a_gh_that_exits_nonzero(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    gh = tmp_path / "gh"
    gh.write_text("#!/bin/sh\necho 'gh: the API is down' >&2\nexit 1\n")
    gh.chmod(0o755)
    monkeypatch.setenv("PATH", str(tmp_path))

    assert merges.main(["method", "5"]) == 2

    err = capsys.readouterr().err
    assert "gh pr failed" in err
    assert "the API is down" in err


def test_run_command_names_a_one_word_command_that_fails(tmp_path: Path) -> None:
    failing = tmp_path / "fails"
    failing.write_text("#!/bin/sh\necho nope >&2\nexit 1\n")
    failing.chmod(0o755)

    with pytest.raises(merges.MergeError, match="nope"):
        merges.run_command([str(failing)])


def test_method_command_fails_without_gh(
    capsys: pytest.CaptureFixture[str],
) -> None:
    def no_gh(args: Sequence[str]) -> str:
        raise merges.MergeError("gh: command not found")

    assert merges.main(["method", "5"], run=no_gh) == 2

    assert "gh: command not found" in capsys.readouterr().err


def test_method_command_refuses_a_pull_request_that_is_not_open(
    capsys: pytest.CaptureFixture[str],
) -> None:
    run, _ = gh_fake(
        view={
            "number": 5,
            "headRefName": "feature/a",
            "baseRefName": "main",
            "headRefOid": "sha-5",
            "state": "MERGED",
        },
        listed=[],
    )

    assert merges.main(["method", "5"], run=run) == 2

    assert "pull request #5 is not open" in capsys.readouterr().err


def test_method_command_fails_when_gh_is_not_installed(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    empty = tmp_path / "bin"
    empty.mkdir()
    monkeypatch.setenv("PATH", str(empty))

    assert merges.main(["method", "5"]) == 2

    assert "cannot run gh" in capsys.readouterr().err


@pytest.mark.parametrize("text", ["", "0", "-3", "+3", "3.5", "abc", " 3", "3\n"])
def test_a_pull_request_number_must_be_a_positive_integer(
    text: str,
    capsys: pytest.CaptureFixture[str],
) -> None:
    def must_not_run(args: Sequence[str]) -> str:
        raise AssertionError(f"gh called with {list(args)}")

    assert merges.main(["method", text], run=must_not_run) == 2

    assert "positive integer" in capsys.readouterr().err


def test_an_unknown_command_exits_2(capsys: pytest.CaptureFixture[str]) -> None:
    def must_not_run(args: Sequence[str]) -> str:
        raise AssertionError(f"gh called with {list(args)}")

    assert merges.main(["squash", "5"], run=must_not_run) == 2

    assert "usage:" in capsys.readouterr().err


# --- absorb: a real repository under tmp_path, the pull request injected ---


class Scenario(NamedTuple):
    """A repository where pull request 7 (branch A) was squash-merged to main."""

    repo: Path
    base: str  # the commit A and main both started from
    head: str  # the pull request's final head: A's tip
    first: str  # main's commit before the squash: the squash's first parent
    squash: str  # the squash commit on main


def git(repo: Path, *args: str) -> str:
    """Run git in `repo` and return its standard output, stripped."""
    done = subprocess.run(
        ["git", *args], cwd=repo, check=True, capture_output=True, text=True
    )
    return done.stdout.strip()


def git_status(repo: Path, *args: str) -> int:
    """Run git in `repo` and return its exit status."""
    return subprocess.run(["git", *args], cwd=repo, check=False).returncode


def commit_file(repo: Path, name: str, text: str | bytes, message: str) -> str:
    """Write `name`, commit it on the current branch, and return the commit."""
    if isinstance(text, bytes):
        (repo / name).write_bytes(text)
    else:
        (repo / name).write_text(text)
    git(repo, "add", name)
    git(repo, "commit", "-m", message)
    return git(repo, "rev-parse", "HEAD")


def init_repo(root: Path) -> Path:
    """A new repository under `root`, on main, with a local identity."""
    repo = root / "repo"
    repo.mkdir()
    git(repo, "init", "-b", "main")
    git(repo, "config", "user.name", "Test")
    git(repo, "config", "user.email", "test@example.invalid")
    git(repo, "config", "commit.gpgsign", "false")
    return repo


def make_scenario(root: Path, *, main_adds_b: bool = False) -> Scenario:
    """Branch A is squash-merged after main moves; branch B is cut from A.

    B's own commit changes `a.txt` on the lines A changed, so merging main
    into B without absorbing the squash would conflict. With `main_adds_b`,
    main's commit before the squash adds `b.txt`, and B's own commit adds a
    different `b.txt`: merging the squash's first parent then conflicts.
    """
    repo = init_repo(root)
    base = commit_file(repo, "a.txt", "one\n", "Base")
    git(repo, "checkout", "-b", "feature/a")
    head = commit_file(repo, "a.txt", "ONE\n", "Capitalize a")
    git(repo, "checkout", "main")
    if main_adds_b:
        first = commit_file(repo, "b.txt", "from main\n", "Main adds b")
    else:
        first = commit_file(repo, "other.txt", "unrelated\n", "Main moves")
    git(repo, "merge", "--squash", "feature/a")
    git(repo, "commit", "-m", "Squash feature/a")
    squash = git(repo, "rev-parse", "HEAD")
    git(repo, "checkout", "-b", "feature/b", "feature/a")
    if main_adds_b:
        commit_file(repo, "b.txt", "from branch\n", "Own change to b")
    else:
        commit_file(repo, "a.txt", "ONE!\n", "Own change to a")
    return Scenario(repo, base, head, first, squash)


def view_fake(
    state: str, merge_oid: str | None, head_oid: str
) -> tuple[Runner, list[list[str]]]:
    """A runner answering `gh pr view` for one pull request, and the calls seen."""
    calls: list[list[str]] = []

    def run(args: Sequence[str]) -> str:
        argv = list(args)
        calls.append(argv)
        if argv[:3] != ["gh", "pr", "view"]:
            raise AssertionError(f"unexpected command: {argv}")
        merge = None if merge_oid is None else {"oid": merge_oid}
        return json.dumps(
            {"state": state, "mergeCommit": merge, "headRefOid": head_oid}
        )

    return run, calls


def test_absorb_records_the_squash_and_keeps_the_branch(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    s = make_scenario(tmp_path)
    run, calls = view_fake("MERGED", s.squash, s.head)
    before = git(s.repo, "rev-parse", "HEAD")

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 0

    assert ["gh", "pr", "view", "7", "--json", "state,mergeCommit,headRefOid"] in calls
    assert git(s.repo, "rev-parse", "HEAD^1") != before  # the first parent merge
    assert git(s.repo, "rev-parse", "HEAD^2") == s.squash
    assert git_status(s.repo, "merge-base", "--is-ancestor", s.first, "HEAD") == 0
    assert git(s.repo, "rev-parse", "HEAD^{tree}") == git(
        s.repo, "rev-parse", "HEAD^1^{tree}"
    )
    assert (s.repo / "a.txt").read_text() == "ONE!\n"
    assert "#7" in capsys.readouterr().out


def test_absorb_then_merging_main_does_not_conflict(tmp_path: Path) -> None:
    s = make_scenario(tmp_path)
    git(s.repo, "checkout", "main")
    commit_file(s.repo, "unrelated.txt", "later\n", "Main moves again")

    # Premise: before absorbing, merging main into the branch conflicts on a.txt.
    git(s.repo, "checkout", "-b", "premise", "feature/b")
    assert git_status(s.repo, "merge", "--no-edit", "main") == 1
    assert "a.txt" in git(s.repo, "diff", "--name-only", "--diff-filter=U")
    git(s.repo, "merge", "--abort")
    git(s.repo, "checkout", "feature/b")
    git(s.repo, "branch", "-D", "premise")

    run, _ = view_fake("MERGED", s.squash, s.head)
    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 0

    assert git_status(s.repo, "merge", "--no-edit", "main") == 0
    assert (s.repo / "a.txt").read_text() == "ONE!\n"  # the branch's own change
    assert (s.repo / "unrelated.txt").read_text() == "later\n"


def test_absorb_refuses_when_the_head_is_not_in_the_branch(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    s = make_scenario(tmp_path)
    git(s.repo, "checkout", "-b", "feature/c", s.base)
    before = git(s.repo, "rev-parse", "HEAD")
    run, _ = view_fake("MERGED", s.squash, s.head)

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 1

    assert s.head in capsys.readouterr().err
    assert git(s.repo, "rev-parse", "HEAD") == before


def test_absorb_refuses_when_the_squash_differs_from_the_head(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    s = make_scenario(tmp_path)
    before = git(s.repo, "rev-parse", "HEAD")
    # B's tip is in the branch, but its a.txt differs from the squash's.
    run, _ = view_fake("MERGED", s.squash, before)

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 1

    assert "a.txt" in capsys.readouterr().err
    assert git(s.repo, "rev-parse", "HEAD") == before


def test_absorb_refuses_a_dirty_tree(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    s = make_scenario(tmp_path)
    (s.repo / "a.txt").write_text("uncommitted\n")
    before = git(s.repo, "rev-parse", "HEAD")
    run, _ = view_fake("MERGED", s.squash, s.head)

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 1

    assert "not clean" in capsys.readouterr().err
    assert git(s.repo, "rev-parse", "HEAD") == before


def test_absorb_refuses_an_unmerged_pull_request(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    s = make_scenario(tmp_path)
    before = git(s.repo, "rev-parse", "HEAD")
    run, _ = view_fake("OPEN", None, s.head)

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 1

    err = capsys.readouterr().err
    assert "#7" in err
    assert "not merged" in err
    assert git(s.repo, "rev-parse", "HEAD") == before


def test_absorb_stops_on_a_conflict_in_the_first_parent(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    s = make_scenario(tmp_path, main_adds_b=True)
    run, _ = view_fake("MERGED", s.squash, s.head)
    git_in_repo = merges.git_in(s.repo)

    assert merges.main(["absorb", "7"], run=run, git=git_in_repo) == 1

    err = capsys.readouterr().err
    assert "CONFLICT" in err
    assert "resolve" in err
    assert "make merge-guard" in err
    assert "absorb-squash PR=7" in err

    (s.repo / "b.txt").write_text("resolved\n")
    git(s.repo, "add", "b.txt")
    git(s.repo, "commit", "--no-edit")

    assert merges.main(["absorb", "7"], run=run, git=git_in_repo) == 0
    out = capsys.readouterr().out
    assert "absorbed the squash" in out
    assert "first parent" not in out  # that merge ran on the failed attempt
    assert git_status(s.repo, "merge-base", "--is-ancestor", s.squash, "HEAD") == 0


def test_absorb_refuses_a_squash_that_is_not_in_this_clone(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    s = make_scenario(tmp_path)
    before = git(s.repo, "rev-parse", "HEAD")
    run, _ = view_fake("MERGED", "1" * 40, s.head)

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 1

    err = capsys.readouterr().err
    assert "is not in this clone" in err
    assert "git fetch origin" in err
    assert git(s.repo, "rev-parse", "HEAD") == before


def test_absorb_compares_a_renamed_file_on_both_paths(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = init_repo(tmp_path)
    # Long enough that the rename, with one line changed, is detected as a rename.
    text = "".join(f"line {number}\n" for number in range(1, 21))
    commit_file(repo, "a.txt", text, "Base")
    git(repo, "checkout", "-b", "feature/a")
    git(repo, "mv", "a.txt", "renamed.txt")
    head_a = commit_file(
        repo, "renamed.txt", text.replace("line 1\n", "LINE 1\n"), "Rename a"
    )
    assert git(repo, "diff", "--name-status", "-M", "main", "feature/a").startswith("R")
    git(repo, "checkout", "main")
    first = commit_file(repo, "other.txt", "unrelated\n", "Main moves")
    git(repo, "merge", "--squash", "feature/a")
    git(repo, "commit", "-m", "Squash feature/a")
    squash = git(repo, "rev-parse", "HEAD")
    git(repo, "checkout", "-b", "feature/b", "feature/a")
    # The branch brings the old path back: the squash lacks it, so they differ.
    commit_file(repo, "a.txt", "back\n", "Re-add a.txt")
    before = git(repo, "rev-parse", "HEAD")
    assert first != squash and head_a != before
    run, _ = view_fake("MERGED", squash, before)

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(repo)) == 1

    assert "a.txt" in capsys.readouterr().err
    assert git(repo, "rev-parse", "HEAD") == before


def test_absorb_refuses_a_merge_commit_as_the_squash(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    s = make_scenario(tmp_path)
    git(s.repo, "checkout", "-b", "two", "main")
    git(s.repo, "merge", "--no-ff", "--no-edit", "-s", "ours", "feature/b")
    merge = git(s.repo, "rev-parse", "HEAD")
    git(s.repo, "checkout", "feature/b")
    before = git(s.repo, "rev-parse", "HEAD")
    run, _ = view_fake("MERGED", merge, s.head)

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 1

    assert "has 2 parents, not one" in capsys.readouterr().err
    assert git(s.repo, "rev-parse", "HEAD") == before


def test_absorb_says_so_when_the_squash_is_already_in_the_branch(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    s = make_scenario(tmp_path)
    run, _ = view_fake("MERGED", s.squash, s.head)
    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 0
    capsys.readouterr()
    before = git(s.repo, "rev-parse", "HEAD")

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(s.repo)) == 0

    assert "already absorbed" in capsys.readouterr().out
    assert git(s.repo, "rev-parse", "HEAD") == before


def test_absorb_runs_as_a_module_from_the_command_line(tmp_path: Path) -> None:
    s = make_scenario(tmp_path)
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    gh = bin_dir / "gh"
    payload = json.dumps(
        {"state": "MERGED", "mergeCommit": {"oid": s.squash}, "headRefOid": s.head}
    )
    gh.write_text(f"#!/bin/sh\ncat <<'JSON'\n{payload}\nJSON\n")
    gh.chmod(0o755)
    env = {
        **os.environ,
        "PATH": f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
        "PYTHONPATH": str(ROOT),
    }

    done = subprocess.run(
        [sys.executable, "-m", "tools.ci.merges", "absorb", "7"],
        cwd=s.repo,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )

    assert done.returncode == 0, done.stderr
    assert "absorbed the squash" in done.stdout


# --- guard: a merge of main keeps the branch's own lines ---


def clean_merge(root: Path) -> Path:
    """A merge of main into feature/b that conflicts with nothing."""
    repo = init_repo(root)
    commit_file(repo, "a.txt", "one\ntwo\nthree\n", "Base")
    git(repo, "checkout", "-b", "feature/b")
    commit_file(repo, "a.txt", "one\nBRANCH TWO\nthree\n", "Branch edits two")
    git(repo, "checkout", "main")
    commit_file(repo, "other.txt", "unrelated\n", "Main adds other")
    git(repo, "checkout", "feature/b")
    git(repo, "merge", "--no-ff", "--no-edit", "main")
    return repo


def conflicting_merge(
    root: Path,
    *,
    name: str = "a.txt",
    base: str | bytes = "one\ntwo\nthree\n",
    branch: str | bytes = "one\nBRANCH TWO\nthree\n",
    main: str | bytes = "one\nMAIN TWO\nthree\n",
) -> Path:
    """A merge of main into feature/b that conflicts on `name`, resolved to main's side.

    Both branches changed the same line, so taking main's side in the
    resolution drops the line the branch added.
    """
    repo = init_repo(root)
    commit_file(repo, name, base, "Base")
    git(repo, "checkout", "-b", "feature/b")
    commit_file(repo, name, branch, "Branch edits the line")
    git(repo, "checkout", "main")
    commit_file(repo, name, main, "Main edits the line")
    git(repo, "checkout", "feature/b")
    assert git_status(repo, "merge", "--no-edit", "main") == 1
    git(repo, "checkout", "--theirs", name)
    git(repo, "add", name)
    git(repo, "commit", "--no-edit")
    return repo


def deleted_merge(root: Path) -> Path:
    """A merge of main into feature/b where main deleted a file the branch edited.

    The modify/delete conflict is resolved to main's side: the file is removed.
    """
    repo = init_repo(root)
    commit_file(repo, "a.txt", "one\n", "Base")
    commit_file(repo, "gone.txt", "base\n", "Add gone.txt")
    git(repo, "checkout", "-b", "feature/b")
    commit_file(repo, "gone.txt", "base\nBRANCH LINE\n", "Branch edits gone.txt")
    git(repo, "checkout", "main")
    git(repo, "rm", "gone.txt")
    git(repo, "commit", "-m", "Main deletes gone.txt")
    git(repo, "checkout", "feature/b")
    assert git_status(repo, "merge", "--no-edit", "main") == 1
    git(repo, "rm", "gone.txt")
    git(repo, "commit", "--no-edit")
    return repo


def renamed_merge(root: Path, *, main_edits_line: bool) -> Path:
    """A merge of main into feature/b where main renamed a.txt to b.txt.

    The branch edits line 15 of a.txt. With `main_edits_line`, main also edits
    that line in b.txt, so the merge conflicts there and the resolution takes
    main's side.
    """
    repo = init_repo(root)
    text = "".join(f"line {number}\n" for number in range(1, 21))
    commit_file(repo, "a.txt", text, "Base")
    git(repo, "checkout", "-b", "feature/b")
    commit_file(
        repo, "a.txt", text.replace("line 15\n", "BRANCH 15\n"), "Branch edits line 15"
    )
    git(repo, "checkout", "main")
    git(repo, "mv", "a.txt", "b.txt")
    moved = text.replace("line 15\n", "MAIN 15\n") if main_edits_line else text
    commit_file(repo, "b.txt", moved, "Main renames a.txt")
    git(repo, "checkout", "feature/b")
    if main_edits_line:
        assert git_status(repo, "merge", "--no-edit", "main") == 1
        git(repo, "checkout", "--theirs", "b.txt")
        git(repo, "add", "b.txt")
        git(repo, "commit", "--no-edit")
    else:
        git(repo, "merge", "--no-ff", "--no-edit", "main")
    return repo


def test_lost_lines_counts_repeated_lines() -> None:
    added = {"a.txt": ["x", "x", "y", "z"], "gone.txt": ["g"]}
    merged = {"a.txt": ["x", "y", "w"]}

    # One copy of x survives, so one is lost; z is gone; gone.txt holds nothing.
    assert merges.lost_lines(added, merged) == {
        "a.txt": ["x", "z"],
        "gone.txt": ["g"],
    }
    # Holding more copies than the branch added loses nothing.
    assert merges.lost_lines({"a.txt": ["x", "x"]}, {"a.txt": ["x", "x", "x"]}) == {}


def test_shared_lines_keeps_the_fewest_copies_across_merge_bases() -> None:
    first_base = {"a.txt": ["x", "x", "y"], "only.txt": ["p"]}
    second_base = {"a.txt": ["x", "z"]}

    # A criss-cross merge has two merge bases: a line counts up to the fewest
    # copies any base's diff adds, and a file only one base adds is not shared.
    assert merges.shared_lines([first_base, second_base]) == {"a.txt": ["x"]}
    assert merges.shared_lines([first_base]) == first_base
    assert merges.shared_lines([]) == {}


def test_added_lines_resets_at_each_file_header() -> None:
    first = "diff --git a/x b/x\n--- a/x\n+++ b/x\n@@ -1 +1 @@\n-one\n+ONE\n"
    # A type change has no hunk: its +++ header is not a line the branch added.
    second = "diff --git a/y b/y\nold mode 100644\nnew mode 120000\n--- a/y\n+++ b/y\n"

    assert merges._added_lines(first + second) == ["ONE"]
    # Inside a hunk, a content line that begins +++ is an added line.
    assert merges._added_lines("diff --git a/z b/z\n@@ -0,0 +1 @@\n+++ kept\n") == [
        "++ kept"
    ]


def test_clean_merge_says_every_line_is_kept(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = clean_merge(tmp_path)

    assert merges.main(["guard"], git=merges.git_in(repo)) == 0

    assert capsys.readouterr().out == "kept every line the branch added\n"


def test_guard_names_a_line_the_resolution_dropped(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = conflicting_merge(tmp_path)

    assert merges.main(["guard"], git=merges.git_in(repo)) == 1

    assert capsys.readouterr().out == "a.txt: lost: BRANCH TWO\n"


def test_guard_refuses_a_commit_that_is_not_a_merge(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = init_repo(tmp_path)
    commit_file(repo, "a.txt", "one\n", "Base")
    commit_file(repo, "a.txt", "two\n", "Edit")

    assert merges.main(["guard"], git=merges.git_in(repo)) == 2

    assert "not a merge commit" in capsys.readouterr().err


def test_guard_runs_as_a_module_from_the_command_line(tmp_path: Path) -> None:
    repo = conflicting_merge(tmp_path)
    env = {**os.environ, "PYTHONPATH": str(ROOT)}

    done = subprocess.run(
        [sys.executable, "-m", "tools.ci.merges", "guard"],
        cwd=repo,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )

    assert done.returncode == 1, done.stderr
    assert done.stdout == "a.txt: lost: BRANCH TWO\n"


def test_guard_ignores_a_color_setting_in_the_user_config(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    repo = conflicting_merge(tmp_path)
    monkeypatch.setenv("GIT_CONFIG_COUNT", "1")
    monkeypatch.setenv("GIT_CONFIG_KEY_0", "color.ui")
    monkeypatch.setenv("GIT_CONFIG_VALUE_0", "always")

    assert merges.main(["guard"], git=merges.git_in(repo)) == 1

    assert capsys.readouterr().out == "a.txt: lost: BRANCH TWO\n"


def test_guard_passes_a_submodule_entry(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = init_repo(tmp_path)
    commit_file(repo, "a.txt", "one\n", "Base")
    pinned = git(repo, "rev-parse", "HEAD")
    git(repo, "update-index", "--add", "--cacheinfo", f"160000,{pinned},sub")
    git(repo, "commit", "-m", "Add submodule sub")
    git(repo, "checkout", "-b", "feature/b")
    moved = commit_file(repo, "a.txt", "two\n", "Branch edits a")
    git(repo, "update-index", "--cacheinfo", f"160000,{moved},sub")
    git(repo, "commit", "-m", "Branch moves sub")
    git(repo, "checkout", "main")
    commit_file(repo, "other.txt", "unrelated\n", "Main adds other")
    git(repo, "checkout", "feature/b")
    git(repo, "merge", "--no-ff", "--no-edit", "main")

    assert merges.main(["guard"], git=merges.git_in(repo)) == 0

    assert capsys.readouterr().out == "kept every line the branch added\n"


def test_guard_names_a_lost_line_in_a_file_the_resolution_deleted(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = deleted_merge(tmp_path)

    assert merges.main(["guard"], git=merges.git_in(repo)) == 1

    assert capsys.readouterr().out == "gone.txt: lost: BRANCH LINE\n"


def test_guard_skips_a_binary_file_the_branch_changed(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = init_repo(tmp_path)
    commit_file(repo, "data.bin", b"\x00one\n", "Base")
    git(repo, "checkout", "-b", "feature/b")
    commit_file(repo, "data.bin", b"\x00two\n", "Branch changes data.bin")
    git(repo, "checkout", "main")
    commit_file(repo, "other.txt", "unrelated\n", "Main adds other")
    git(repo, "checkout", "feature/b")
    git(repo, "merge", "--no-ff", "--no-edit", "main")

    assert merges.main(["guard"], git=merges.git_in(repo)) == 0

    assert capsys.readouterr().out == "kept every line the branch added\n"


def test_guard_counts_a_content_line_that_starts_with_three_pluses(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = conflicting_merge(tmp_path, branch="one\n++ BRANCH TWO\nthree\n")

    assert merges.main(["guard"], git=merges.git_in(repo)) == 1

    assert capsys.readouterr().out == "a.txt: lost: ++ BRANCH TWO\n"


def test_guard_follows_a_file_main_renamed(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = renamed_merge(tmp_path, main_edits_line=False)
    assert "BRANCH 15\n" in (repo / "b.txt").read_text()

    assert merges.main(["guard"], git=merges.git_in(repo)) == 0

    assert capsys.readouterr().out == "kept every line the branch added\n"


def test_guard_names_a_lost_line_in_the_file_main_renamed(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = renamed_merge(tmp_path, main_edits_line=True)

    assert merges.main(["guard"], git=merges.git_in(repo)) == 1

    assert capsys.readouterr().out == "b.txt: lost: BRANCH 15\n"


def test_guard_names_a_lost_line_in_a_non_utf8_file(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = conflicting_merge(tmp_path, name=os.fsdecode(b"caf\xe9.txt"))

    assert merges.main(["guard"], git=merges.git_in(repo)) == 1

    assert capsys.readouterr().out == "caf\\xe9.txt: lost: BRANCH TWO\n"


def test_guard_names_a_lost_line_with_non_utf8_content(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = conflicting_merge(
        tmp_path,
        base=b"one\ncaf\xe9\nthree\n",
        branch=b"one\ncaf\xe9 BRANCH\nthree\n",
        main=b"one\nMAIN\nthree\n",
    )

    assert merges.main(["guard"], git=merges.git_in(repo)) == 1

    assert capsys.readouterr().out == "a.txt: lost: caf\\xe9 BRANCH\n"


def test_absorb_refuses_a_non_utf8_file_that_differs(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    repo = init_repo(tmp_path)
    name = os.fsdecode(b"caf\xe9.txt")
    commit_file(repo, name, "one\n", "Base")
    git(repo, "checkout", "-b", "feature/a")
    commit_file(repo, name, "ONE\n", "Capitalize")
    git(repo, "checkout", "main")
    commit_file(repo, "other.txt", "unrelated\n", "Main moves")
    git(repo, "merge", "--squash", "feature/a")
    git(repo, "commit", "-m", "Squash feature/a")
    squash = git(repo, "rev-parse", "HEAD")
    git(repo, "checkout", "-b", "feature/b", "feature/a")
    before = commit_file(repo, name, "ONE!\n", "Own change")
    run, _ = view_fake("MERGED", squash, before)

    assert merges.main(["absorb", "7"], run=run, git=merges.git_in(repo)) == 1

    assert "caf\\xe9.txt differs" in capsys.readouterr().err
    assert git(repo, "rev-parse", "HEAD") == before
