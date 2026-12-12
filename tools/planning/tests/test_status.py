"""The verify rounds of a change and the report of changes left open."""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest

from tools.planning import status

PASS_HEADING = "## 2026-11-20 -- openspec-verify -- {commit} -- {title}\n"


def _git(repo: Path, *args: str) -> str:
    done = subprocess.run(
        ["git", "-C", str(repo), *args], capture_output=True, text=True, check=True
    )
    return done.stdout.strip()


def _repo(path: Path) -> Path:
    """A repository on `main` with one commit."""
    path.mkdir(parents=True)
    _git(path, "init", "-q", "-b", "main")
    _git(path, "config", "user.email", "test@example.com")
    _git(path, "config", "user.name", "Test")
    _git(path, "config", "commit.gpgsign", "false")
    (path / "README.md").write_text("scratch\n", encoding="utf-8")
    _commit(path, "first")
    return path


def _commit(repo: Path, message: str) -> str:
    _git(repo, "add", "-A")
    _git(repo, "commit", "-qm", message)
    return _git(repo, "rev-parse", "--short", "HEAD")


def _change(repo: Path, name: str, tasks: str | None = "- [x] 1.1 Done\n") -> Path:
    folder = repo / "openspec/changes" / name
    folder.mkdir(parents=True, exist_ok=True)
    (folder / ".openspec.yaml").write_text("schema: lean\n", encoding="utf-8")
    if tasks is not None:
        (folder / "tasks.md").write_text("# Tasks\n\n" + tasks, encoding="utf-8")
    return folder


def _review(folder: Path, *commits: str) -> None:
    """A review.md whose verify sections name `commits`, newest first, as
    the skill prepends each new section."""
    body = "# Review\n\n" + "\n".join(
        PASS_HEADING.format(commit=commit, title="Change") + "WARNING: nothing.\n"
        for commit in commits
    )
    (folder / "review.md").write_text(body, encoding="utf-8")


def _rounds(folder: Path, capsys: pytest.CaptureFixture[str]) -> tuple[int, list[str]]:
    code = status.main(["rounds", str(folder)])
    return code, capsys.readouterr().out.splitlines()


def test_rounds_without_a_pass(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    repo = _repo(tmp_path / "repo")
    folder = _change(repo, "c")
    _commit(repo, "change")

    # No review.md at all.
    assert _rounds(folder, capsys) == (0, ["passes 0", "last -", "mode first"])

    # A review.md holding only another reviewer's section.
    (folder / "review.md").write_text(
        "# Review\n\n## 2026-11-20 -- fresh-context reviewer (task loop) -- abc1234..\n",
        encoding="utf-8",
    )
    assert _rounds(folder, capsys) == (0, ["passes 0", "last -", "mode first"])


def test_rounds_after_two_passes(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    repo = _repo(tmp_path / "repo")
    folder = _change(repo, "c")
    older = _commit(repo, "change")
    (repo / "a.txt").write_text("a\n", encoding="utf-8")
    newer = _commit(repo, "more")
    (repo / "b.txt").write_text("b\n", encoding="utf-8")
    _commit(repo, "after the passes")

    # One earlier pass: the next is a delta.
    _review(folder, older)
    assert _rounds(folder, capsys) == (
        0,
        ["passes 1", f"last {older}", "mode delta"],
    )

    # Two: the newest section is the first in the file, and the next pass is
    # the capped one.
    _review(folder, newer, older)
    assert _rounds(folder, capsys) == (
        0,
        ["passes 2", f"last {newer}", "mode final"],
    )

    # Three still say final, and the count follows the headings alone.
    _review(folder, newer, newer, older)
    code, lines = _rounds(folder, capsys)
    assert (code, lines[0], lines[2]) == (0, "passes 3", "mode final")


def test_rounds_after_a_rewritten_history(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    repo = _repo(tmp_path / "repo")
    folder = _change(repo, "c")
    _commit(repo, "change")

    # A commit on a branch that was dropped is a commit the repository
    # still knows, and not an ancestor of HEAD.
    _git(repo, "checkout", "-q", "-b", "dropped")
    (repo / "x.txt").write_text("x\n", encoding="utf-8")
    dropped = _commit(repo, "dropped work")
    _git(repo, "checkout", "-q", "main")
    _review(folder, dropped, dropped)
    assert _rounds(folder, capsys) == (
        0,
        ["passes 2", f"last {dropped}", "mode first"],
    )

    # A commit the repository does not know at all counts the same way.
    _review(folder, "0123456789abcdef0123456789abcdef01234567")
    code, lines = _rounds(folder, capsys)
    assert (code, lines[2]) == (0, "mode first")


def test_rounds_reads_strictly(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    repo = _repo(tmp_path / "repo")
    folder = _change(repo, "c")

    # A verify heading that names no commit is malformed, not a pass that
    # is quietly skipped.
    (folder / "review.md").write_text(
        "# Review\n\n## 2026-11-20 -- openspec-verify -- the last commit -- C\n",
        encoding="utf-8",
    )
    assert status.main(["rounds", str(folder)]) == 2
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "malformed openspec-verify heading" in captured.err
    assert "the last commit" in captured.err

    # A heading that ends at `openspec-verify`, as the skill once wrote it,
    # is malformed too, never a pass that goes uncounted.
    (folder / "review.md").write_text(
        "# Review\n\n## 2026-11-20 -- openspec-verify\n", encoding="utf-8"
    )
    assert status.main(["rounds", str(folder)]) == 2
    assert "malformed openspec-verify heading" in capsys.readouterr().err

    # A folder that is not there is a usage error.
    assert status.main(["rounds", str(tmp_path / "absent")]) == 2
    assert "no such folder" in capsys.readouterr().err


def _report(
    root: Path, capsys: pytest.CaptureFixture[str]
) -> tuple[int, list[list[str]], str]:
    code = status.main(["report", "--root", str(root)])
    captured = capsys.readouterr()
    return code, [line.split("\t") for line in captured.out.splitlines()], captured.err


def test_report_states(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    repo = _repo(tmp_path / "repo")
    _change(repo, "a-unfinished", "- [x] 1.1 Done\n- [ ] 1.2 Not yet\n")
    _change(repo, "b-no-tasks", None)
    _change(repo, "c-unverified")
    verified = _change(repo, "d-verified")
    stale = _change(repo, "e-stale")
    # A tasks.md that holds no task is not finished either.
    _change(repo, "f-no-task", "# Tasks\n")
    # The archive and a folder without its marker are not open changes.
    (repo / "openspec/changes/archive/old").mkdir(parents=True)
    (repo / "openspec/changes/archive/old/.openspec.yaml").write_text("x\n")
    (repo / "openspec/changes/no-marker").mkdir()
    tip = _commit(repo, "changes")

    # Verified means a verify section naming the commit HEAD is at; a
    # section for another commit does not count.
    _review(verified, tip)
    _review(stale, "0123456789abcdef0123456789abcdef01234567")
    code, rows, err = _report(repo, capsys)
    assert code == 0
    assert err == ""
    assert rows == [
        ["working tree", "a-unfinished", "unfinished", "openspec-apply"],
        ["working tree", "b-no-tasks", "unfinished", "openspec-apply"],
        ["working tree", "c-unverified", "unverified", "openspec-verify"],
        ["working tree", "d-verified", "unarchived", "openspec-archive"],
        ["working tree", "e-stale", "unverified", "openspec-verify"],
        ["working tree", "f-no-task", "unfinished", "openspec-apply"],
    ]

    # A commit moves HEAD past the one the section names.
    (repo / "later.txt").write_text("later\n", encoding="utf-8")
    _commit(repo, "later")
    assert _report(repo, capsys)[1][3] == [
        "working tree",
        "d-verified",
        "unverified",
        "openspec-verify",
    ]

    # A section whose heading cannot be read names no commit: reported
    # unverified, and the report still exits 0.
    (verified / "review.md").write_text(
        "## 2026-11-20 -- openspec-verify -- soon -- C\n", encoding="utf-8"
    )
    code, rows, err = _report(repo, capsys)
    assert code == 0
    assert rows[3][2] == "unverified"
    # ... and says why on stderr, naming where and which change.
    assert "working tree" in err
    assert "d-verified" in err
    assert "malformed openspec-verify heading" in err


def test_report_other_branch(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    repo = _repo(tmp_path / "repo")

    # The working tree holds nothing open. One branch holds a change with an
    # unticked task, two others a change whose review names an earlier
    # commit than the branch's tip.
    _git(repo, "checkout", "-q", "-b", "feature/x", "main")
    _change(repo, "on-x", "- [ ] 1.1 Not yet\n")
    _commit(repo, "x")
    _git(repo, "checkout", "-q", "-b", "feature/y", "main")
    done = _change(repo, "on-y")
    before = _commit(repo, "y")
    _review(done, before)
    # A commit cannot name itself, so a committed section names an earlier
    # commit and the tip it sits in is not what it verified.
    _commit(repo, "y reviewed")
    _git(repo, "checkout", "-q", "-b", "feature/z", "main")
    reviewed = _change(repo, "on-z")
    _commit(repo, "z")
    _review(reviewed, _git(repo, "rev-parse", "--short", "HEAD"))
    _commit(repo, "z reviewed")
    _git(repo, "checkout", "-q", "main")

    code, rows, err = _report(repo, capsys)
    assert code == 0
    assert err == ""
    assert rows == [
        ["feature/x", "on-x", "unfinished", "openspec-apply"],
        ["feature/y", "on-y", "unverified", "openspec-verify"],
        ["feature/z", "on-z", "unverified", "openspec-verify"],
    ]

    # The checked-out branch is read from the working tree and not listed
    # again as a branch.
    _git(repo, "checkout", "-q", "feature/x")
    rows = _report(repo, capsys)[1]
    assert [row[:2] for row in rows] == [
        ["working tree", "on-x"],
        ["feature/y", "on-y"],
        ["feature/z", "on-z"],
    ]


def test_report_merged_without_archiving(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    repo = _repo(tmp_path / "repo")
    _change(repo, "landed", "- [x] 1.1 Done\n")
    _commit(repo, "a change that reached main")
    origin = tmp_path / "origin.git"
    _git(tmp_path, "init", "-q", "--bare", "-b", "main", str(origin))
    _git(repo, "remote", "add", "origin", str(origin))
    _git(repo, "push", "-q", "origin", "main")

    # The working tree and origin/main both hold it; the report names each.
    code, rows, err = _report(repo, capsys)
    assert code == 0
    assert rows == [
        ["working tree", "landed", "unverified", "openspec-verify"],
        [
            "origin/main",
            "landed",
            "merged without archiving",
            "openspec-archive on a branch from main",
        ],
    ]
    # The report does not fetch, and says its view of origin/main is as last
    # fetched.
    assert "as last fetched" in err

    # Archiving it on a branch leaves the copies on `main` and on
    # origin/main, until the archive merges and is fetched.
    _git(repo, "checkout", "-q", "-b", "archive")
    (repo / "openspec/changes/archive").mkdir(parents=True)
    _git(repo, "mv", "openspec/changes/landed", "openspec/changes/archive/landed")
    _commit(repo, "archive it")
    rows = _report(repo, capsys)[1]
    assert [row[:2] for row in rows] == [["main", "landed"], ["origin/main", "landed"]]

    # A repository without an origin reports nothing from it.
    _git(repo, "remote", "remove", "origin")
    rows, err = _report(repo, capsys)[1:]
    assert [row[:2] for row in rows] == [["main", "landed"]]
    assert err == ""


def test_report_stacked_folder_on_main(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    repo = _repo(tmp_path / "repo")
    _change(repo, "stacked", "- [x] 1.1 Done\n")
    (repo / "openspec/changes/stacked/stack.md").write_text(
        "# Stack\n", encoding="utf-8"
    )
    _change(repo, "plain", "- [x] 1.1 Done\n")
    _commit(repo, "two changes on main, one of them a stack")
    origin = tmp_path / "origin.git"
    _git(tmp_path, "init", "-q", "--bare", "-b", "main", str(origin))
    _git(repo, "remote", "add", "origin", str(origin))
    _git(repo, "push", "-q", "origin", "main")

    # A stacked change's folder stays on origin/main until its top layer
    # lands, so only the folder without a stack.md is merged without archiving.
    rows = _report(repo, capsys)[1]
    assert [row[:3] for row in rows if row[0] == "origin/main"] == [
        ["origin/main", "plain", "merged without archiving"]
    ]


def test_report_nothing_open(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    repo = _repo(tmp_path / "repo")
    # A repository with no change folder, an archive and a folder without
    # its marker hold nothing open.
    (repo / "openspec/changes/archive/old").mkdir(parents=True)
    (repo / "openspec/changes/archive/old/.openspec.yaml").write_text("x\n")
    (repo / "openspec/changes/unmarked").mkdir()
    (repo / "openspec/changes/unmarked/tasks.md").write_text("- [ ] 1.1 x\n")
    _commit(repo, "nothing open")
    assert status.main(["report", "--root", str(repo)]) == 0
    assert capsys.readouterr().out == "No open changes.\n"

    # With no openspec directory at all, the same.
    bare = _repo(tmp_path / "bare")
    assert status.main(["report", "--root", str(bare)]) == 0
    assert capsys.readouterr().out == "No open changes.\n"

    # Without --root the report reads the repository the current directory
    # is in; outside any repository it is a usage error.
    monkeypatch.chdir(repo)
    assert status.main(["report"]) == 0
    assert capsys.readouterr().out == "No open changes.\n"
    monkeypatch.chdir(tmp_path)
    assert status.main(["report"]) == 2
    assert "status:" in capsys.readouterr().err


def test_make_runs_the_report() -> None:
    repo_root = Path(__file__).resolve().parents[3]
    done = subprocess.run(
        ["make", "-n", "openspec-status"],
        cwd=repo_root,
        capture_output=True,
        text=True,
        check=False,
    )
    assert done.returncode == 0, done.stderr
    assert "-m tools.planning.status report" in done.stdout


def test_a_short_commit_names_the_tip_it_prefixes() -> None:
    tip = "0123456789abcdef0123456789abcdef01234567"
    tasks = "- [x] 1.1 Done\n"
    review = PASS_HEADING.format(commit=tip[:7], title="Change")
    assert status.state_of(tasks, review, tip) == "unarchived"
    assert status.state_of(tasks, review, "f" + tip[1:]) == "unverified"
    assert status.state_of(tasks, None, tip) == "unverified"
    assert status.state_of(None, review, tip) == "unfinished"
