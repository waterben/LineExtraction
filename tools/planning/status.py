"""Where a change's verification stands, and which changes are left open.

`openspec-verify` stops after a fixed number of passes, so it counts its own
earlier passes from the `review.md` of the change it checks, and a session
that starts new work wants to know what an earlier one left unfinished,
unverified or unarchived. Both read git and the files on disk alone.

    uv run python -m tools.planning.status rounds <folder>
    uv run python -m tools.planning.status report [--root <repository>]

`rounds` counts the `openspec-verify` sections in `<folder>/review.md`, each
headed `## <YYYY-MM-DD> -- openspec-verify -- <commit> -- ...` with the
commit it checked, newest first in the file, and prints three lines:
`passes <n>`, `last <commit>` (`-` with none) and `mode <mode>`. The mode is
`first` with no earlier pass or where the last verified commit is not an
ancestor of `HEAD` (a rewritten history, or a commit the repository does not
know), `delta` with one earlier pass and `final` with two or more. A section
heading that names no commit as hexadecimal is malformed and fails the
command.

`report` prints one tab-separated line per change found under
`openspec/changes/` (the archive aside): where it was found -- `working
tree`, a local branch other than the checked-out one, or `origin/main` as
last fetched -- the change's name, its state and the next step. A change is
`unfinished` where `tasks.md` is missing or holds an unticked task or none
at all, `unverified` where every task is ticked and no `openspec-verify`
section names that tree's commit, `unarchived` where one does, and, found on
`origin/main`, `merged without archiving`, except a folder holding a
`stack.md`, which a stacked change leaves there until its top layer lands.
A section that cannot be read names no commit, so a change whose
`review.md` holds one is `unverified`. It prints `No open changes.` where
it finds none, and a note on stderr that `origin/main` is as last fetched
where it reported one. It never fetches, never writes and exits 0 whatever
it finds.

A usage error, a folder that does not exist or a malformed section heading
in `rounds`, and a `--root` that is not a repository, exit 2.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

CHANGES = "openspec/changes"
MARKER = ".openspec.yaml"
TASKS = "tasks.md"
REVIEW = "review.md"
ARCHIVE = "archive"
ORIGIN_MAIN = "origin/main"

_VERIFY_HEADING = re.compile(r"^## \d{4}-\d{2}-\d{2} -- openspec-verify(?:\s*$| -- )")
_VERIFY_COMMIT = re.compile(
    r"^## \d{4}-\d{2}-\d{2} -- openspec-verify -- ([0-9a-f]{7,40})(?: -- .*)?\s*$"
)
_UNTICKED = re.compile(r"^\s*- \[ \] ", re.MULTILINE)
_TASK = re.compile(r"^\s*- \[[ xX]\] ", re.MULTILINE)

NEXT_STEPS = {
    "unfinished": "openspec-apply",
    "unverified": "openspec-verify",
    "unarchived": "openspec-archive",
    "merged without archiving": "openspec-archive on a branch from main",
}


@dataclass(frozen=True)
class Finding:
    """One change found open: where, its name, its state and the next step."""

    where: str
    change: str
    state: str
    # Why the state may be less than it seems: a verify heading the report
    # could not read. Empty where there is nothing to say.
    note: str = ""

    @property
    def next_step(self) -> str:
        return NEXT_STEPS[self.state]


def _git(repo: Path, *args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["git", "-C", str(repo), *args], capture_output=True, text=True, check=False
    )


def _git_out(repo: Path, *args: str) -> str:
    done = _git(repo, *args)
    if done.returncode != 0:
        raise ValueError(f"git {' '.join(args)}: {done.stderr.strip()}")
    return done.stdout.strip()


def verify_commits(text: str) -> list[str]:
    """The commit each `openspec-verify` heading names, in file order.

    A heading that opens a verify section but names no hexadecimal commit is
    malformed and raises, naming the heading.
    """
    commits: list[str] = []
    for line in text.splitlines():
        if not _VERIFY_HEADING.match(line):
            continue
        match = _VERIFY_COMMIT.match(line)
        if not match:
            raise ValueError(
                f"{REVIEW}: malformed openspec-verify heading {line!r}: expected "
                "'## <date> -- openspec-verify -- <commit> -- ...' with a "
                "hexadecimal commit of 7 to 40 digits"
            )
        commits.append(match.group(1))
    return commits


def rounds(folder: Path) -> tuple[int, str | None, str]:
    """The verify passes a change folder's review.md records: their count, the
    newest one's commit and the mode of the next pass."""
    review = folder / REVIEW
    commits = (
        verify_commits(review.read_text(encoding="utf-8")) if review.is_file() else []
    )
    if not commits:
        return 0, None, "first"
    last = commits[0]
    ancestor = _git(folder, "merge-base", "--is-ancestor", last, "HEAD")
    if ancestor.returncode != 0:
        return len(commits), last, "first"
    return len(commits), last, "delta" if len(commits) == 1 else "final"


def state_of(tasks: str | None, review: str | None, tip: str | None) -> str:
    """The state of an open change from its tasks.md and review.md texts (None
    where the file is missing) and the commit of the tree they were read from."""
    if tasks is None or _UNTICKED.search(tasks) or not _TASK.search(tasks):
        return "unfinished"
    if tip is not None and review is not None:
        try:
            commits = verify_commits(review)
        except ValueError:
            commits = []
        if any(tip.startswith(commit) for commit in commits):
            return "unarchived"
    return "unverified"


def review_problem(review: str | None) -> str:
    """The reason a review.md's verify headings cannot be read, or ''."""
    if review is None:
        return ""
    try:
        verify_commits(review)
    except ValueError as error:
        return str(error)
    return ""


def _disk_changes(root: Path) -> list[str]:
    base = root / CHANGES
    if not base.is_dir():
        return []
    return sorted(
        entry.name
        for entry in base.iterdir()
        if entry.is_dir() and entry.name != ARCHIVE and (entry / MARKER).is_file()
    )


def _read(path: Path) -> str | None:
    return path.read_text(encoding="utf-8") if path.is_file() else None


def _tree_changes(root: Path, ref: str) -> list[str]:
    listing = _git_out(
        root, "ls-tree", "-r", "--full-tree", "--name-only", ref, "--", CHANGES + "/"
    )
    names: set[str] = set()
    for path in listing.splitlines():
        parts = path.split("/")
        # openspec/changes/<name>/.openspec.yaml
        if len(parts) == 4 and parts[3] == MARKER and parts[2] != ARCHIVE:
            names.add(parts[2])
    return sorted(names)


def _show(root: Path, ref: str, path: str) -> str | None:
    done = _git(root, "show", f"{ref}:{path}")
    return done.stdout if done.returncode == 0 else None


def _head(root: Path) -> str | None:
    done = _git(root, "rev-parse", "--verify", "-q", "HEAD")
    return done.stdout.strip() if done.returncode == 0 else None


def report(root: Path) -> list[Finding]:
    """Every open change in the working tree, on each local branch but the
    checked-out one, and on origin/main as last fetched."""
    findings: list[Finding] = []
    head = _head(root)
    for name in _disk_changes(root):
        folder = root / CHANGES / name
        review = _read(folder / REVIEW)
        state = state_of(_read(folder / TASKS), review, head)
        findings.append(Finding("working tree", name, state, review_problem(review)))

    current = _git(root, "symbolic-ref", "--short", "-q", "HEAD").stdout.strip()
    branches = _git_out(
        root, "for-each-ref", "--format=%(refname:short) %(objectname)", "refs/heads"
    )
    for row in branches.splitlines():
        branch, _, tip = row.rpartition(" ")
        if branch == current:
            continue
        for name in _tree_changes(root, tip):
            base = f"{CHANGES}/{name}"
            review = _show(root, tip, f"{base}/{REVIEW}")
            state = state_of(_show(root, tip, f"{base}/{TASKS}"), review, tip)
            findings.append(Finding(branch, name, state, review_problem(review)))

    if _git(root, "rev-parse", "--verify", "-q", f"refs/remotes/{ORIGIN_MAIN}").stdout:
        findings.extend(
            Finding(ORIGIN_MAIN, name, "merged without archiving")
            for name in _tree_changes(root, f"refs/remotes/{ORIGIN_MAIN}")
            if _show(root, f"refs/remotes/{ORIGIN_MAIN}", f"{CHANGES}/{name}/stack.md")
            is None
        )
    return findings


def _toplevel() -> Path:
    return Path(_git_out(Path.cwd(), "rev-parse", "--show-toplevel"))


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="status",
        description="Verify passes of a change, and the changes left open.",
    )
    sub = parser.add_subparsers(dest="command", required=True)
    rnd = sub.add_parser("rounds", help="count a change's verify passes")
    rnd.add_argument("folder", type=Path, help="the change folder")
    rep = sub.add_parser("report", help="list every change left open")
    rep.add_argument(
        "--root",
        type=Path,
        default=None,
        help="the repository (default: the one containing the current directory)",
    )
    args = parser.parse_args(argv)
    try:
        if args.command == "rounds":
            if not args.folder.is_dir():
                raise ValueError(f"{args.folder}: no such folder")
            passes, last, mode = rounds(args.folder)
            print(f"passes {passes}")
            print(f"last {last or '-'}")
            print(f"mode {mode}")
            return 0
        root = args.root if args.root is not None else _toplevel()
        if not root.is_dir():
            raise ValueError(f"{root}: no such folder")
        findings = report(root)
    except (ValueError, OSError) as error:
        print(f"status: {error}", file=sys.stderr)
        return 2
    if not findings:
        print("No open changes.")
        return 0
    for finding in findings:
        print(
            f"{finding.where}\t{finding.change}\t{finding.state}\t{finding.next_step}"
        )
    for finding in findings:
        if finding.note:
            print(
                f"status: {finding.where}: {finding.change}: {finding.note}",
                file=sys.stderr,
            )
    if any(finding.where == ORIGIN_MAIN for finding in findings):
        print(f"status: {ORIGIN_MAIN} is as last fetched", file=sys.stderr)
    return 0


if __name__ == "__main__":  # pragma: no cover - CLI entry point
    raise SystemExit(main())
