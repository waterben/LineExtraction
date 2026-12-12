"""The review budget of an OpenSpec change, and the layers its cuts make.

A change that outgrows one pull request is cut into layers, each a pull
request of its own based on the layer below. This module measures how much
a reviewer has to read since the last cut, so the task loop knows when to
cut, and lists the layers the recorded cuts make:

    uv run python -m tools.planning.stack budget <folder> \\
        [--base-branch main] [--warn 2500] [--cut 5000] [--exclude <pattern>]...
    uv run python -m tools.planning.stack layers <folder> --head <branch> \\
        [--base-branch main]

`budget` prints `<lines><TAB><status>`. The lines are the reviewable lines
`git diff --numstat --no-renames <base> HEAD` reports -- added plus
deleted, a binary file counting none -- leaving out the change folders under
`openspec/changes/`, every path inside a directory named `fixture`,
`fixtures` or `testdata`, and every path matching one of the review-budget
exclusions: `REVIEW_EXCLUSIONS` below -- by default `uv.lock`,
`package-lock.json`, `pnpm-lock.yaml`, `MODULE.bazel.lock` and
`requirements_lock.txt`, unless the project edits it -- plus each
`--exclude <pattern>` given. A
pattern without a `/` matches a file name in any directory; one with a `/`
matches the whole repository-relative path, `fnmatch` style, so
`tests/golden/*` covers that directory at any depth. Generated and recorded
files are left out because a reviewer does not read a lockfile, a fixture or
a golden line by line, and a re-baseline would otherwise spend most of a
layer's budget on output nobody reads. The status is `ok` below the warning
threshold, `warn` from it, `cut` from the cut threshold.

The base is the merge base of `HEAD` with `--base-branch` -- its
remote-tracking branch `origin/<name>` where that exists, since a clone's
local branch can be stale or absent, else the local branch -- until the
change records a cut in `stack.md`, one line per cut:

    - L<n> <commit> -- after <WP-NNN or the wave's work packages> -- <lines> reviewable lines

Every `- ` line must be a cut line; a heading or a blank line is ignored.
After a cut the base is the later of the cut and the merge base, so lines
merged in from the base branch count nothing (see `budget_base`).

`layers` prints one row per layer, `<name><TAB><branch><TAB><commit><TAB><base>`:
`L<n>`, `stack/<change>/L<n>` and the cut's full commit for each cut, the
first based on the base branch and each later one on the layer below, then
a last row for the top layer -- `--head` ending at `HEAD`.

A folder that is not an OpenSpec change, a malformed or out-of-order cut
line, a commit that is not an ancestor of `HEAD` or not after the previous
cut's, a missing base branch and a missing merge base are each reported on
stderr with exit 2.
"""

from __future__ import annotations

import argparse
import fnmatch
import re
import subprocess
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

DEFAULT_WARN = 2500
DEFAULT_CUT = 5000

# The review-budget exclusions a project configures: the generated and
# recorded files a reviewer does not read line by line. A pattern without a
# `/` matches a file name in any directory, one with a `/` the whole path.
# The default is every lockfile the template ships; add the project's own
# lockfiles, goldens and recorded data here, so every run of the task loop
# leaves them out without a flag.
REVIEW_EXCLUSIONS: tuple[str, ...] = (
    "uv.lock",
    "package-lock.json",
    "pnpm-lock.yaml",
    "MODULE.bazel.lock",
    "requirements_lock.txt",
)

# Always left out, whatever the project configures: a change's own planning
# folder, and every fixture directory.
EXCLUDED_PREFIXES = ("openspec/changes/",)
EXCLUDED_DIRS = frozenset({"fixture", "fixtures", "testdata"})

CUT_RE = re.compile(
    r"^- L(?P<n>[1-9]\d*) (?P<sha>[0-9a-f]{4,40}) -- after (?P<after>\S.*?)"
    r" -- (?P<lines>\d+) reviewable lines$"
)

STACK_FILE = "stack.md"


@dataclass(frozen=True)
class Cut:
    """One recorded cut: the `stack.md` line it came from, its layer number
    and the commit the layer ends at."""

    line: int
    number: int
    commit: str


class StackError(Exception):
    """A refusal the command line reports on stderr and exits 2 for."""


def _git(repo: Path, *args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["git", "-C", str(repo), *args], capture_output=True, text=True, check=False
    )


def _git_out(repo: Path, *args: str) -> str:
    done = _git(repo, *args)
    if done.returncode != 0:
        raise StackError(f"git {' '.join(args)}: {done.stderr.strip()}")
    return done.stdout.strip()


def reviewable(path: str, exclusions: Sequence[str] = REVIEW_EXCLUSIONS) -> bool:
    """Whether a changed path counts toward the review budget, given the
    review-budget `exclusions` (see the module docstring)."""
    if path.startswith(EXCLUDED_PREFIXES):
        return False
    *directories, name = path.split("/")
    if EXCLUDED_DIRS.intersection(directories):
        return False
    return not any(
        fnmatch.fnmatchcase(path if "/" in pattern else name, pattern)
        for pattern in exclusions
    )


def reviewable_lines(
    repo: Path, base: str, exclusions: Sequence[str] = REVIEW_EXCLUSIONS
) -> int:
    """The reviewable lines between `base` -- a commit or a tree -- and HEAD."""
    out = _git_out(repo, "diff", "--numstat", "--no-renames", "-z", base, "HEAD")
    total = 0
    for entry in filter(None, out.split("\0")):
        added, deleted, path = entry.split("\t", 2)
        if added.isdecimal() and deleted.isdecimal() and reviewable(path, exclusions):
            total += int(added) + int(deleted)
    return total


def status(lines: int, warn: int, cut: int) -> str:
    if lines >= cut:
        return "cut"
    return "warn" if lines >= warn else "ok"


def cut_lines(text: str) -> list[Cut]:
    """The cuts a `stack.md` records, in file order. A line that starts
    `- ` and does not match the format, or whose layer is not the next
    number counting from 1, is a refusal."""
    cuts: list[Cut] = []
    for number, line in enumerate(text.splitlines(), start=1):
        if not line.startswith("- "):
            continue
        match = CUT_RE.match(line)
        if not match:
            raise StackError(f"{STACK_FILE} line {number}: malformed cut line: {line}")
        layer = int(match.group("n"))
        if layer != len(cuts) + 1:
            raise StackError(
                f"{STACK_FILE} line {number}: layer out of order: expected "
                f"L{len(cuts) + 1}, found L{layer}"
            )
        cuts.append(Cut(number, layer, match.group("sha")))
    return cuts


def change_folder(folder: Path) -> Path:
    if not (folder / ".openspec.yaml").is_file():
        raise StackError(f"{folder} is not an OpenSpec change (no .openspec.yaml)")
    return folder


def _stack_text(folder: Path) -> str:
    path = folder / STACK_FILE
    return path.read_text(encoding="utf-8") if path.is_file() else ""


def _resolve(folder: Path, cut: Cut) -> str:
    done = _git(folder, "rev-parse", "--verify", "--quiet", f"{cut.commit}^{{commit}}")
    if done.returncode != 0:
        raise StackError(f"{STACK_FILE} line {cut.line}: unknown commit {cut.commit}")
    return done.stdout.strip()


def _is_ancestor(repo: Path, older: str, newer: str) -> bool:
    return _git(repo, "merge-base", "--is-ancestor", older, newer).returncode == 0


def _resolve_on_branch(folder: Path, cut: Cut, tip: str) -> str:
    """The full commit of a cut, refusing one that is not an ancestor of
    the tip: a cut names a commit of this branch."""
    full = _resolve(folder, cut)
    if not _is_ancestor(folder, full, tip):
        raise StackError(
            f"{STACK_FILE} line {cut.line}: commit {cut.commit} is not an "
            "ancestor of HEAD"
        )
    return full


def _base_ref(folder: Path, base_branch: str) -> str:
    """`origin/<branch>` where that remote-tracking branch exists, else the
    local branch: a clone's local branch can be stale or absent."""
    remote = f"origin/{base_branch}"
    found = _git(folder, "rev-parse", "--verify", "--quiet", f"refs/remotes/{remote}")
    return remote if found.returncode == 0 else base_branch


def _merge_base(folder: Path, base_branch: str) -> str:
    ref = _base_ref(folder, base_branch)
    if _git(folder, "rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}").returncode:
        raise StackError(f"base branch {ref} not found; name it with --base-branch")
    done = _git(folder, "merge-base", "HEAD", ref)
    if done.returncode != 0:
        raise StackError(
            f"no merge base between HEAD and {ref} (shallow clone? fetch more history)"
        )
    return done.stdout.strip()


def budget_base(folder: Path, base_branch: str) -> tuple[str, str | None]:
    """What the budget counts from, and a note for stderr where it had to
    fall back.

    Before the first cut that is the merge base. After one it is the later
    of the last cut and the merge base, so lines merged in from the base
    branch count nothing: the merge base once the cut has reached the base
    branch, the cut where the base branch was not merged in since, and
    otherwise the tree the cut merges to with the merge base -- the branch
    as it would stand had it done no work since the cut.

    That tree is the base only where the merge is clean. A conflicting
    merge prints a tree too, but one that holds the conflict rather than
    either side, so what it charges the branch is neither: measured on a
    file both sides rewrote, counting from it gave 919 lines of a 947-line
    base-branch rewrite the branch had resolved away. A conflict therefore
    falls back to the cut, as `git merge-tree` producing no tree at all
    does -- in an old Git, say. Either way the lines the base branch
    brought in are counted and the note says so, which is what keeps the
    run from acting on the number as a cut."""
    merge_base = _merge_base(folder, base_branch)
    cuts = cut_lines(_stack_text(folder))
    if not cuts:
        return merge_base, None
    last = _resolve_on_branch(folder, cuts[-1], _git_out(folder, "rev-parse", "HEAD"))
    if _is_ancestor(folder, last, merge_base):
        return merge_base, None
    if _is_ancestor(folder, merge_base, last):
        return last, None
    merged = _git(folder, "merge-tree", "--write-tree", last, merge_base)
    tree = merged.stdout.split()[0] if merged.stdout.split() else ""
    if merged.returncode == 0 and tree:
        return tree, None
    # Exit 1 is a conflict. merge-tree still prints a tree, but it holds the
    # conflict rather than either side, so it is no measure of the branch:
    # the cut is the base instead, with the note the no-tree case gets.
    why = (
        "conflicted" if merged.returncode == 1 else (merged.stderr.strip() or "no tree")
    )
    return last, (
        f"merging the last cut {cuts[-1].commit} with the merge base "
        f"{merge_base[:10]} did not succeed ({why}); "
        "counting from the cut, so lines merged in from the base branch count"
    )


def budget(
    folder: Path,
    base_branch: str = "main",
    warn: int = DEFAULT_WARN,
    cut: int = DEFAULT_CUT,
    extra_exclusions: Sequence[str] = (),
) -> tuple[int, str, str | None]:
    """The reviewable lines since the base, the status, and the note where
    the base had to fall back to the last cut. `extra_exclusions` add to
    `REVIEW_EXCLUSIONS`."""
    change_folder(folder)
    if warn > cut:
        raise StackError(f"--warn {warn} is above --cut {cut}")
    base, note = budget_base(folder, base_branch)
    lines = reviewable_lines(folder, base, (*REVIEW_EXCLUSIONS, *extra_exclusions))
    return lines, status(lines, warn, cut), note


def _checked_out_branch(folder: Path) -> str:
    done = _git(folder, "symbolic-ref", "--short", "HEAD")
    if done.returncode != 0:
        raise StackError("HEAD is detached; check out the branch --head names")
    return done.stdout.strip()


def layers(folder: Path, head: str, base_branch: str = "main") -> list[tuple[str, ...]]:
    """One `(name, branch, commit, base)` row per layer, bottom first: a row
    for each recorded cut, then the top layer -- the change branch at
    `HEAD`."""
    change_folder(folder)
    checkout = _checked_out_branch(folder)
    if checkout != head:
        raise StackError(
            f"--head {head} is not the checked-out branch ({checkout}); "
            "layers reads HEAD and the working tree"
        )
    change = folder.resolve().name
    tip = _git_out(folder, "rev-parse", "HEAD")
    rows: list[tuple[str, ...]] = []
    below_branch, below_commit = base_branch, None
    for cut in cut_lines(_stack_text(folder)):
        full = _resolve_on_branch(folder, cut, tip)
        if below_commit and (
            full == below_commit or not _is_ancestor(folder, below_commit, full)
        ):
            raise StackError(
                f"{STACK_FILE} line {cut.line}: commit {cut.commit} is not "
                "after the previous cut's"
            )
        branch = f"stack/{change}/L{cut.number}"
        rows.append((f"L{cut.number}", branch, full, below_branch))
        below_branch, below_commit = branch, full
    rows.append((f"L{len(rows) + 1}", head, tip, below_branch))
    return rows


def _positive(value: str) -> int:
    if not value.isdecimal() or int(value) < 1:
        raise argparse.ArgumentTypeError(f"{value}: expected a positive integer")
    return int(value)


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="stack", description="The review budget of a change, and its layers."
    )
    commands = parser.add_subparsers(dest="command", required=True)
    lines = commands.add_parser("budget", help="reviewable lines since the base")
    lines.add_argument("folder", type=Path)
    lines.add_argument("--base-branch", default="main")
    lines.add_argument("--warn", type=_positive, default=DEFAULT_WARN)
    lines.add_argument("--cut", type=_positive, default=DEFAULT_CUT)
    lines.add_argument(
        "--exclude",
        action="append",
        default=[],
        metavar="PATTERN",
        help="a further review-budget exclusion (repeatable)",
    )
    rows = commands.add_parser("layers", help="the layers the recorded cuts make")
    rows.add_argument("folder", type=Path)
    rows.add_argument("--head", required=True)
    rows.add_argument("--base-branch", default="main")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        if args.command == "layers":
            for row in layers(args.folder, args.head, args.base_branch):
                print("\t".join(row))
            return 0
        lines, state, note = budget(
            args.folder, args.base_branch, args.warn, args.cut, args.exclude
        )
        if note:
            print(f"stack: {note}", file=sys.stderr)
    except StackError as error:
        print(f"stack: {error}", file=sys.stderr)
        return 2
    print(f"{lines}\t{state}")
    return 0


if __name__ == "__main__":  # pragma: no cover - CLI entry point
    raise SystemExit(main())
