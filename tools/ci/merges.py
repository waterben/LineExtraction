"""Choose how a pull request merges: by squash, or by a merge commit.

    python3 -m tools.ci.merges method <n>
    python3 -m tools.ci.merges absorb <n>
    python3 -m tools.ci.merges guard

Run it as a module from the repository, never by its path.

`method` reads pull request `<n>` and the open pull requests through `gh`, and
prints `<method>\\t<reason>`: `merge` when the pull request is a stack's layer
(its branch starts with `stack/`), or when another open pull request is based
on its branch, or holds a commit of its branch (its head or an earlier one);
`squash` otherwise. It exits 0 with
that line on stdout. It exits 2 with a message on stderr where the number is
not a positive integer, `gh` fails, or the pull request is not open. Every
number is checked before any `gh` call.

`absorb` records the squash commit of pull request `<n>`, which was squash-
merged, in the current branch, so the branch cut from that pull request stops
conflicting with it. It merges the squash's first parent normally, then the
squash commit with `-s ours`. It changes nothing and exits 1 where `<n>` is not
merged, the squash commit does not have exactly one parent, the pull request's
head is not an ancestor of `HEAD`, the working tree is not clean, or a file the
squash changed differs between the squash and the head. It exits 1 too where
the first parent's merge conflicts: the person resolves it, commits, runs
`make merge-guard`, and runs `absorb` again. It never pushes.

`guard` checks the merge commit at `HEAD`, a merge of `main` into a branch: every
line the branch added between the merge base of the two parents and the first
parent must still be in its file, as many times as the branch added it. It
prints `<file>: lost: <line>` for each line that is not, and exits 1; it exits 0
where none is lost, and 2 where `HEAD` does not have exactly two parents. Binary
files add no lines to check. A file the branch changed that main renamed
is checked under its new name, and with several merge bases (a criss-cross
merge) a line counts only as many times as every base's diff adds it. It
changes nothing.

Deliberate choices:

- The choice is a pure function, `merge_method`, over the pull request, the
  open ones and a `contains` check. The `gh` and `git` calls sit behind a
  runner, so the tests need no network.
- Another pull request holds a commit of this branch when its head holds the
  head commit (compare `ahead` or `identical`), or when the merge base of the
  two heads is off the base branch: not an ancestor of the base branch's head,
  which the compare of that head with the merge base reads `ahead` or
  `diverged`. A branch cut before the last fix shares that earlier commit only.
- The open pull requests are listed with a limit of 1000: `gh`'s default of 30
  would miss a pull request that builds on this one in a busy repository. A
  list that reaches the limit is refused, since its tail is unknown.
- `absorb` runs git in a directory it is given, through an injected function,
  so the tests run on a repository under `tmp_path`.
- A pull request from a fork has its head branch in the fork, so a branch of
  the same name in this repository is a different branch: the based-on check
  is skipped for it, and the merge-base check still applies. Another pull
  request based on this one still counts, whichever repository it comes from.
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
from collections import Counter
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from functools import reduce
from operator import and_
from pathlib import Path

STACK_PREFIX = "stack/"
SQUASH_REASON = "no open pull request builds on it"
PULL_FIELDS = "number,headRefName,baseRefName,headRefOid,isCrossRepository"
LIST_LIMIT = 1000
USAGE = (
    "usage: python3 -m tools.ci.merges {method,absorb} <pull request number> | guard"
)


# Flags every diff here passes, so the user's git configuration cannot change
# its output: plain text, and paths from the repository's root.
_VIEW_FLAGS = ("--no-color", "--no-relative")


class MergeError(Exception):
    """A failure: the check cannot answer, and the message says why (exit 2)."""


class Refusal(Exception):
    """A refusal to act on the repository, with exit 1.

    A refusal raised before `absorb` merges anything changes nothing. One raised
    after a first-parent merge stopped on a conflict leaves that merge in
    progress, and its message says so.
    """


@dataclass(frozen=True)
class PullRequest:
    """The fields of a pull request the merge method reads."""

    number: int
    head_ref: str
    base_ref: str
    head_sha: str
    cross_repository: bool = False  # the head branch lives in a fork


Runner = Callable[[Sequence[str]], str]
Contains = Callable[[str, PullRequest], bool]
Git = Callable[[Sequence[str]], subprocess.CompletedProcess[str]]


def git_in(root: Path) -> Git:
    """Git run with `root` as its directory; the exit status is the caller's."""

    def git(args: Sequence[str]) -> subprocess.CompletedProcess[str]:
        try:
            return subprocess.run(
                ["git", *args],
                cwd=root,
                check=False,
                capture_output=True,
                text=True,
                errors="surrogateescape",
            )
        except OSError as error:
            raise MergeError(f"cannot run git: {error}") from error

    return git


def run_command(args: Sequence[str]) -> str:
    """Run one command with an argument list and return its standard output."""
    try:
        done = subprocess.run(list(args), check=False, capture_output=True, text=True)
    except OSError as error:
        raise MergeError(f"cannot run {' '.join(args[:2])}: {error}") from error
    if done.returncode != 0:
        detail = done.stderr.strip() or f"exit status {done.returncode}"
        raise MergeError(f"{' '.join(args[:2])} failed: {detail}")
    return done.stdout


def parse_pr_number(text: str) -> int:
    """The pull request number `text` names, which must be a positive integer."""
    if re.fullmatch(r"[0-9]+", text) is None or int(text) < 1:
        raise MergeError(
            f"pull request number must be a positive integer, got {text!r}"
        )
    return int(text)


def merge_method(
    pull: PullRequest,
    open_pulls: Sequence[PullRequest],
    contains: Contains,
) -> tuple[str, str]:
    """The merge method for `pull` and the reason, given the open pull requests."""
    if pull.head_ref.startswith(STACK_PREFIX):
        return "merge", f"branch {pull.head_ref} is a stack's layer"
    others = [other for other in open_pulls if other.number != pull.number]
    if not pull.cross_repository:
        for other in others:
            if other.base_ref == pull.head_ref:
                return (
                    "merge",
                    f"open pull request #{other.number} is based on this branch",
                )
    for other in others:
        if contains(pull.head_sha, other):
            return (
                "merge",
                f"open pull request #{other.number} holds a commit of this branch",
            )
    return "squash", SQUASH_REASON


def _load(text: str, what: str) -> object:
    """The JSON value `text` holds, or a refusal naming `what` it came from."""
    try:
        return json.loads(text)
    except json.JSONDecodeError as error:
        raise MergeError(f"{what} did not print JSON: {error}") from error


def _pull_from(value: object) -> PullRequest:
    """The pull request a `gh --json` object describes; anything else refuses."""
    if not isinstance(value, dict):
        raise MergeError(f"gh printed {value!r} for a pull request, not an object")
    number = value.get("number")
    head = value.get("headRefName")
    base = value.get("baseRefName")
    sha = value.get("headRefOid")
    cross = value.get("isCrossRepository")
    if not (
        isinstance(number, int)
        and isinstance(head, str)
        and isinstance(base, str)
        and isinstance(sha, str)
        and isinstance(cross, bool)
    ):
        raise MergeError(f"gh printed a pull request without its fields: {value!r}")
    return PullRequest(number, head, base, sha, cross)


def read_pull(number: int, run: Runner) -> PullRequest:
    """Read pull request `number`, refusing unless it is open."""
    data = _load(
        run(["gh", "pr", "view", str(number), "--json", f"{PULL_FIELDS},state"]),
        f"gh pr view {number}",
    )
    if isinstance(data, dict) and data.get("state") != "OPEN":
        raise MergeError(
            f"pull request #{number} is not open (its state is {data.get('state')!r})"
        )
    return _pull_from(data)


def read_open_pulls(run: Runner) -> list[PullRequest]:
    """Every open pull request of the repository."""
    rows = _load(
        run(
            [
                "gh",
                "pr",
                "list",
                "--state",
                "open",
                "--limit",
                str(LIST_LIMIT),
                "--json",
                PULL_FIELDS,
            ]
        ),
        "gh pr list",
    )
    if not isinstance(rows, list):
        raise MergeError(f"gh pr list printed {rows!r}, not a list")
    if len(rows) >= LIST_LIMIT:
        raise MergeError(
            f"gh pr list reached its limit of {LIST_LIMIT} pull requests, so the "
            "open ones may be incomplete"
        )
    return [_pull_from(row) for row in rows]


def _compare(run: Runner, base: str, head: str, field: str) -> str:
    """One field of the compare of `base...head`, as `gh api --jq` prints it."""
    return run(
        [
            "gh",
            "api",
            f"repos/{{owner}}/{{repo}}/compare/{base}...{head}",
            "--jq",
            field,
        ]
    ).strip()


def read_base_sha(branch: str, run: Runner) -> str:
    """The head commit of the branch `branch`, which a pull request merges into."""
    sha = run(
        ["gh", "api", f"repos/{{owner}}/{{repo}}/commits/{branch}", "--jq", ".sha"]
    ).strip()
    if not sha:
        raise MergeError(f"gh printed no head commit for branch {branch}")
    return sha


def builds_on_head(run: Runner, base_sha: str) -> Contains:
    """The check of whether another pull request holds a commit of a branch.

    True where the other head holds the branch's head (compare `ahead` or
    `identical`), or where the merge base of the two heads is off the base
    branch: the compare of the base head with that merge base reads `ahead`
    or `diverged`, so the merge base is not an ancestor of the base head.
    """

    def contains(head_sha: str, other: PullRequest) -> bool:
        if _compare(run, head_sha, other.head_sha, ".status") in ("ahead", "identical"):
            return True
        merge_base = _compare(run, head_sha, other.head_sha, ".merge_base_commit.sha")
        if merge_base in ("", "null"):
            return False
        return _compare(run, base_sha, merge_base, ".status") in ("ahead", "diverged")

    return contains


def method_for(number: int, run: Runner) -> tuple[str, str]:
    """The merge method for pull request `number`, read through `run`."""
    pull = read_pull(number, run)
    return merge_method(
        pull,
        read_open_pulls(run),
        builds_on_head(run, read_base_sha(pull.base_ref, run)),
    )


def main(
    argv: Sequence[str] | None = None,
    run: Runner = run_command,
    git: Git | None = None,
) -> int:
    """Run one subcommand; the exit status it returns.

    `git` runs git in the repository; by default, the current directory's.
    """
    args = list(sys.argv[1:] if argv is None else argv)
    try:
        if args == ["guard"]:
            report = guard(git or git_in(Path.cwd()))
            print(
                _printable(
                    "\n".join(report) if report else "kept every line the branch added"
                )
            )
            return 1 if report else 0
        if len(args) != 2 or args[0] not in ("method", "absorb"):
            raise MergeError(USAGE)
        number = parse_pr_number(args[1])
        if args[0] == "method":
            method, reason = method_for(number, run)
            print(f"{method}\t{reason}")
            return 0
        print(absorb(number, run, git or git_in(Path.cwd())))
        return 0
    except Refusal as error:
        print(_printable(f"merges: {error}"), file=sys.stderr)
        return 1
    except MergeError as error:
        print(_printable(f"merges: {error}"), file=sys.stderr)
        return 2


def _git_raw(git: Git, args: Sequence[str]) -> str:
    """The standard output of a git command that must succeed, unstripped."""
    done = git(args)
    if done.returncode != 0:
        detail = done.stderr.strip() or f"exit status {done.returncode}"
        raise MergeError(f"git {' '.join(args[:2])} failed: {detail}")
    return done.stdout


def _git_out(git: Git, args: Sequence[str]) -> str:
    """The standard output of a git command that must succeed."""
    return _git_raw(git, args).strip()


def _is_ancestor(git: Git, commit: str, of: str) -> bool:
    """Whether `commit` is an ancestor of `of` (or is `of`)."""
    return git(["merge-base", "--is-ancestor", commit, of]).returncode == 0


def _blob(git: Git, commit: str, path: str) -> str | None:
    """The blob `path` holds at `commit`, or None where the path is absent."""
    done = git(["rev-parse", "--verify", "--quiet", f"{commit}:{path}"])
    if done.returncode == 0:
        return done.stdout.strip()
    if done.returncode == 1:
        return None
    raise MergeError(f"git rev-parse {commit}:{path} failed: {done.stderr.strip()}")


def read_merge_state(number: int, run: Runner) -> tuple[str, str | None, str]:
    """The state, merge commit and head commit of pull request `number`."""
    data = _load(
        run(
            ["gh", "pr", "view", str(number), "--json", "state,mergeCommit,headRefOid"]
        ),
        f"gh pr view {number}",
    )
    if not isinstance(data, dict):
        raise MergeError(
            f"gh printed {data!r} for pull request #{number}, not an object"
        )
    state = data.get("state")
    merge = data.get("mergeCommit")
    head = data.get("headRefOid")
    oid = merge.get("oid") if isinstance(merge, dict) else None
    if not (isinstance(state, str) and isinstance(head, str)):
        raise MergeError(
            f"gh printed pull request #{number} without its state and head"
        )
    if oid is not None and not isinstance(oid, str):
        raise MergeError(f"gh printed a merge commit for #{number} without an oid")
    return state, oid, head


def absorb(number: int, run: Runner, git: Git) -> str:
    """Record pull request `number`'s squash in the current branch, or refuse.

    The squash's first parent is merged normally first, so the changes main
    gained before the squash come in; then the squash commit is merged with
    `-s ours`, which stands in for the pull request's own changes, the checks
    below having shown the branch already holds them. A rerun where the squash
    is already in the branch changes nothing.
    """
    state, squash, head = read_merge_state(number, run)
    if state != "MERGED" or squash is None:
        raise Refusal(f"pull request #{number} is not merged (its state is {state!r})")
    if git(["cat-file", "-e", f"{squash}^{{commit}}"]).returncode != 0:
        raise Refusal(
            f"the squash commit {squash} of #{number} is not in this clone; run "
            "`git fetch origin` and run this again"
        )
    if _is_ancestor(git, squash, "HEAD"):
        return (
            f"already absorbed: the squash {squash} of #{number} is in this branch; "
            "nothing changed"
        )
    parents = _git_out(git, ["rev-list", "--parents", "-n", "1", squash]).split()
    if len(parents) != 2:
        raise Refusal(
            f"the squash commit {squash} of #{number} has {len(parents) - 1} "
            "parents, not one"
        )
    first = parents[1]
    if not _is_ancestor(git, head, "HEAD"):
        raise Refusal(f"the head commit {head} of #{number} is not in this branch")
    if _git_out(git, ["status", "--porcelain"]):
        raise Refusal("the working tree is not clean: commit or stash it first")
    names = git(
        [
            "diff",
            "--name-only",
            "--no-renames",
            "-z",
            *_VIEW_FLAGS,
            f"{squash}^",
            squash,
        ]
    )
    if names.returncode != 0:
        raise MergeError(f"git diff --name-only failed: {names.stderr.strip()}")
    paths = names.stdout.split("\0")
    if paths and paths[-1] == "":
        paths.pop()
    for path in paths:
        if _blob(git, squash, path) != _blob(git, head, path):
            raise Refusal(
                f"{path} differs between the squash {squash} of #{number} and its "
                f"head {head}"
            )
    first_merged = False
    if not _is_ancestor(git, first, "HEAD"):
        merged = git(["merge", "--no-edit", first])
        if merged.returncode != 0:
            detail = (merged.stdout + merged.stderr).strip()
            raise Refusal(
                f"merging the squash's first parent {first} stopped: {detail}. The "
                "merge is left in progress: resolve it, commit, run `make merge-guard`, "
                f"and run `make absorb-squash PR={number}` again"
            )
        first_merged = True
    _git_out(
        git,
        [
            "merge",
            "-s",
            "ours",
            "--no-edit",
            "-m",
            f"Absorb the squash of #{number}",
            squash,
        ],
    )
    message = f"absorbed the squash {squash} of #{number}"
    if first_merged:
        message += f"; merged its first parent {first} first"
    return message


def lost_lines(
    added: Mapping[str, Sequence[str]],
    merged: Mapping[str, Sequence[str]],
) -> dict[str, list[str]]:
    """The lines the branch added that the merged files lack, per file.

    `added` maps each file to the lines the branch added to it, and `merged` to
    the lines the merged file holds. A line is lost each time the merged file
    holds fewer copies of it than the branch added; a file `merged` does not
    name holds nothing. Only the files that lose a line appear in the result.
    """
    lost: dict[str, list[str]] = {}
    for path, lines in added.items():
        held = Counter(merged.get(path, ()))
        gone: list[str] = []
        for line in lines:
            if held[line] > 0:
                held[line] -= 1
            else:
                gone.append(line)
        if gone:
            lost[path] = gone
    return lost


def _lines(text: str) -> list[str]:
    """The lines of `text`, split on newlines as git splits them."""
    lines = text.split("\n")
    if lines[-1] == "":
        lines.pop()
    return lines


def _added_lines(patch: str) -> list[str]:
    """The lines a one-file patch without context adds, hunk by hunk.

    A `diff --git` line starts a new file's patch, so the header before each
    hunk is skipped and a `+++` header is never taken for an added line. A
    binary file, or a type change, has no hunk and adds none.
    """
    added: list[str] = []
    in_hunk = False
    for line in patch.split("\n"):
        if line.startswith("diff --git "):
            in_hunk = False
        elif line.startswith("@@"):
            in_hunk = True
        elif in_hunk and line.startswith("+"):
            added.append(line[1:])
    return added


def shared_lines(
    per_base: Sequence[Mapping[str, Sequence[str]]],
) -> dict[str, list[str]]:
    """The lines the branch added in every merge base's diff, per file.

    `per_base` holds, for each merge base, the lines the branch added to each
    file since that base. A criss-cross merge has several bases: a line counts
    as the branch's own only as many times as every base's diff adds it, the
    fewest copies across the bases. Lines keep the order of the first base.
    """
    if not per_base:
        return {}
    shared: dict[str, list[str]] = {}
    for path in dict.fromkeys(path for added in per_base for path in added):
        common: Counter[str] = reduce(
            and_, (Counter(added.get(path, ())) for added in per_base)
        )
        kept: list[str] = []
        for line in per_base[0].get(path, ()):
            if common[line] > 0:
                common[line] -= 1
                kept.append(line)
        if kept:
            shared[path] = kept
    return shared


def _renamed_by(git: Git, base: str, main: str) -> dict[str, str]:
    """Where main moved each file it renamed since `base`: old path to new path."""
    listing = _git_raw(
        git,
        [
            "diff",
            "-M",
            "--name-status",
            "-z",
            *_VIEW_FLAGS,
            "--ignore-submodules",
            base,
            main,
        ],
    )
    tokens = [token for token in listing.split("\0") if token]
    renamed: dict[str, str] = {}
    index = 0
    while index < len(tokens):
        status = tokens[index]
        if status.startswith(("R", "C")):  # a rename or copy names two paths
            old, new = tokens[index + 1], tokens[index + 2]
            if status.startswith("R"):
                renamed[old] = new
            index += 3
        else:
            index += 2
    return renamed


def _added_since(
    git: Git, base: str, branch: str, renamed: Mapping[str, str]
) -> dict[str, list[str]]:
    """The lines the branch added since `base`, per file, under the name `HEAD` has.

    Each file is diffed alone, as a literal pathspec, so no file name is parsed
    out of a patch. A file main renamed is keyed by its new name.
    """
    names = _git_raw(
        git,
        [
            "diff",
            "--name-only",
            "--no-renames",
            "-z",
            *_VIEW_FLAGS,
            "--ignore-submodules",
            base,
            branch,
        ],
    )
    added: dict[str, list[str]] = {}
    for path in (name for name in names.split("\0") if name):
        patch = _git_raw(
            git,
            [
                "--literal-pathspecs",
                "diff",
                "--unified=0",
                "--no-renames",
                "--no-ext-diff",
                "--no-textconv",
                *_VIEW_FLAGS,
                "--ignore-submodules",
                base,
                branch,
                "--",
                path,
            ],
        )
        lines = _added_lines(patch)
        if lines:
            added.setdefault(renamed.get(path, path), []).extend(lines)
    return added


def guard(git: Git) -> list[str]:
    """A report line for each line the branch added that `HEAD`'s merge lost.

    The branch's side is the first parent; its lines are those added since each
    merge base of the two parents, kept to the fewest copies across the bases
    (`shared_lines`). A file main renamed is checked under its new name. A
    submodule or other non-file entry holds no lines to keep, so it is not
    checked; a file `HEAD` no longer has keeps none of its lines.
    """
    parents = _git_out(git, ["rev-list", "--parents", "-n", "1", "HEAD"]).split()
    if len(parents) != 3:
        raise MergeError(
            f"HEAD is not a merge commit: it has {len(parents) - 1} parents, not two"
        )
    first, second = parents[1], parents[2]
    bases = _git_raw(git, ["merge-base", "--all", first, second]).split()
    added = shared_lines(
        [
            _added_since(git, base, first, _renamed_by(git, base, second))
            for base in bases
        ]
    )
    merged: dict[str, list[str]] = {}
    checked: dict[str, list[str]] = {}
    for path, lines in added.items():
        blob = _blob(git, "HEAD", path)
        if blob is not None and _git_out(git, ["cat-file", "-t", blob]) != "blob":
            continue
        if blob is None:
            merged[path] = []
        else:
            merged[path] = _lines(_git_raw(git, ["cat-file", "blob", blob]))
        checked[path] = lines
    return [
        f"{path}: lost: {line}"
        for path, lines in lost_lines(checked, merged).items()
        for line in lines
    ]


def _printable(text: str) -> str:
    """`text` with bytes that are not UTF-8 shown as escapes, so it prints anywhere."""
    return text.encode("utf-8", "surrogateescape").decode("utf-8", "backslashreplace")


if __name__ == "__main__":
    raise SystemExit(main())
