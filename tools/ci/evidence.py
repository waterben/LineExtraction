"""Record which make targets passed on which tree, for the commit that follows.

    python3 -m tools.ci.evidence verify [TARGET...]
    python3 -m tools.ci.evidence trailer
    python3 -m tools.ci.evidence record
    python3 -m tools.ci.evidence covers

Run it as a module from the repository, never by its path: it imports
`tools.ci.proof`, `tools.ci.scope` and `tools.ci.workflows`.

`verify` runs each target with `make <target>`, one process per target, in the
order given -- by default every leaf of the gate's steps, then the targets of
every slow job the branch reaches -- and records every target that passed, with
the tree they passed on. A target this machine cannot
run is not run, and is recorded only if an earlier run passed it on this same
tree. The record is one JSON object,
`{"tree": "<tree id>", "targets": ["lint-py", ...]}`. A run on the tree the
record names adds to it; a run on any other tree replaces it.

Deliberate choices:

- The proof names leaves, never the gate's aggregates. `lint`, `test` and the
  rest run whatever the repository lists, so an aggregate hides which
  toolchain it needs: a machine without one could prove none of it, and a
  proof of the aggregate would claim checks that never ran. The leaves are the
  Makefile's own lists, read by `make -s ci-steps` (one line per step,
  `<step> <leaf>...`: `agents`, `lint`, `format`, `typecheck`, `test` and
  `build`), so a module that adds a leaf adds it here too. Given an aggregate
  (`lint`, `format-check`, `typecheck`, `test` or `build`), `verify` expands
  it into that step's leaves, and `check`, the full gate, into every step's;
  any other name is a leaf as given. An expansion that is empty, such as
  `build` where nothing is built, verifies nothing: the command says so, exits
  0 and leaves the record as it was. The format of `make -s ci-steps` is
  `tools.ci.proof`'s, and a line that is not exactly it is a refusal. The gate
  compares steps as leaves too, so a partial proof still saves the leaves it
  covers. A leaf in two steps, such as `agents-check`, runs and is recorded
  once.
- With no target given, `verify` also runs the targets of the slow jobs, the
  jobs of `ci.yml` beside the gate that `.github/ci.toml`'s `[jobs.<name>]`
  tables name, that CI would run for the branch: the ones
  `tools.ci.scope.plan_jobs` names for a ready pull request with no label and no
  proof, over the files the index changes against the merge base of
  `origin/main` and `HEAD` (both names of a rename). The job table is read from
  the tree, and a malformed one is a refusal before anything runs. The jobs'
  targets come after the gate's leaves, in the table's order, each run once.
  When `origin/main` does not resolve or shares no merge base with `HEAD`, the
  command says so on stderr and verifies the gate's leaves alone: CI runs the
  slow jobs a local run did not prove. Named targets add no slow job.

- `verify` narrows the targets in `NARROWED` -- the per-file linters,
  `typecheck-cpp` and `test-cpp` -- to the files the index changes against the
  merge base of `origin/main` and `HEAD`, exactly as CI's gate narrows them for
  a ready pull request (`narrowed_files`): it sets `CHANGED_FILES` for those
  targets alone, and leaves them on the whole tree when there is no merge base
  or the plan would not narrow the changes. A proof of one therefore says what
  CI's own pass would say, that the changes check clean on a base that did.
  Every other target runs on the whole tree, and a `CHANGED_FILES` the caller
  set is a refusal before anything runs.

- With no target given, and a `.github/ci-scopes.toml` whose areas hold every
  changed file, none under a `[widen]` path, `verify` runs only the gate leaves
  CI's gate runs for a ready pull request labeled with exactly those areas
  (`scoped`), and names the labels; the `ci:skip` verdict and `covers` judge
  against the same leaves. Anything else runs and judges every gate leaf.

- `verify` ends with a verdict on `ci:skip`, the label that stops a pull
  request's CI run (`judge`, `verdict`). The label is safe for the index's tree
  only when the record names that tree, holds every gate leaf and every target
  of each slow job the branch reaches (the same decision the plain run makes),
  no changed file falls under the `pull_request` paths of a workflow
  `.github/ci.toml`'s `[ci_only]` table lists, and `HEAD` contains
  `origin/main`. Those workflows run by their own `paths:` filter and skip the
  label, and no make target proves them; a branch that lacks `origin/main` has
  a merge tree nobody ran. The verdict is `safe` (and says `security.yml`, which
  ignores the label, still runs), `not-safe` with every reason on its own line,
  or `unknown` when it cannot tell: `origin/main` does not resolve or shares no
  merge base with `HEAD`, the settings or the record cannot be read, a listed
  workflow is missing or has a filter the reader cannot read, or the tree asked
  about is not the index's or the working tree is not clean (the settings and
  workflows are read from disk, so they are the tree's only then). An `unknown`
  verdict lists those reasons first and then every definite reason it found
  anyway, one per line like `not-safe`. The changed files are diffed against
  that tree. It never fails
  open: anything it cannot read is `unknown`, never `safe`, and a listed
  workflow without a `pull_request` paths filter runs on every pull request, so
  any changed file reaches it. A record for another tree is one reason and no
  target list. The verdict reads the record the run left and changes nothing,
  not the exit code either, with or without targets: a run that completes the
  record says so. Its lines start with `verify: ci:skip`, or `verify:   ` for a
  reason, so a reader greps for them.

- `covers` gives the same verdict for `HEAD`'s tree, from the record, and runs
  no target, so an agent can ask it right before a push, after `verify` and the
  commit that carries the proof (`make ci-covers`). Its lines start with
  `covers: ` and its exit code is the verdict's: 0 `safe`, 1 `not-safe` (a record
  for another tree is one, naming both trees), 2 `unknown`, which is also what
  a malformed `.github/ci.toml` is. `HEAD`'s tree is the one that is judged, so
  a staged change or an unstaged file makes it `unknown` (see `judge`) instead
  of being read as the tree. It reads the gate's leaves like `verify` and writes
  nothing, not even the record.

- The tree is the index's, `git write-tree`: it is the tree a commit made now
  would have, so a proof of it can be put in that very commit. The tree must
  be what ran, so `verify` refuses when a tracked file has an unstaged change
  or a file is untracked and not ignored -- a staged change is fine, and so is
  an ignored file. It refuses before running anything, and again after the
  last target, because a target that rewrites a file would leave a record for
  a tree that never ran.
- A target this machine cannot run is left to CI. Before anything runs,
  `tools/dev/check-available.sh 'make <target>'` is asked about every target
  (exit 0 available, 77 unavailable with the reason on stderr; the script
  never runs the command). Under `runner = "commands"` it is asked with
  `--target <target>` and the mapped command, so the target's own
  requirements in tools/dev/check-requirements.txt still decide. An unavailable target is not run, not recorded by this run and
  not a failure: the summary names it, with the reason, as left to CI, or as
  kept from an earlier pass when the record has one. Any
  other answer from the script -- a usage error, a missing script -- is a
  refusal, before any target runs. Asking first keeps a broken check from
  ending a run that has already spent its time.
- Once a target has run, the run decides the record. Where it names the
  index's tree, the targets the run does not run stay recorded, and the ones it
  runs are recorded by this run's result alone: before the first target starts
  the record is rewritten without them, so an interrupted run leaves no stale
  pass behind, and at the end it holds the kept targets and those that passed.
  A record for another tree, or one that cannot be read, is replaced. The
  record is removed when no target is left in it, and a refusal after the last
  target removes it too, so an older pass of a target never outlives a newer
  run on the same tree. A refusal before any target runs leaves the existing
  record untouched, and so does a run in which every target was unavailable:
  nothing was run, so nothing was proved or disproved, the command exits 0 and
  says that nothing was run. An unavailable target that an earlier run passed
  on this tree stays recorded, and the summary says it is kept from that pass
  instead of left to CI.
- One run at a time. `verify` takes an exclusive, non-blocking `flock` on
  `ci-verified.lock`, beside the record in the Git directory (`git rev-parse
  --git-path ci-verified.lock`), before it reads or rewrites the record, and
  holds it until the run ends. A second run that finds it held is refused, exit
  2, naming the lock file, having read and written nothing and run no target:
  two runs on one record would each rewrite what the other kept.
- The record is in the Git directory (`git rev-parse --git-path ci-verified`),
  never in the tree: it can then not be committed, cannot make the tree dirty,
  and belongs to one worktree -- each linked worktree has its own index and so
  its own record.
- A failing target does not stop the run. The targets after it still run and
  are recorded, so a partial proof still saves those steps in CI; the command
  exits 1 at the end. A record with no target is not written: a proof of no
  target proves nothing, so a run in which nothing passed and nothing is kept
  leaves no record.
- `trailer` prints the record as the commit-message line, `CI-Verified: <tree>
  <leaf>...` (`tools.ci.proof.format_line`), only when the record's tree is the
  index's tree now, and otherwise prints nothing to stdout and exits 1, naming
  both trees (or the index's tree alone, when there is no record) on stderr. Stdout stays empty on
  every path but success because the line is meant for
  `line=$(python3 -m tools.ci.evidence trailer) && git commit --trailer "$line"`,
  where an error message on stdout would become a bogus trailer. The `&&` is
  what keeps a failed trailer from committing without one: in the unguarded
  `git commit --trailer "$(...)"` a failing substitution leaves an empty
  argument and the commit goes ahead. It compares the index alone and does not
  ask for a clean worktree: a commit of the index as it stands (no `-a`, no
  paths, no `--only` or `--include`, no hook that re-stages files) records
  exactly the tree the trailer names, so an unstaged or untracked file does not
  enter it and cannot make the proof untrue. Any other commit carries a trailer
  for another tree, which the gate ignores: safe, but it saves nothing. A
  record that is not valid JSON or not a proof is a refusal, exit 2, naming the
  file.
- `record` carries the proof for work that is already committed, on `HEAD`
  itself or on a commit of its own. When `HEAD` is on no remote-tracking
  branch -- nothing has pushed it yet -- or `--amend` is given, it amends
  `HEAD`: the same tree and parents, the message with the proof line added as
  a trailer (an older `CI-Verified:` trailer replaced), and prints the old and
  the new commit's ids. Otherwise it makes one empty commit, subject `Record
  the local checks`, with the proof line as a trailer, and prints the new
  commit's id. The line on a commit with content is the one that survives a
  rebase: GitHub's merge of a native stack rebases each layer and drops an
  empty commit, and with it a proof it carried, while a rebase keeps every
  other commit's message and, where the base did not move, its tree. So a
  layer of a stack, or any branch that may be rebased, takes the trailer route
  or `record --amend`; an amend of a commit already pushed is pushed with
  `--force-with-lease`, which only a stack's own layer branches allow
  (AGENTS.md). Either way it acts only when the working tree is clean
  (`dirty_paths` is empty), nothing is staged (the index's tree is `HEAD`'s)
  and the record's tree is `HEAD`'s tree; otherwise it makes no commit and
  exits non-zero naming the reason: a dirty tree or a staged change is a
  refusal, exit 2, and no record, or a record for another tree, exit 1 naming
  both trees (or `HEAD`'s alone). Neither way changes the tree, so the proof
  stays exact, and the line is the record's, not a run's of its own. It is a
  commit like any other, made with `git commit` and its hooks (never
  `--no-verify`), so locally it runs only when the person asks for that
  commit (AGENTS.md); an agent never runs it unasked. It refuses, exit 2,
  when nothing is committed yet or a merge, cherry-pick or revert is
  unfinished (`MERGE_HEAD`, `CHERRY_PICK_HEAD` or `REVERT_HEAD` resolves),
  because `git commit` would then conclude it. A hook that rewrote the
  message or the tree would leave a commit that does not prove `HEAD`:
  `record` checks the new `HEAD` afterwards and, if it does not carry the
  proof, its tree moved or its parents are not exactly the expected ones (the
  old `HEAD`, or the old `HEAD`'s own parents after an amend), exits 2 naming
  the commit, which then exists and is left for the person to amend or drop.
- Every target runs with `LINEEXTRACTION_REQUIRE_OPENSPEC=1` added to the inherited
  environment, as CI's gate sets it. The OpenSpec schema contract otherwise
  skips itself, exit 0, where its pinned CLI is not installed, and a target
  that skipped would be recorded as passed; with the variable set it fails, so
  `verify` records the targets that ran their checks. The default runner sets
  it; a runner given to `verify` is the caller's own.
- The make runner and the availability check are parameters, so a test
  replaces them. Every Git call runs
  in the repository's top level, wherever the tool is started.

Exit codes: 0 every target that ran passed (or none could run), the trailer
was printed or the record commit was made, or `ci:skip` is safe for `HEAD`; 1 a
target failed, or there is no trailer for the index's tree or no record for
`HEAD`'s, or `ci:skip` is not safe; 2 refused or unusable, or `ci:skip` cannot
be judged.
Standard library only; `tools.ci.proof` validates every record and
`tools.ci.scope` decides the slow jobs and
`tools.ci.workflows` reads the `[ci_only]` workflows' paths.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import os
import subprocess
import sys
import tempfile
from collections.abc import Callable, Iterator, Mapping, Sequence
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

from tools.ci import targets as gate_targets
from tools.ci.proof import (
    AGGREGATES,
    STEP_NAMES,
    Proof,
    ProofError,
    find_proof,
    format_line,
    parse_steps,
)
from tools.ci.scope import (
    LABEL_PREFIX,
    SCOPES,
    SETTINGS,
    changed_output,
    decide,
    job_changes,
    load_config,
    load_scopes,
    matches,
    plan_jobs,
    settings_at,
)
from tools.ci.workflows import WorkflowError, pull_request_paths

RECORD = "ci-verified"
# Held by a running `verify`, beside the record in the Git directory.
LOCK = "ci-verified.lock"
# Set for every target a run makes: the OpenSpec schema contract then fails
# where its CLI is missing instead of skipping (tools/agents/tests).
REQUIRE_OPENSPEC = "LINEEXTRACTION_REQUIRE_OPENSPEC"
# The full gate's own aggregate: every step, as `make check` runs them.
GATE = "check"
# What a branch is compared with to choose the slow jobs a plain run adds.
BASE = "origin/main"
# The event `plan` decides the slow jobs for once the branch is opened: a ready
# pull request from this repository, with no label and no proof.
READY_PULL_REQUEST: dict[str, object] = {"pull_request": {"draft": False, "labels": []}}

Runner = Callable[[str], bool]
"""Runs one make target; True when it passed."""

Checker = Callable[[str], str | None]
"""Says whether `make <target>` can run here: None, or the reason it cannot."""

Steps = Callable[[], dict[str, tuple[str, ...]]]
"""Reads the gate's steps: each step's name and its leaf targets."""


class EvidenceError(RuntimeError):
    """The tree is not what a run needs, or Git could not say what it is."""


# --- Git ---------------------------------------------------------------------


# The variable that narrows a make target to a list of changed files. A run
# never takes it from the caller's environment: it sets it itself, for the
# targets in NARROWED alone, to what the branch changes.
CHANGED_FILES = "CHANGED_FILES"
# The targets `verify` narrows to the branch's changes, as CI's gate narrows
# them for a ready pull request and the push to main: the linters that read one
# file at a time, clang-tidy, the slowest leaf by far, and the Bazel tests,
# which then run only those a changed file reaches. The Makefile reads
# CHANGED_FILES for exactly these (`make help` says which).
NARROWED = (
    "lint-py",
    "lint-shell",
    "lint-yaml",
    "lint-spell",
    "lint-cpp",
    "typecheck-cpp",
    "test-cpp",
)


def _git(root: Path, *args: str) -> bytes:
    try:
        done = subprocess.run(
            ["git", *args], cwd=root, check=False, capture_output=True
        )
    except FileNotFoundError as error:
        raise EvidenceError("git is not installed") from error
    if done.returncode != 0:
        detail = done.stderr.decode(errors="replace").strip()
        raise EvidenceError(f"git {' '.join(args)}: {detail}")
    return done.stdout


def repository_root(start: Path) -> Path:
    """The top level of the repository `start` is in."""
    return Path(os.fsdecode(_git(start, "rev-parse", "--show-toplevel")).strip())


def record_path(root: Path) -> Path:
    """Where the record lives: inside the Git directory, never in the tree."""
    path = os.fsdecode(_git(root, "rev-parse", "--git-path", RECORD)).strip()
    return root / path


def lock_path(root: Path) -> Path:
    """The lock file a running `verify` holds, beside the record."""
    path = os.fsdecode(_git(root, "rev-parse", "--git-path", LOCK)).strip()
    return root / path


@contextmanager
def _exclusive(root: Path) -> Iterator[None]:
    """Hold the lock for the body, or raise `EvidenceError` when it is held."""
    path = lock_path(root)
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor = os.open(path, os.O_RDWR | os.O_CREAT, 0o600)
    try:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise EvidenceError(
                f"another make ci-verify is running (it holds {path}); "
                "wait for it to finish"
            ) from error
        yield
    finally:
        os.close(descriptor)


def index_tree(root: Path) -> str:
    """The tree a commit made now would have."""
    return os.fsdecode(_git(root, "write-tree")).strip()


def dirty_paths(root: Path) -> list[str]:
    """The paths that make the index's tree differ from what is on disk.

    A tracked file with an unstaged change, an intent-to-add file, an unmerged
    file, and a file that is untracked and not ignored. A staged change alone
    is not dirty. Read from `git status --porcelain=v1 -z`: each entry is
    `XY path`, where X is the index and Y the working tree, and a rename or
    copy is followed by one more field, its origin.
    """
    out = _git(
        root,
        "status",
        "--porcelain=v1",
        "-z",
        "--untracked-files=normal",
        "--ignore-submodules=none",
    )
    fields = iter(out.split(b"\0")[:-1])
    dirty: list[str] = []
    for field in fields:
        x, y, path = chr(field[0]), chr(field[1]), os.fsdecode(field[3:])
        if x in "RC" or y in "RC":
            next(fields)  # the origin of the rename, not a path of its own
        if y != " " or x == "?":
            dirty.append(path)
    return dirty


def require_clean(root: Path) -> str:
    """The index's tree, once nothing on disk differs from it."""
    if dirty := dirty_paths(root):
        shown = "\n".join(f"  {path}" for path in dirty)
        raise EvidenceError(
            f"the tree is not what a run would verify; stage or discard:\n{shown}"
        )
    return index_tree(root)


# --- the gate's steps --------------------------------------------------------


def make_steps(root: Path) -> Steps:
    """The default reader: the gate's steps as `tools.ci.targets` lists them,
    `make -s ci-steps` in the repository's top level, or `.github/ci.toml`'s
    `[gate.steps]` in a repository that runs its targets as mapped commands.

    Neither runs a tool but make, so it answers before anything is set up.
    """

    def read() -> dict[str, tuple[str, ...]]:
        try:
            return parse_steps(gate_targets.steps_text(root))
        except gate_targets.TargetError as error:
            raise EvidenceError(str(error)) from error

    return read


def leaves(targets: Sequence[str], steps: dict[str, tuple[str, ...]]) -> list[str]:
    """The leaf targets to verify: every step's when no target is given, else
    each aggregate (`check` for every step) expanded into its leaves and any
    other name as given. A name given twice is refused; a leaf two steps share
    is kept once."""
    every = [leaf for step in STEP_NAMES for leaf in steps[step]]
    if not targets:
        return list(dict.fromkeys(every))
    wanted: list[str] = []
    for index, name in enumerate(targets):
        if name in targets[:index]:
            raise EvidenceError(f"target {name!r} is named twice")
        if name == GATE:
            wanted.extend(every)
        elif name in AGGREGATES:
            wanted.extend(steps[AGGREGATES[name]])
        else:
            wanted.append(name)
    return list(dict.fromkeys(wanted))


@dataclass(frozen=True)
class Scope:
    """The gate leaves a plain `verify` runs and judges, and why.

    `areas` is empty for the whole gate. Otherwise they are the areas of
    `.github/ci-scopes.toml` the branch's changes fall under, `leaves` only the
    leaves a ready pull request labeled with exactly those areas runs, and
    `note` the line that says so."""

    leaves: tuple[str, ...]
    areas: tuple[str, ...] = ()
    note: str = ""

    @property
    def labels(self) -> tuple[str, ...]:
        return tuple(LABEL_PREFIX + area for area in self.areas)


def scoped(
    root: Path, steps: dict[str, tuple[str, ...]], tree: str | None = None
) -> Scope:
    """The gate leaves the branch needs: the full gate's, unless the repository
    has a scope file and every change falls under its areas.

    The decision is `tools.ci.scope.decide`'s for a ready pull request labeled
    with the areas `branch_changes(root, tree)` falls under, so the leaves are
    exactly the ones CI's gate would run for it with those labels: the scope
    file's `[always]` leaves, each touched area's, and the adapter check. A
    change under a `[widen]` path or under no area, no merge base, or no scope
    file at all keeps the full gate, and the note says why where there is one
    to say."""
    full = tuple(leaves([], steps))
    scopes = load_scopes(root / SCOPES)
    if not scopes.areas:
        return Scope(full)
    changed, why = branch_changes(root, tree)
    if changed is None:
        return Scope(full, note=f"{why}: the full gate")
    touched = sorted(
        {
            area.name
            for path in changed
            for area in scopes.areas.values()
            if any(matches(glob, path) for glob in area.paths)
        }
    )
    if not touched:
        return Scope(full)
    payload: dict[str, object] = {
        "pull_request": {
            "draft": False,
            "labels": [{"name": LABEL_PREFIX + name} for name in touched],
        }
    }
    decision = decide("pull_request", payload, changed, scopes, steps=steps)
    if decision.mode != "narrowed":
        return Scope(full, note=decision.reason.rstrip("."))
    wanted: list[str] = list(decision.agents)
    for step in STEP_NAMES:
        for name in decision.targets.get(step, ()):
            wanted.extend(steps[AGGREGATES[name]] if name in AGGREGATES else (name,))
    areas = tuple(decision.areas)
    labels = " ".join(LABEL_PREFIX + area for area in areas)
    return Scope(
        tuple(dict.fromkeys(wanted)),
        areas,
        f"scoped to the areas the branch changes, {', '.join(areas)}: label the "
        f"pull request {labels} so CI's gate asks for no more",
    )


# --- the slow jobs ------------------------------------------------------------


def branch_changes(root: Path, tree: str | None = None) -> tuple[list[str] | None, str]:
    """The files `tree` changes against the merge base of `BASE` and `HEAD`,
    both names of a rename included; or None, and why, when there is no base.

    `tree` defaults to the index, not `HEAD`, because the record is for the
    index's tree. A name that is not UTF-8 is listed with U+FFFD, as
    `tools.ci.scope` lists it."""
    base, why = _merge_base(root)
    if base is None:
        return None, why
    if tree is None:
        out = _git(root, "diff", "--cached", "--no-renames", "--name-only", "-z", base)
    else:
        out = _git(root, "diff", "--no-renames", "--name-only", "-z", base, tree)
    return sorted(p for p in out.decode(errors="replace").split("\0") if p), ""


def _merge_base(root: Path) -> tuple[str | None, str]:
    """The merge base of `BASE` and `HEAD`; or None, and why, when there is
    none."""
    if not _resolves(root, f"{BASE}^{{commit}}"):
        return None, f"{BASE} does not resolve"
    try:
        done = subprocess.run(
            ["git", "merge-base", BASE, "HEAD"],
            cwd=root,
            check=False,
            capture_output=True,
        )
    except FileNotFoundError as error:
        raise EvidenceError("git is not installed") from error
    if done.returncode != 0:
        return None, f"HEAD has no merge base with {BASE}"
    return os.fsdecode(done.stdout).strip(), ""


def slow_jobs(
    root: Path, tree: str | None = None
) -> tuple[dict[str, tuple[str, ...]], str]:
    """The targets of each slow job the branch reaches, by job in table order,
    and a note for stderr when none can be chosen.

    The jobs are `.github/ci.toml`'s, read from the tree, and the decision is
    `tools.ci.scope.plan_jobs`'s for a ready pull request over
    `branch_changes(root, tree)`, less `.github/ci.toml` when only its comments
    or layout changed, as `plan` decides (`tools.ci.scope.job_changes`).
    Without a merge base with `BASE` the note says so and no job is named: CI
    then runs the rest, where `plan` would run every job. A table that is
    malformed raises `ScopeError`, a `ValueError`, before anything runs."""
    jobs = load_config(root / SETTINGS).jobs
    if not jobs:
        return {}, ""
    changed, why = branch_changes(root, tree)
    if changed is None:
        return {}, (
            f"{why}, so this verifies the gate's leaves only and leaves the slow "
            f"jobs to CI; fetch {BASE}, or deepen a shallow clone (git fetch "
            "--unshallow origin), to verify the ones the branch reaches"
        )
    base, _ = _merge_base(root)
    if base is not None:
        changed = job_changes(
            changed, settings_at(root, base), settings_at(root, tree or "")
        )
    planned = plan_jobs("pull_request", READY_PULL_REQUEST, changed, jobs)
    return {name: targets for name, targets in planned.items() if targets}, ""


# --- verifying ---------------------------------------------------------------


@dataclass(frozen=True)
class Result:
    """What a run did: the tree, the targets that passed, the targets that
    failed, the targets this machine could not run, paired with the reason
    the check gave for each, and the targets the record keeps from an earlier
    pass on this tree without this run having run them."""

    tree: str
    passed: tuple[str, ...]
    failed: tuple[str, ...]
    left_to_ci: tuple[tuple[str, str], ...] = ()
    kept: tuple[str, ...] = ()


def narrowed_files(root: Path, tree: str | None = None) -> tuple[str, str]:
    """The changed-file list a target in `NARROWED` runs with, as the JSON the
    plan's `changed` output holds, or "" for the whole tree; and why it is
    the whole tree, or "".

    The files are `branch_changes`', and the list is the one CI would hand the
    gate for a ready pull request over them (`tools.ci.scope.changed_output`):
    empty, so the whole tree, when there is no merge base with `BASE`, when
    `.github/ci.toml` has no `[narrow]` table, or when a file is under its
    `widen` globs or there are too many."""
    files, why = branch_changes(root, tree)
    if files is None:
        return "", why
    narrow = load_config(root / SETTINGS).narrow
    value = changed_output("pull_request", READY_PULL_REQUEST, files, narrow)
    return value, "" if value else "the plan would not narrow these changes"


def make_runner(root: Path) -> Runner:
    """The default runner: `make <target>` in the repository's top level, a
    target in `NARROWED` with `CHANGED_FILES` naming `narrowed_files`' list."""

    def run(target: str) -> bool:
        # A check that skips itself where its tool is missing, as the OpenSpec
        # schema contract does, must fail here: a skip recorded as a pass would
        # put a proof in the commit for a check that never ran.
        env = {**os.environ, REQUIRE_OPENSPEC: "1"}
        env.pop(CHANGED_FILES, None)
        if target not in NARROWED:
            return _make(root, target, env)
        value, why = narrowed_files(root)
        if not value:
            _log(f"verify: {target} runs on the whole tree: {why}")
            return _make(root, target, env)
        with tempfile.TemporaryDirectory() as scratch:
            listing = Path(scratch) / "changed.json"
            listing.write_text(value, encoding="utf-8")
            _log(f"verify: {target} runs on the branch's changed files")
            return _make(root, target, {**env, CHANGED_FILES: str(listing)})

    return run


def _make(root: Path, target: str, env: Mapping[str, str]) -> bool:
    """`make <target>`, or the command the repository maps it to
    (tools/ci/targets.py). CHANGED_FILES reaches either through `env`; a
    mapped command also gets it as a variable, which fills a
    `{CHANGED_FILES}` placeholder as CI's run does."""
    variables: dict[str, str] = {}
    try:
        if CHANGED_FILES in env and gate_targets.config(root).runner != "make":
            variables[CHANGED_FILES] = env[CHANGED_FILES]
        return gate_targets.run(root, [target], variables, env=env) == 0
    except gate_targets.TargetError as error:
        raise EvidenceError(str(error)) from error


AVAILABLE = 0
UNAVAILABLE = 77  # tools/dev/check-available.sh: the command cannot run here


def script_checker(root: Path) -> Checker:
    """The default check: `tools/dev/check-available.sh 'make <target>'`,
    or `--target <target>` and the mapped command under `runner = "commands"`.

    The script sits beside this package, so it is found wherever the tool is
    started, and runs in the repository's top level. It is given the command as
    one argument, with no shell, and never runs it.
    """
    script = (
        Path(__file__).resolve().parents[2] / "tools" / "dev" / "check-available.sh"
    )

    def check(target: str) -> str | None:
        try:
            command = gate_targets.describe(root, target)
            mapped = gate_targets.config(root).runner != "make"
        except gate_targets.TargetError as error:
            raise EvidenceError(str(error)) from error
        argv = [str(script), *(["--target", target] if mapped else []), command]
        try:
            done = subprocess.run(
                argv,
                cwd=root,
                check=False,
                capture_output=True,
                text=True,
            )
        except OSError as error:
            raise EvidenceError(f"cannot ask {script.name}: {error}") from error
        if done.returncode == AVAILABLE:
            return None
        detail = done.stderr.strip()
        if done.returncode == UNAVAILABLE:
            # The script says "unavailable: <command> -- <reason>".
            return detail.split(" -- ", 1)[-1] or "unavailable"
        raise EvidenceError(
            f"{script.name} '{command}' exited {done.returncode}: {detail}"
        )

    return check


def write_record(path: Path, proof: Proof) -> None:
    """Replace the record with `proof`, never leaving a half-written file."""
    text = json.dumps({"tree": proof.tree, "targets": list(proof.targets)}, indent=2)
    path.parent.mkdir(parents=True, exist_ok=True)
    scratch = path.with_name(path.name + ".tmp")
    scratch.write_text(text + "\n", encoding="utf-8")
    scratch.replace(path)


def read_record(path: Path) -> Proof | None:
    """The proof the record holds, or None when there is no record.

    Raises `EvidenceError`, naming the file, when it cannot be read, is not
    JSON, is not an object with a string `tree` and a list of string `targets`,
    or is not a proof (`tools.ci.proof.Proof` decides that).
    """
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return None
    except (OSError, UnicodeDecodeError) as error:
        raise EvidenceError(f"cannot read the record {path}: {error}") from error
    try:
        data = json.loads(text)
    except (ValueError, RecursionError) as error:
        # JSONDecodeError is a ValueError; so is an integer of more than 4300
        # digits, and deeply nested JSON raises RecursionError.
        raise EvidenceError(f"the record {path} is not JSON: {error}") from error
    if not isinstance(data, dict):
        raise EvidenceError(f"the record {path} is not a JSON object")
    tree, targets = data.get("tree"), data.get("targets")
    if not isinstance(tree, str) or not (
        isinstance(targets, list) and all(isinstance(name, str) for name in targets)
    ):
        raise EvidenceError(
            f"the record {path} needs a string `tree` and a list of string `targets`"
        )
    try:
        return Proof(tree, tuple(targets))
    except ProofError as error:
        raise EvidenceError(f"the record {path} is not a proof: {error}") from error


def verify(
    targets: Sequence[str],
    runner: Runner,
    checker: Checker,
    root: Path,
    log: Callable[[str], None],
) -> Result:
    """Run each target this machine can run, record those that passed, and say
    what happened.

    Where the record already names the index's tree, the run adds to it: a
    target it did not run stays recorded, and a target it ran is recorded only
    if it passed this time. A record for another tree, or one that cannot be
    read, is replaced. A target `checker` reports unavailable is neither run
    nor recorded; it is named, with the reason, in `Result.left_to_ci`. When
    every target is unavailable nothing runs and the record is left as it was.

    One run holds the lock on the record at a time: a second raises
    `EvidenceError` naming the lock file, having read and written nothing.

    Raises `EvidenceError`, with nothing run and the record untouched, when
    the lock is held, the tree is dirty, a target name is not one or the check
    cannot answer; and with the record removed, when the tree changed during
    the run.
    """
    with _exclusive(root):
        return _verify(targets, runner, checker, root, log)


def _verify(
    targets: Sequence[str],
    runner: Runner,
    checker: Checker,
    root: Path,
    log: Callable[[str], None],
) -> Result:
    """`verify`, with the lock on the record already held."""
    tree = require_clean(root)
    # A proof is the one place that says what a valid target list is, so the
    # names are checked there before any of them runs.
    Proof(tree, tuple(targets))
    runnable: list[str] = []
    left_to_ci: list[tuple[str, str]] = []
    for target in targets:
        if (reason := checker(target)) is None:
            runnable.append(target)
        else:
            left_to_ci.append((target, reason))
    record = record_path(root)
    try:
        earlier = read_record(record)
    except EvidenceError:
        earlier = None
    if not runnable:
        # The record stands as it is; what it names for this tree stays proved.
        standing = earlier.targets if earlier and earlier.tree == tree else ()
        return Result(tree, (), (), tuple(left_to_ci), standing)
    # From here the run decides the record, however it ends: an older pass must
    # not outlive a run that ran the target again. The record on this same tree
    # keeps the targets this run does not run, and is rewritten without the
    # ones it does before the first of them starts, so an interrupted run
    # leaves no stale pass behind. Any other record, or an unreadable one, goes.
    kept = (
        tuple(name for name in earlier.targets if name not in runnable)
        if earlier is not None and earlier.tree == tree
        else ()
    )
    if kept:
        write_record(record, Proof(tree, kept))
    else:
        record.unlink(missing_ok=True)
    passed: list[str] = []
    failed: list[str] = []
    for target in runnable:
        log(f"verify: make {target}")
        (passed if runner(target) else failed).append(target)
    try:
        after = require_clean(root)
    except EvidenceError:
        record.unlink(missing_ok=True)
        raise
    if after != tree:
        record.unlink(missing_ok=True)
        raise EvidenceError(
            f"a target changed the tree during the run, from {tree} to {after}; "
            "nothing is recorded"
        )
    if recorded := (*kept, *passed):
        write_record(record, Proof(tree, recorded))
    else:
        record.unlink(missing_ok=True)
    return Result(tree, tuple(passed), tuple(failed), tuple(left_to_ci), kept)


# --- the trailer -------------------------------------------------------------


def line_for(record: Proof | None, tree: str, what: str) -> tuple[str | None, str]:
    """The proof line for `tree`, or None, and a message for stderr.

    `what` names the tree in the message ("the index", "HEAD's tree"). The line
    is the record's, when its tree is `tree`; the message says why there is no
    line, and is empty when there is one.
    """
    if record is None:
        return None, (
            f"no record for this worktree; {what} is {tree}; run make ci-verify"
        )
    if record.tree != tree:
        return None, (
            f"the record is for {record.tree}, {what} is {tree}; "
            "run make ci-verify again"
        )
    return format_line(record), ""


def trailer(root: Path) -> tuple[str | None, str]:
    """The line to put on a commit made now, or None, and a message for stderr.

    The line is the record's, when its tree is the index's tree now. The index
    alone decides. Put the line on a commit with
    `line=$(python3 -m tools.ci.evidence trailer) && git commit --trailer "$line"`;
    the `&&` keeps a failed trailer from committing without one. A commit of the
    index as it stands (no `-a`, no paths, no `--only` or `--include`, no hook
    that re-stages files) records exactly the tree the line names; any other
    commit carries a trailer for another tree, which the gate ignores: safe,
    but it saves nothing. The message says why there is no line, and is empty
    when there is one.
    """
    return line_for(read_record(record_path(root)), index_tree(root), "the index")


# --- the ci:skip verdict -------------------------------------------------------

State = Literal["safe", "not-safe", "unknown"]
SAFE: State = "safe"
NOT_SAFE: State = "not-safe"
UNKNOWN: State = "unknown"
# The workflow a `ci:skip` pull request still runs, whatever its files.
ALWAYS_RUNS = "security.yml"


@dataclass(frozen=True)
class Verdict:
    """Whether `ci:skip` is safe for a tree, and why not.

    `state` is `SAFE` (no reasons), `NOT_SAFE` (every reason the tree is not
    covered) or `UNKNOWN` (every reason the answer cannot be given). A caller
    that needs an exit code maps the state: safe 0, not safe 1, unknown 2."""

    state: State
    reasons: tuple[str, ...] = ()

    def lines(self, prefix: str = "verify: ") -> list[str]:
        """The verdict as output lines, each starting with `prefix`: one line for
        safe and for unknown, a header and one indented line per reason for not
        safe."""
        if self.state == SAFE:
            return [f"{prefix}ci:skip is safe -- only {ALWAYS_RUNS} still runs"]
        header = "cannot be judged" if self.state == UNKNOWN else "is not safe"
        return [
            f"{prefix}ci:skip {header}:",
            *(f"{prefix}  {r}" for r in self.reasons),
        ]


def verdict(
    *,
    record: Proof | None,
    tree: str,
    gate: Sequence[str],
    slow: Mapping[str, Sequence[str]],
    changed: Sequence[str] | None,
    workflows: Mapping[str, Sequence[str]],
    up_to_date: bool,
    unreadable: Mapping[str, str] | None = None,
    why_no_base: str = "origin/main does not resolve",
) -> Verdict:
    """The verdict for `tree`, from values the caller has already read.

    `record` is the proof on file (None for none), `gate` every gate leaf and
    `slow` the targets of each slow job reached, by job. `changed` is the files
    the branch changes against its base, None when there is no base (then
    `why_no_base` says why and the verdict is `UNKNOWN`). `workflows` maps each
    `[ci_only]` workflow to its `pull_request` globs, `unreadable` each one
    whose globs could not be read to the reason (also `UNKNOWN`), and
    `up_to_date` is whether `HEAD` contains `origin/main`. An `UNKNOWN` verdict
    lists what could not be read first, then every definite reason found
    anyway."""
    cannot_tell: list[str] = []
    if changed is None:
        cannot_tell.append(why_no_base)
    cannot_tell.extend(
        f"{name}: cannot read its pull_request paths: {why}"
        for name, why in (unreadable or {}).items()
    )
    reasons: list[str] = []
    if record is None:
        reasons.append(f"no record for this worktree; the tree is {tree}")
    elif record.tree != tree:
        reasons.append(f"the record is for {record.tree}, the tree is {tree}")
    else:
        held = set(record.targets)
        wanted = dict.fromkeys([*gate, *(t for ts in slow.values() for t in ts)])
        reasons.extend(
            f"{target} is not in the record (left to CI, or failed)"
            for target in wanted
            if target not in held
        )
    for name, globs in workflows.items():
        reached = next(
            (path for path in changed or () if any(matches(g, path) for g in globs)),
            None,
        )
        if reached is not None:
            reasons.append(f"{name} runs only in CI, and {reached} reaches it")
    if changed is not None and not up_to_date:
        reasons.append("the branch does not contain origin/main")
    if cannot_tell:
        return Verdict(UNKNOWN, (*cannot_tell, *reasons))
    return Verdict(NOT_SAFE if reasons else SAFE, tuple(reasons))


def contains_base(root: Path) -> bool:
    """Whether `HEAD` contains `BASE` (`git merge-base --is-ancestor`)."""
    try:
        done = subprocess.run(
            ["git", "merge-base", "--is-ancestor", BASE, "HEAD"],
            cwd=root,
            check=False,
            capture_output=True,
        )
    except FileNotFoundError as error:
        raise EvidenceError("git is not installed") from error
    if done.returncode not in (0, 1):
        detail = done.stderr.decode(errors="replace").strip()
        raise EvidenceError(f"git merge-base --is-ancestor {BASE} HEAD: {detail}")
    return done.returncode == 0


def _workflow_globs(
    root: Path, names: Sequence[str]
) -> tuple[dict[str, tuple[str, ...]], dict[str, str]]:
    """Each listed workflow's `pull_request` globs, and for each that cannot be
    read the reason. A workflow without a filter runs on every pull request, so
    it is reached by any path."""
    globs: dict[str, tuple[str, ...]] = {}
    unreadable: dict[str, str] = {}
    for name in names:
        try:
            found = pull_request_paths(root / name)
        except FileNotFoundError:
            unreadable[name] = "the file does not exist"
        except (WorkflowError, OSError, UnicodeDecodeError) as error:
            unreadable[name] = str(error)
        else:
            globs[name] = found if found is not None else ("**",)
    return globs, unreadable


def judge(root: Path, gate: Sequence[str], tree: str) -> Verdict:
    """The verdict for `tree`, read from the record, `.github/ci.toml`, the
    workflows and Git, running no target.

    The changed files and the slow jobs are the ones a plain `verify` uses
    (`branch_changes`, `slow_jobs`), diffed against `tree`. The settings and the
    workflows are read from disk, so they are `tree`'s only when it is the
    index's tree and nothing is unstaged or untracked: otherwise the verdict is
    `UNKNOWN`, naming why. So is whatever cannot be read, a malformed settings
    file or record included: never an error and never `SAFE`."""
    try:
        if (staged := index_tree(root)) != tree:
            return Verdict(
                UNKNOWN,
                (
                    f"the tree is {tree} but the index is {staged}; "
                    "commit or unstage the change",
                ),
            )
        if dirty := dirty_paths(root):
            return Verdict(
                UNKNOWN, (f"the working tree is not clean: {', '.join(dirty)}",)
            )
        config = load_config(root / SETTINGS)
        record = read_record(record_path(root))
        changed, why = branch_changes(root, tree)
        slow = slow_jobs(root, tree)[0] if changed is not None else {}
        globs, unreadable = _workflow_globs(root, config.ci_only)
        return verdict(
            record=record,
            tree=tree,
            gate=gate,
            slow=slow,
            changed=changed,
            workflows=globs,
            unreadable=unreadable,
            up_to_date=changed is None or contains_base(root),
            why_no_base=why,
        )
    except (EvidenceError, ValueError, OSError) as error:
        return Verdict(UNKNOWN, (str(error),))


# --- the record commit -------------------------------------------------------

RECORD_SUBJECT = "Record the local checks"
# Refs Git leaves while a merge, cherry-pick or revert waits to be finished: a
# commit made then would conclude it, not just carry the proof.
UNFINISHED = ("MERGE_HEAD", "CHERRY_PICK_HEAD", "REVERT_HEAD")


def _resolves(root: Path, name: str) -> bool:
    """Whether `name` names an object here (`git rev-parse -q --verify`)."""
    try:
        done = subprocess.run(
            ["git", "rev-parse", "-q", "--verify", name],
            cwd=root,
            check=False,
            capture_output=True,
        )
    except FileNotFoundError as error:
        raise EvidenceError("git is not installed") from error
    return done.returncode == 0


def is_published(root: Path, commit: str) -> bool:
    """Whether a remote-tracking branch contains `commit`: whether it was pushed,
    as far as this clone knows."""
    out = _git(
        root,
        "for-each-ref",
        "--contains",
        commit,
        "--format=%(refname)",
        "refs/remotes",
    )
    return bool(out.strip())


@dataclass(frozen=True)
class Recorded:
    """The commit that carries the proof, and the commit it replaced when the
    proof was written onto `HEAD` (an amend), else ""."""

    commit: str
    amended: str = ""


def record_commit(root: Path, *, amend: bool = False) -> tuple[Recorded | None, str]:
    """Carry the proof for `HEAD`'s tree in a commit: what was made, or None and why.

    Amends `HEAD`, adding the record's line as a trailer and replacing an older
    `CI-Verified:` trailer, when `amend` is set or `HEAD` was never pushed
    (`is_published`); otherwise makes one empty commit with `RECORD_SUBJECT` and
    the line as a trailer. It acts only when the working tree is clean, nothing
    is staged and the record is for `HEAD`'s tree. With no record, or one for
    another tree, it makes no commit and returns None with the reason. Raises
    `EvidenceError`, with no commit made, when the tree is dirty or something is
    staged; and, with the commit made, when the new `HEAD` does not carry the
    proof, has another tree or has parents other than expected; and, with no
    commit made, when nothing is committed yet or a merge, cherry-pick or revert
    is unfinished. Runs `git commit` with its hooks, so a caller asks the person
    first.
    """
    if dirty := dirty_paths(root):
        shown = "\n".join(f"  {path}" for path in dirty)
        raise EvidenceError(
            f"the tree is not clean, so no record commit is made; commit, stage "
            f"or discard:\n{shown}"
        )
    if not _resolves(root, "HEAD"):
        raise EvidenceError("nothing is committed yet, so no record commit is made")
    for unfinished in UNFINISHED:
        if _resolves(root, unfinished):
            raise EvidenceError(
                f"{unfinished} exists: a merge, cherry-pick or revert is not "
                "finished, so no record commit is made; finish or abort it"
            )
    head = os.fsdecode(_git(root, "rev-parse", "HEAD")).strip()
    tree = os.fsdecode(_git(root, "rev-parse", "HEAD^{tree}")).strip()
    if (staged := index_tree(root)) != tree:
        raise EvidenceError(
            f"a change is staged (the index is {staged}, HEAD's tree is {tree}), "
            "so no record commit is made; commit or unstage it"
        )
    line, reason = line_for(read_record(record_path(root)), tree, "HEAD's tree")
    if line is None:
        return None, reason
    amending = amend or not is_published(root, head)
    if amending:
        expected = os.fsdecode(_git(root, "rev-parse", "HEAD^@")).split()
        # An older proof on HEAD names another tree; the new line replaces it.
        _git(
            root,
            "-c",
            "trailer.ifexists=replace",
            "commit",
            "--amend",
            "--allow-empty",
            "--no-edit",
            "--quiet",
            "--trailer",
            line,
        )
    else:
        expected = [head]
        _git(
            root,
            "commit",
            "--allow-empty",
            "--quiet",
            "-m",
            RECORD_SUBJECT,
            "--trailer",
            line,
        )
    commit = os.fsdecode(_git(root, "rev-parse", "HEAD")).strip()
    now = os.fsdecode(_git(root, "rev-parse", "HEAD^{tree}")).strip()
    parents = os.fsdecode(_git(root, "rev-parse", "HEAD^@")).split()
    message = os.fsdecode(_git(root, "show", "-s", "--format=%B", "HEAD"))
    if parents != expected:
        raise EvidenceError(
            f"commit {commit} exists but its parents are {' '.join(parents) or 'none'}, "
            f"not {' '.join(expected) or 'none'}; it does not prove the work, "
            "amend or drop it"
        )
    if now != tree:
        raise EvidenceError(
            f"commit {commit} exists but its tree is {now}, not HEAD's {tree}; "
            "it does not prove the work, amend or drop it"
        )
    if find_proof(message).for_tree(tree) is None:
        raise EvidenceError(
            f"commit {commit} exists but its message does not carry the proof "
            f"for {tree}; amend or drop it"
        )
    return Recorded(commit, head if amending else ""), ""


# --- command line ------------------------------------------------------------


def _log(line: str) -> None:
    print(line, flush=True)


def _trailer() -> int:
    """Print the trailer line and exit 0, or print nothing to stdout.

    Exit 1 when there is no line for the index's tree; 2 when Git or the record
    cannot be read.
    """
    try:
        line, reason = trailer(repository_root(Path.cwd()))
    except (EvidenceError, OSError) as error:
        print(f"evidence: {error}", file=sys.stderr)
        return 2
    if line is None:
        print(f"evidence: {reason}", file=sys.stderr)
        return 1
    print(line)
    return 0


def _record(amend: bool) -> int:
    """Carry the proof in a commit and print what was made, or make none.

    Exit 1 when there is no record for `HEAD`'s tree; 2 when the tree is dirty,
    something is staged, or Git or the record cannot be used.
    """
    try:
        made, reason = record_commit(repository_root(Path.cwd()), amend=amend)
    except (EvidenceError, OSError) as error:
        print(f"evidence: {error}", file=sys.stderr)
        return 2
    if made is None:
        print(f"evidence: {reason}; no commit made", file=sys.stderr)
        return 1
    if made.amended:
        print(f"record: amended {made.amended} as {made.commit}")
    else:
        print(f"record: committed {made.commit}")
    return 0


EXIT_FOR = {SAFE: 0, NOT_SAFE: 1, UNKNOWN: 2}


def _covers(steps: Steps | None) -> int:
    """Print the verdict for `HEAD`'s tree and exit with its code: 0 safe, 1 not
    safe, 2 unknown; also 2 when Git or the steps cannot be read."""
    try:
        root = repository_root(Path.cwd())
        tree = os.fsdecode(_git(root, "rev-parse", "HEAD^{tree}")).strip()
        scope = scoped(root, (steps or make_steps(root))(), tree)
        gate = scope.leaves
    except (EvidenceError, ValueError, OSError) as error:
        print(f"evidence: {error}", file=sys.stderr)
        return 2
    if scope.note:
        _log(f"covers: {scope.note}")
    got = judge(root, gate, tree)
    for line in got.lines("covers: "):
        _log(line)
    return EXIT_FOR[got.state]


def main(
    argv: Sequence[str] | None = None,
    *,
    runner: Runner | None = None,
    checker: Checker | None = None,
    steps: Steps | None = None,
) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    verify_parser = commands.add_parser(
        "verify", help="run make targets and record those that passed"
    )
    verify_parser.add_argument(
        "targets",
        nargs="*",
        metavar="TARGET",
        help=(
            "make targets; the gate's aggregates (lint, format-check, typecheck, "
            "test, build, check) stand for their leaves (default: every leaf, see "
            "`make ci-steps`, and the targets of each slow job the branch's "
            "changes against origin/main reach)"
        ),
    )
    commands.add_parser(
        "trailer",
        help="print the commit-message line for the index's tree, or nothing",
    )
    record_parser = commands.add_parser(
        "record",
        help=(
            "write the proof for HEAD's tree onto HEAD when it was never pushed, "
            "else into an empty commit; or make none"
        ),
    )
    record_parser.add_argument(
        "--amend",
        action="store_true",
        help=(
            "write the proof onto HEAD even when it was pushed, so that a rebase "
            "keeps it; push the result with --force-with-lease"
        ),
    )
    commands.add_parser(
        "covers",
        help="say whether ci:skip is safe for HEAD's tree, from the record",
    )
    args = parser.parse_args(argv)
    if args.command == "verify" and os.environ.get(CHANGED_FILES, "").strip():
        # The Makefile reads an empty or blank value as unset, and so does this.
        print(
            f"evidence: {CHANGED_FILES} is set, and a proof names every target "
            f"but {', '.join(NARROWED)} on the whole tree, which verify narrows "
            f"itself; unset {CHANGED_FILES} and verify again. Nothing ran and no "
            "record was written.",
            file=sys.stderr,
        )
        return 2
    if args.command == "covers":
        return _covers(steps)
    if args.command == "trailer":
        return _trailer()
    if args.command == "record":
        return _record(args.amend)
    try:
        root = repository_root(Path.cwd())
        gate_steps = (steps or make_steps(root))()
        scope = scoped(root, gate_steps)
        wanted = (
            leaves(args.targets, gate_steps) if args.targets else list(scope.leaves)
        )
        if scope.note:
            _log(f"verify: {scope.note}")
        if not args.targets:
            reached, note = slow_jobs(root)
            if note:
                print(f"evidence: {note}", file=sys.stderr)
            for name, targets in reached.items():
                _log(f"verify: slow job {name}: {' '.join(targets)}")
                wanted.extend(target for target in targets if target not in wanted)
        if not wanted:
            names = ", ".join(args.targets) or "the gate steps"
            verb = "has" if len(args.targets) == 1 else "have"
            _log(f"nothing to verify: {names} {verb} no leaves here")
            for line in judge(root, scope.leaves, index_tree(root)).lines():
                _log(line)
            return 0
        result = verify(
            wanted,
            runner or make_runner(root),
            checker or script_checker(root),
            root,
            _log,
        )
    except (EvidenceError, ValueError, OSError) as error:
        print(f"evidence: {error}", file=sys.stderr)
        return 2
    _log(f"verify: tree {result.tree}")
    _log(f"verify: passed {' '.join(result.passed) or '-'}")
    if result.failed:
        _log(f"verify: failed {' '.join(result.failed)}")
    for target, reason in result.left_to_ci:
        if target in result.kept:
            _log(f"verify: kept from an earlier pass: {target} -- {reason}")
        else:
            _log(f"verify: left to CI: {target} -- {reason}")
    if not result.passed and not result.failed:
        _log("verify: nothing was run, so the record is as it was")
    elif not result.passed and result.kept:
        _log(f"verify: nothing passed; the record keeps {' '.join(result.kept)}")
    elif not result.passed:
        _log("verify: nothing passed, so no record exists")
    for line in judge(root, scope.leaves, result.tree).lines():
        _log(line)
    return 1 if result.failed else 0


if __name__ == "__main__":
    sys.exit(main())
