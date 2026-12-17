"""Decide what a CI run checks, from the event that started it.

The planning job in `.github/workflows/ci.yml`, `plan`, asks this script what
every other job of the run checks. The gate runs the adapter check and five
steps after it -- lint, formatting, types, tests and the build -- and each
runs the make targets decided here:

- a push, or any event but a pull request or a schedule: every target, the
  full gate;
- a schedule event: the full gate, unless it is a quiet weekly run (below);
- a pull request labeled `ci:skip`: nothing (no job starts), but only with
  `--steps`: without it nothing makes the label safe, so it is ignored and
  the reason says so;
- a draft without `ci:full`: lint and formatting only;
- a pull request labeled `ci:full`, or with no area label: the full gate;
- a pull request labeled with one or more areas, `ci:<area>`: the narrowed
  gate -- the checks every narrowed run keeps, plus the targets of each
  labeled area and of each area a changed file falls under. A changed file
  that falls under no area, or under a path that always widens the run,
  makes it the full gate again, and so does a changed-file list that cannot
  be read.

The areas, their paths and their targets are in `.github/ci-scopes.toml`;
without that file no label narrows a run. A label is only ever a way to ask
for less, and the changed files decide what that may leave out, so a label
cannot skip a check the change needs.

With `--steps`, a proof is read as well: a `CI-Verified:` line in the checked-out
commit's message, or its second parent's, that names the tree under test. It
removes from the decision every make target it names -- each step's targets
compared as the leaves `make -s ci-steps` lists -- and never adds one. A step
left with nothing is skipped, and with nothing left anywhere the setup action
is skipped too. A push to `main` reads its proof as a pull request does, unless
`.github/ci.toml` sets `[proof] main = "full"`, which ignores every proof there,
or `"skip-proven"`, which runs nothing at all -- no gate step, no slow job --
for a merge commit whose second parent, the merged pull request's head, carries
a well-formed proof for any tree (`proven_merge`), and otherwise reads the proof
as `"trust"` does.
A push reads that setting from the pushed commit's first parent, `main` before
the merge, so a change to it applies only once it has landed. That holds only
when the first parent is the commit `main` pointed at before the push, the
payload's `before`, as on a merge commit, a squash merge or a push of one
commit; on a rebase merge or a push of several commits, with no first parent or
one the checkout lacks, or with no usable `before`, the full gate runs. A pull
request reads it from the tree under test, where it does not matter.
`--settings PATH` names another file, a path within the repository, and is read
with `--steps`, on a schedule event, and by `plan`. The same file holds the
slow jobs' table, `[jobs.<name>]` with each job's paths and make targets, and
`[ci_only]` lists the workflows beside `ci.yml` that only CI can run;
`[schedule]` names the cron of the full scheduled run (`full`) and the slow jobs
the weekly run runs when `main` did not move (`weekly`) or leaves to the full
run (`monthly`), and without it every scheduled run is a full run;
`parse_config` reads all of it, and a push still takes only the `[proof]`
setting from before the merge. A scheduled run, a manual run and a pull request
labeled `ci:full`, a draft included, ignore every proof: the full gate runs,
whatever a commit claims. The exception is a weekly scheduled run, any cron but
`[schedule]`'s `full`: the command line reads the checked-out commit's committer
date and the run's time (`--now`, ISO 8601 UTC), and the pure `scheduled_run`
calls the run `moved` when the commit is under eight days older, which runs the
full gate and every slow job but the `monthly` ones, or `quiet`, which runs no
gate step and only the `weekly` jobs. A payload without a cron, a file without
`[schedule]` and a missing `--now` all give the full run.

`plan_jobs` decides which targets each slow job runs: none under `ci:skip` or on
a draft without `ci:full`, all of them on a manual run and under `ci:full`, a
scheduled run's share as above, and otherwise those of each job a changed file
falls under, or of every job when the changed files are unknown. A push's
changed files are those of the pushed commit against its first parent, and
unknown unless that parent is the payload's `before`, as for the `[proof]`
setting: a rebase merge or a push of several commits runs every job. An area
label narrows only the gate. A valid proof, the one `proof_for_event` honors for
the event, then drops from each job the targets it names, compared as written: a
job's targets are leaves, and the loader refuses a gate aggregate among them.
The `ci:skip`, draft and full-run rules ignore the proof, as the gate does.

    python3 -m tools.ci.scope decide --event-name NAME --event-path PATH
        [--changed-files PATH] [--steps PATH]
    python3 -m tools.ci.scope plan ...   # the same arguments as decide
    python3 -m tools.ci.scope labels   # each area's label and description

`decide` prints `key=value` lines for `$GITHUB_OUTPUT`: the mode, the areas,
the targets of each step, `agents` (the adapter check's target, or empty) and
`setup` (`true` when anything is left to run, else empty), and the `reason`,
which names the proof's tree, the steps it skipped and every proof line it
ignored. The reason is one line whatever a commit message says: each ignored
line names its cause first and whole (a very long one keeps its end), only the
quoted line or target list after it is cut to `DETAIL_LIMIT` characters, and only
the first `NOTE_COUNT` are named. Each note is Markdown-escaped, because the
summary renders the reason, so a commit cannot add a line to the outputs, flood
the summary or format it.

`plan` reads the proof once, prints the gate's lines exactly as `decide` does,
then one `job_<name>=<targets>` line per slow job, in the table's order and
empty for a job that is skipped, and last `changed=<list>`: a pull request's
changed files as a one-line JSON list, a draft's too, or a push's against the
commit `main` pointed at before it, for the linters, `test-cpp` and
`typecheck-cpp` to read, or empty when the run is for the whole tree (`changed_output` says when,
among them when the file has no `[narrow]` table). It reads the job table and
`[narrow]` from the tree under test, so a malformed one fails it, on a push
too, with nothing printed.

It runs as a module, from the repository root, because it imports
`tools.ci.proof`, which reads and writes the proof line. Standard library
only: the planning job runs this before anything is installed.
"""

from __future__ import annotations

import argparse
import json
import posixpath
import re
import subprocess
import sys
import tomllib
import unicodedata
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from datetime import datetime, timedelta
from functools import cache
from pathlib import Path

from tools.ci.proof import (
    AGGREGATES,
    STEP_NAMES,
    Found,
    Proof,
    find_proof,
    parse_steps,
)

SCOPES = Path(".github/ci-scopes.toml")
SETTINGS = Path(".github/ci.toml")
# What `[proof] main` may say: honor a proof on a push to main, never, or
# skip the whole push when the merged pull request's head carries one.
MAIN_POLICIES = ("trust", "full", "skip-proven")
# The gate's steps after the adapter check, each with the aggregate target the
# full gate runs: the proof's own map, turned around.
STEPS = {step: target for target, step in AGGREGATES.items()}
# The gate outputs whose steps `[gate.conditions]` may narrow, in the order the
# gate's outputs name them: the setup action and checkout, the adapter check
# and the five aggregate steps.
GATE_CONDITION_KEYS = ("setup", *STEP_NAMES)
# The adapter check's target, the gate's first make step, which is not an
# aggregate.
ADAPTER_CHECK = "agents-check"
# How a reason names the proof lines it ignored: at most NOTE_COUNT of them. A
# note's cause comes first and stays whole up to REASON_LIMIT characters (beyond
# that it keeps its beginning and its end, where the cause is); the quoted line
# or target list after it is cut to DETAIL_LIMIT characters.
REASON_LIMIT = 200
DETAIL_LIMIT = 200
NOTE_COUNT = 10
# What Markdown would format in a note, backslash-escaped for the step summary.
MARKDOWN_SPECIAL = re.compile(r"([\\`*_{}\[\]()#+\-!|<>~&])")
LINT_ONLY = ("lint", "format")
LABEL_PREFIX = "ci:"
CONTROL_LABELS = ("ci:full", "ci:skip")
# Matched whole, with `fullmatch`: `$` would let a trailing newline through,
# and a name reaches `$GITHUB_OUTPUT`.
AREA_NAME = re.compile(r"[a-z][a-z0-9]*(?:-[a-z0-9]+)*")
MAKE_TARGET = re.compile(r"[a-z][a-z0-9-]*")


class ScopeError(ValueError):
    """A scope file, an event or a changed-file list this cannot read."""


# --- the scope file ---------------------------------------------------------


@dataclass(frozen=True)
class Area:
    name: str
    description: str
    paths: tuple[str, ...]
    targets: dict[str, tuple[str, ...]]


@dataclass(frozen=True)
class Scopes:
    """The checks a narrowed run keeps, the paths that widen one, the areas."""

    always: dict[str, tuple[str, ...]] = field(default_factory=dict)
    widen: tuple[str, ...] = ()
    areas: dict[str, Area] = field(default_factory=dict)


def _strings(table: dict[str, object], key: str, where: str) -> tuple[str, ...]:
    value = table.get(key, [])
    if not isinstance(value, list) or not all(isinstance(v, str) for v in value):
        raise ScopeError(f"{where}: {key} must be a list of strings")
    return tuple(value)


def _targets(table: dict[str, object], where: str) -> dict[str, tuple[str, ...]]:
    targets = {step: _strings(table, step, where) for step in STEPS}
    for names in targets.values():
        for name in names:
            if not MAKE_TARGET.fullmatch(name):
                raise ScopeError(f"{where}: {name!r} is not a make target")
    return targets


def load_scopes(path: Path) -> Scopes:
    """The scope file, or no areas at all when there is none."""
    if not path.exists():
        return Scopes()
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8"))
    except tomllib.TOMLDecodeError as error:
        raise ScopeError(f"{path}: {error}") from error
    known = {"always", "widen", "areas"}
    if unknown := sorted(set(data) - known):
        raise ScopeError(f"{path}: unknown table(s) {', '.join(unknown)}")
    always = data.get("always", {})
    widen = data.get("widen", {})
    areas = data.get("areas", {})
    for name, table in (("always", always), ("widen", widen), ("areas", areas)):
        if not isinstance(table, dict):
            raise ScopeError(f"{path}: [{name}] must be a table")
    areas_out: dict[str, Area] = {}
    for name, table in areas.items():
        where = f"{path}: [areas.{name}]"
        if not AREA_NAME.fullmatch(name):
            raise ScopeError(f"{where}: not an area name")
        if LABEL_PREFIX + name in CONTROL_LABELS:
            raise ScopeError(f"{where}: would reuse the {LABEL_PREFIX}{name} label")
        if not isinstance(table, dict):
            raise ScopeError(f"{where} must be a table")
        description = table.get("description", "")
        if not isinstance(description, str) or not description:
            raise ScopeError(f"{where}: description must be a non-empty string")
        paths = _strings(table, "paths", where)
        if not paths:
            raise ScopeError(f"{where}: paths must name at least one path")
        areas_out[name] = Area(name, description, paths, _targets(table, where))
    return Scopes(
        always=_targets(always, f"{path}: [always]"),
        widen=_strings(widen, "paths", f"{path}: [widen]"),
        areas=areas_out,
    )


@dataclass(frozen=True)
class Settings:
    """What `.github/ci.toml` sets: how a push to `main` treats a proof.

    `path` names where it was read from, for a note; `reason`, when set, is why
    `main` is "full" although no file said so. Neither takes part in equality."""

    main: str = "trust"
    path: str = field(default=str(SETTINGS), compare=False)
    reason: str = field(default="", compare=False)


@dataclass(frozen=True)
class Job:
    """A slow job of `.github/ci.toml`: the paths that start it, in the
    `matches` syntax, and the make targets it runs."""

    name: str
    paths: tuple[str, ...]
    targets: tuple[str, ...]


# The most files a pull request may change and still be narrowed to them.
DEFAULT_MAX_FILES = 200


@dataclass(frozen=True)
class Narrow:
    """The `[narrow]` table of `.github/ci.toml`: when a pull request's changed
    files stand for the run.

    `widen` lists the globs, in the `matches` syntax, of the files whose change
    can alter what a linter says about a file it did not change, and `max_files`
    is the most files a narrowed run lists. A configuration with no `[narrow]`
    table holds `None` instead, which never narrows; `widen = []` is the explicit
    opt-in to narrowing with no widening path."""

    widen: tuple[str, ...] = ()
    max_files: int = DEFAULT_MAX_FILES


@dataclass(frozen=True)
class Schedule:
    """The `[schedule]` table of `.github/ci.toml`: which scheduled run is the
    full one and which slow jobs the other scheduled runs leave out.

    `full` is the cron expression, as `ci.yml` writes it, whose run checks
    everything. `weekly` names the slow jobs the weekly run runs when `main` did
    not move, and `monthly` those only the `full` run runs. A configuration with
    no `[schedule]` table holds `None` instead, which makes every scheduled run a
    full run."""

    full: str
    weekly: tuple[str, ...] = ()
    monthly: tuple[str, ...] = ()


@dataclass(frozen=True)
class Config:
    """All of `.github/ci.toml`: the proof setting, the slow jobs by name, the
    workflows only CI can run, as repository-relative paths, and how a pull
    request is narrowed, `None` when the file has no `[narrow]` table, and the
    extra condition a project joins to a gate step's, by gate output, and the
    scheduled runs' split of the slow jobs, `None` when the file has no
    `[schedule]` table, and how a gate target runs: `make`, or `commands`, the
    command `.agents/project.toml` maps it to, with the gate's own `steps`
    (tools/ci/targets.py)."""

    proof: Settings = field(default_factory=Settings)
    jobs: dict[str, Job] = field(default_factory=dict)
    ci_only: tuple[str, ...] = ()
    narrow: Narrow | None = None
    gate_conditions: Mapping[str, str] = field(default_factory=dict)
    schedule: Schedule | None = None
    runner: str = "make"
    steps: Mapping[str, tuple[str, ...]] | None = None


def _table(value: object, where: str) -> dict[str, object]:
    if not isinstance(value, dict):
        raise ScopeError(f"{where} must be a table")
    return value


def _unknown_keys(table: dict[str, object], known: set[str], where: str) -> None:
    if unknown := sorted(set(table) - known):
        raise ScopeError(f"{where}: unknown key(s) {', '.join(unknown)}")


def _words(value: object, where: str, key: str) -> tuple[str, ...]:
    """`value` as a non-empty list of non-empty strings, refused naming `where`
    and `key`."""
    if (
        not isinstance(value, list)
        or not value
        or not all(isinstance(word, str) and word for word in value)
    ):
        raise ScopeError(f"{where} {key} must be a non-empty list of non-empty strings")
    return tuple(value)


def _proof(data: dict[str, object], name: str) -> Settings:
    proof = _table(data.get("proof", {}), f"{name}: [proof]")
    _unknown_keys(proof, {"main"}, f"{name}: [proof]")
    main = proof.get("main", Settings.main)
    if not isinstance(main, str) or main not in MAIN_POLICIES:
        allowed = " or ".join(repr(policy) for policy in MAIN_POLICIES)
        raise ScopeError(f"{name}: [proof] main must be {allowed}, not {main!r}")
    return Settings(main=main, path=name)


def _path_problem(path: str) -> str:
    """Why `path` can never match a changed file as `matches` reads it, or "".

    A changed file's path is relative to the repository root and in normal form,
    so a glob that is not would match nothing, silently."""
    if path.startswith("/"):
        return "it is absolute"
    if path.startswith("!"):
        return "a leading ! negates nothing here"
    if path == ".." or path.startswith("../"):
        return "it climbs out of the repository"
    if (normal := posixpath.normpath(path)) != path:
        return f"it is written {normal!r} in normal form"
    return ""


def _jobs(data: dict[str, object], name: str) -> dict[str, Job]:
    jobs: dict[str, Job] = {}
    # Which job runs each target: a target belongs to one job, so a proof of it
    # skips one runner and a verify runs it once.
    owner: dict[str, str] = {}
    # A job's targets are leaves: a proof names leaves, and is compared with them
    # as written, so an aggregate here could never be proven.
    aggregates = {*AGGREGATES, "check"}
    for job, value in _table(data.get("jobs", {}), f"{name}: [jobs]").items():
        where = f"{name}: [jobs.{job}]"
        if not AREA_NAME.fullmatch(job):
            raise ScopeError(f"{where}: not a job name")
        table = _table(value, where)
        _unknown_keys(table, {"paths", "targets"}, where)
        paths = _words(table.get("paths"), where, "paths")
        for path in paths:
            if why := _path_problem(path):
                raise ScopeError(
                    f"{where} paths: {path!r} must be a plain path within the"
                    f" repository: {why}"
                )
        targets = _words(table.get("targets"), where, "targets")
        for target in targets:
            if not MAKE_TARGET.fullmatch(target):
                raise ScopeError(f"{where} targets: {target!r} is not a make target")
            if target in aggregates:
                raise ScopeError(
                    f"{where} targets: {target!r} is a gate aggregate; name its leaves"
                )
            if owner.get(target) == job:
                raise ScopeError(f"{where} targets: {target!r} is named twice")
            if target in owner:
                raise ScopeError(
                    f"{where} targets: {target!r} is named in [jobs.{owner[target]}]"
                    " too"
                )
            owner[target] = job
        jobs[job] = Job(job, paths, targets)
    return jobs


def _ci_only(data: dict[str, object], name: str) -> tuple[str, ...]:
    where = f"{name}: [ci_only]"
    table = _table(data.get("ci_only", {}), where)
    _unknown_keys(table, {"workflows"}, where)
    workflows = table.get("workflows", [])
    if not isinstance(workflows, list) or not all(
        isinstance(word, str) and word for word in workflows
    ):
        raise ScopeError(f"{where} workflows must be a list of non-empty strings")
    return tuple(workflows)


def _narrow(data: dict[str, object], name: str) -> Narrow | None:
    if "narrow" not in data:
        return None
    where = f"{name}: [narrow]"
    table = _table(data["narrow"], where)
    _unknown_keys(table, {"widen", "max_files"}, where)
    widen = table.get("widen", [])
    if not isinstance(widen, list) or not all(
        isinstance(path, str) and path for path in widen
    ):
        raise ScopeError(f"{where} widen must be a list of non-empty strings")
    for path in widen:
        if why := _path_problem(path):
            raise ScopeError(
                f"{where} widen: {path!r} must be a plain path within the"
                f" repository: {why}"
            )
    max_files = table.get("max_files", DEFAULT_MAX_FILES)
    # A bool is an int in Python, and `true` would be a cap of one.
    if not isinstance(max_files, int) or isinstance(max_files, bool) or max_files < 1:
        raise ScopeError(f"{where} max_files must be a positive integer")
    return Narrow(tuple(widen), max_files)


def _schedule(
    data: dict[str, object], name: str, jobs: dict[str, Job]
) -> Schedule | None:
    if "schedule" not in data:
        return None
    where = f"{name}: [schedule]"
    table = _table(data["schedule"], where)
    _unknown_keys(table, {"full", "weekly", "monthly"}, where)
    full = table.get("full")
    if not isinstance(full, str) or not full.strip() or full.splitlines() != [full]:
        raise ScopeError(f"{where} full must be a non-empty single-line cron string")
    lists: dict[str, tuple[str, ...]] = {}
    for key in ("weekly", "monthly"):
        names = table.get(key, [])
        if not isinstance(names, list) or not all(
            isinstance(word, str) and word for word in names
        ):
            raise ScopeError(f"{where} {key} must be a list of non-empty strings")
        for job in names:
            if job not in jobs:
                raise ScopeError(f"{where} {key}: {job!r} has no [jobs.{job}] table")
        if len(set(names)) != len(names):
            raise ScopeError(f"{where} {key} names a job twice")
        lists[key] = tuple(names)
    if both := sorted(set(lists["weekly"]) & set(lists["monthly"])):
        raise ScopeError(f"{where}: {', '.join(both)} named in both weekly and monthly")
    return Schedule(full, lists["weekly"], lists["monthly"])


# How a gate target runs: `make <target>`, or the command the overlay's
# [commands.make] table maps it to, in a repository without a Makefile.
RUNNERS = ("make", "commands")


def _gate_runner(
    data: dict[str, object], name: str
) -> tuple[str, dict[str, tuple[str, ...]] | None]:
    """`[gate] runner` and, for `commands`, the `[gate.steps]` table: each gate
    step's leaf targets, which a Makefile's `ci-steps` lists where there is one.
    Every step is named, an empty list for a step with nothing to run."""
    gate = _table(data.get("gate", {}), f"{name}: [gate]")
    runner = gate.get("runner", "make")
    if runner not in RUNNERS:
        raise ScopeError(f"{name}: [gate] runner must be one of {', '.join(RUNNERS)}")
    assert isinstance(runner, str)
    if runner == "make":
        if "steps" in gate:
            raise ScopeError(
                f'{name}: [gate.steps] is read only with runner = "commands"; '
                "make lists the steps with `make -s ci-steps`"
            )
        return runner, None
    where = f"{name}: [gate.steps]"
    if "steps" not in gate:
        raise ScopeError(f'{where} is required with runner = "commands"')
    table = _table(gate["steps"], where)
    _unknown_keys(table, set(STEP_NAMES), where)
    if missing := [step for step in STEP_NAMES if step not in table]:
        raise ScopeError(f"{where}: no key for {', '.join(missing)}")
    steps: dict[str, tuple[str, ...]] = {}
    for step in STEP_NAMES:
        value = table[step]
        if not isinstance(value, list) or not all(
            isinstance(leaf, str) and MAKE_TARGET.fullmatch(leaf) for leaf in value
        ):
            raise ScopeError(f"{where} {step} must be a list of target names")
        if len(set(value)) != len(value):
            raise ScopeError(f"{where} {step} names a target twice")
        steps[step] = tuple(value)
    return runner, steps


def _gate_conditions(data: dict[str, object], name: str) -> dict[str, str]:
    gate = _table(data.get("gate", {}), f"{name}: [gate]")
    _unknown_keys(gate, {"conditions", "runner", "steps"}, f"{name}: [gate]")
    where = f"{name}: [gate.conditions]"
    table = _table(gate.get("conditions", {}), where)
    _unknown_keys(table, set(GATE_CONDITION_KEYS), where)
    conditions: dict[str, str] = {}
    for key, value in table.items():
        if (
            not isinstance(value, str)
            or not value.strip()
            or value.splitlines() != [value]
        ):
            raise ScopeError(f"{where} {key} must be a non-empty single-line string")
        if problem := _condition_problem(value):
            raise ScopeError(f"{where} {key} {problem}")
        conditions[key] = value
    return conditions


# GitHub's status functions. One anywhere in a step's `if:` drops the implicit
# success() check, so the step would run after a failed or cancelled step.
STATUS_FUNCTIONS = re.compile(r"\b(?:always|success|failure|cancelled)\s*\(")


def _condition_problem(value: str) -> str:
    """Why `value` could loosen the step it is joined to, or "" when it can only
    narrow it. It is pasted into `if: <plan's condition> && (<value>)`, so it
    must be one balanced expression: parentheses that never close the one
    around it, no `${{ }}` template, which would make the whole `if:` a string
    and always true, no status function, no control character, and no `#`,
    where YAML would cut the line. Quotes are GitHub's '...' literals, with ''
    inside one for a quote: their parentheses and words are not read, but a
    template or a `#` inside one still counts, since both act first."""
    if any(unicodedata.category(char) == "Cc" for char in value):
        return "holds a control character"
    depth = 0
    outside: list[str] = []
    in_literal = False
    index = 0
    while index < len(value):
        char = value[index]
        if in_literal:
            if char == "'":
                if value[index + 1 : index + 2] == "'":
                    index += 2
                    continue
                in_literal = False
            index += 1
            continue
        if char == "'":
            in_literal = True
        elif char == "(":
            depth += 1
        elif char == ")":
            depth -= 1
            if depth < 0:
                return "closes a parenthesis it did not open"
        outside.append(char)
        index += 1
    if in_literal:
        return "leaves a '...' literal open"
    if depth:
        return "leaves a parenthesis open"
    # A template and a comment act before GitHub parses a literal, so they are
    # refused anywhere, quoted or not.
    if "${{" in value or "}}" in value:
        return "must be a bare expression, not a ${{ }} template"
    if "#" in value:
        return "holds a #, where YAML would cut the line"
    if STATUS_FUNCTIONS.search("".join(outside)):
        return "calls a status function, which drops the implicit success() check"
    return ""


def _tables(text: str, name: str) -> dict[str, object]:
    """The tables of the configuration in `text`, each one this file may hold."""
    try:
        data = tomllib.loads(text)
    except tomllib.TOMLDecodeError as error:
        raise ScopeError(f"{name}: {error}") from error
    if unknown := sorted(
        set(data) - {"proof", "jobs", "ci_only", "narrow", "gate", "schedule"}
    ):
        raise ScopeError(f"{name}: unknown table(s) {', '.join(unknown)}")
    return data


def parse_proof(text: str, name: str) -> Settings:
    """The proof setting in `text`, a file named `name` in every error.

    As strict as `parse_config` about the file's tables and about `[proof]`, but
    it never looks inside the job table: a push reads this from `main` as it was
    before the merge, whose job table may be in a format this parser no longer
    reads, and uses nothing else from that copy. The same goes for `[ci_only]`."""
    return _proof(_tables(text, name), name)


def parse_config(text: str, name: str) -> Config:
    """Everything in `text`, a file named `name` in every error: `[proof]`, the
    `[jobs.<name>]` tables, `[ci_only]`, the workflows only CI can run, and
    `[narrow]`, what widens a pull request's changed files to the whole tree, and
    `[gate.conditions]`, the extra condition of a gate step, `[gate] runner`
    and `[gate.steps]`, how a gate target runs, and `[schedule]`,
    which scheduled run is the full one and which slow jobs the others run.

    Strict: a table or key it does not know, a value of the wrong type, an empty
    or malformed list, a job name that is not a name, a path no changed file can
    match, a target that is not a make target's name or that two places name, is
    an error naming the file, the table and the key, so a typo cannot silently
    leave a protection off or a job unplanned. Whether each target is one the
    Makefile has is the repository's own test, which runs make."""
    data = _tables(text, name)
    jobs = _jobs(data, name)
    runner, steps = _gate_runner(data, name)
    return Config(
        proof=_proof(data, name),
        jobs=jobs,
        ci_only=_ci_only(data, name),
        narrow=_narrow(data, name),
        gate_conditions=_gate_conditions(data, name),
        schedule=_schedule(data, name, jobs),
        runner=runner,
        steps=steps,
    )


def load_config(path: Path) -> Config:
    """The configuration file, or the defaults, no job at all, when there is none."""
    if not path.exists():
        return Config(proof=Settings(path=str(path)))
    return parse_config(path.read_text(encoding="utf-8"), str(path))


def load_settings(path: Path) -> Settings:
    """The proof setting of the configuration file, or the default."""
    return load_config(path).proof


@cache
def _pattern(glob: str) -> re.Pattern[str]:
    """`**` matches across directories, `**/` also none, `*` and `?` within one."""
    out, index = [], 0
    while index < len(glob):
        if glob.startswith("**/", index):
            out.append("(?:.*/)?")
            index += 3
        elif glob.startswith("**", index):
            out.append(".*")
            index += 2
        elif glob[index] == "*":
            out.append("[^/]*")
            index += 1
        elif glob[index] == "?":
            out.append("[^/]")
            index += 1
        else:
            out.append(re.escape(glob[index]))
            index += 1
    return re.compile("".join(out), re.DOTALL)


def matches(glob: str, path: str) -> bool:
    return _pattern(glob).fullmatch(path) is not None


def _any(globs: Iterable[str], path: str) -> bool:
    return any(matches(glob, path) for glob in globs)


# --- the scheduled runs -----------------------------------------------------

# A weekly run checks in full only when its commit is younger than this. The
# eighth day is slack for a cron GitHub starts late: a run that starts later
# after its cron than the previous week's did would otherwise class as quiet a
# commit merged in between.
MOVED_WITHIN = timedelta(days=8)


def scheduled_run(
    payload: Mapping[str, object],
    schedule: Schedule | None,
    committed: datetime,
    now: datetime,
) -> str:
    """How a scheduled run runs: `full`, `moved` or `quiet`.

    The cron the payload names, when it is `schedule.full`, is the monthly run;
    a payload naming none, or no `[schedule]` table, is a full run too. Any
    other cron is the weekly run: `moved` when the checked-out commit's
    `committed` date is under eight days before `now`, else `quiet`. Both are
    timezone-aware; the function reads neither git nor a clock."""
    cron = payload.get("schedule")
    if schedule is None or not isinstance(cron, str) or cron == schedule.full:
        return "full"
    return "moved" if now - committed < MOVED_WITHIN else "quiet"


@dataclass(frozen=True)
class Scheduled:
    """A scheduled run's verdict from `scheduled_run`, with the `[schedule]`
    table whose lists `plan_jobs` splits the slow jobs by."""

    run: str
    schedule: Schedule | None = None
    # Set when the verdict has a reason of its own (a missing `--now`).
    reason: str = ""


def _scheduled_reason(payload: Mapping[str, object], scheduled: Scheduled) -> str:
    if scheduled.reason:
        return scheduled.reason
    if scheduled.run != "full":
        return _SCHEDULE_REASON[scheduled.run]
    if scheduled.schedule is None:
        return _SCHEDULE_REASON["no table"]
    if not isinstance(payload.get("schedule"), str):
        return _SCHEDULE_REASON["no cron"]
    return _SCHEDULE_REASON["full"]


_SCHEDULE_REASON = {
    "full": "The monthly scheduled run runs the full gate.",
    "no table": "ci.toml has no [schedule] table, so every scheduled run runs the"
    " full gate.",
    "no cron": "The scheduled event names no cron, so the full gate runs.",
    "moved": "The weekly scheduled run: main moved in the last eight days, so"
    " the full gate runs.",
    "quiet": "The weekly scheduled run: main has not moved in eight days, so"
    " the gate did not run.",
}


# --- the decision -----------------------------------------------------------


@dataclass(frozen=True)
class Decision:
    # full, narrowed, lint, skip, quiet (a weekly run, main unmoved), proven (a
    # push to main merging a pull request whose head carries a proof, under
    # `[proof] main = "skip-proven"`)
    mode: str
    targets: dict[str, tuple[str, ...]]
    areas: tuple[str, ...] = ()
    reason: str = ""
    # What the adapter check runs: its target, or nothing when a proof names it.
    agents: tuple[str, ...] = (ADAPTER_CHECK,)

    @property
    def setup(self) -> bool:
        """Whether anything is left to run, so the setup action must."""
        return bool(self.agents) or any(self.targets.values())


def _full(reason: str) -> Decision:
    return Decision(
        "full", {step: (target,) for step, target in STEPS.items()}, reason=reason
    )


def _pull_request(payload: Mapping[str, object]) -> dict[str, object]:
    """The pull request a `pull_request` event's payload carries."""
    pull_request = payload.get("pull_request")
    if not isinstance(pull_request, dict):
        raise ScopeError("a pull_request event without a pull_request object")
    return pull_request


def _labels(pull_request: dict[str, object]) -> list[str]:
    labels = pull_request.get("labels") or []
    if not isinstance(labels, list):
        raise ScopeError("the pull request's labels are not a list")
    return [
        label["name"]
        for label in labels
        if isinstance(label, dict) and isinstance(label.get("name"), str)
    ]


def _expand(
    targets: Mapping[str, Sequence[str]], steps: Mapping[str, Sequence[str]]
) -> dict[str, tuple[str, ...]]:
    """Each step's targets as leaves: an aggregate stands for its step's leaves
    in `steps`, any other target is a leaf already. Order is kept and a leaf is
    listed once."""
    aggregates = AGGREGATES
    expanded: dict[str, tuple[str, ...]] = {}
    for step, names in targets.items():
        leaves: list[str] = []
        for name in names:
            if name not in aggregates:
                leaves.append(name)
            elif aggregates[name] in steps:
                leaves.extend(steps[aggregates[name]])
            else:
                raise ScopeError(f"the steps have no line for {aggregates[name]}")
        expanded[step] = tuple(dict.fromkeys(leaves))
    return expanded


def leaves_left(
    targets: Mapping[str, Sequence[str]],
    steps: Mapping[str, Sequence[str]],
    proof: Proof,
) -> dict[str, tuple[str, ...]]:
    """Each step's targets as the leaves the proof does not name.

    A target that is a step's aggregate (`lint`, `format-check`, ...) stands
    for that step's leaves in `steps`, as `make -s ci-steps` prints them; any
    other target is a leaf already, `agents-check` included. Order is kept and
    a leaf is listed once. A step left with no leaf is empty: the gate skips it.
    """
    proven = set(proof.targets)
    return {
        step: tuple(leaf for leaf in leaves if leaf not in proven)
        for step, leaves in _expand(targets, steps).items()
    }


def decide(
    event_name: str,
    payload: dict[str, object],
    changed_files: Sequence[str] | None,
    scopes: Scopes,
    *,
    steps: Mapping[str, Sequence[str]] | None = None,
    proof: Proof | None = None,
    scheduled: Scheduled | None = None,
    honor_skip: bool = True,
) -> Decision:
    """What the gate runs for this event; `changed_files` is None when the
    pull request's changed files could not be listed.

    A `ci:skip` label skips the gate unless `honor_skip` is false, as it is
    when the plan reads no proof: the decision is then the one the pull request
    would get without the label, and its reason names the ignored label.

    A schedule event whose `scheduled` verdict is `quiet` runs nothing: mode
    `quiet`, every step and the adapter check empty. `full` and `moved` run the
    full gate, and a schedule event ignores `proof`.

    A `proof`, already checked to be for the tree under test, removes from the
    decision the leaves it names, whatever decided them -- never adds one. It
    needs `steps`, the leaves of every step as `make -s ci-steps` prints them;
    given `steps`, the adapter check is their `agents` line, else `ADAPTER_CHECK`."""
    if event_name == "schedule" and scheduled and scheduled.run == "quiet":
        return Decision(
            "quiet",
            dict.fromkeys(STEPS, ()),
            agents=(),
            reason=_scheduled_reason(payload, scheduled),
        )
    decision = _decide(event_name, payload, changed_files, scopes, honor_skip)
    if not honor_skip and event_name == "pull_request":
        if "ci:skip" in _labels(_pull_request(payload)):
            decision = replace(
                decision,
                reason="The ci:skip label is ignored without a proof to read. "
                + decision.reason,
            )
    if event_name == "schedule":
        proof = None
        if scheduled:
            decision = replace(decision, reason=_scheduled_reason(payload, scheduled))
    if steps is not None:
        # The adapter check is the steps' own `agents` line, never a constant.
        if "agents" not in steps:
            raise ScopeError("the steps have no line for agents")
        decision = replace(decision, agents=tuple(steps["agents"]))
    if proof is None:
        return decision
    if steps is None:
        raise ScopeError("a proof needs the steps' leaves to compare against")
    targets = leaves_left(decision.targets, steps, proof)
    agents = leaves_left({"agents": decision.agents}, steps, proof)["agents"]
    # Only a step that had leaves to run can be skipped by the proof.
    before = _expand(decision.targets, steps)
    skipped = [step for step, leaves in before.items() if leaves and not targets[step]]
    if decision.agents and not agents:
        skipped.insert(0, "agents")
    return replace(
        decision,
        targets=targets,
        agents=agents,
        reason=f"{decision.reason} The proof for tree {proof.tree} skipped"
        f" {', '.join(skipped) if skipped else 'no step'}; the other steps run"
        " only their unproven leaves.",
    )


@dataclass(frozen=True)
class Reach:
    """Where a list of changed files falls in the scope file.

    `widening` is the first changed file, in sorted order, under a `[widen]`
    path, and `unowned` the first, in the list's order, under no area's paths;
    either one makes the run the full gate. `touched` is every area a changed
    file falls under."""

    widening: str | None
    unowned: str | None
    touched: frozenset[str]


def _reach(changed_files: Sequence[str], scopes: Scopes) -> Reach:
    widening = sorted(f for f in changed_files if _any(scopes.widen, f))
    unowned: str | None = None
    touched: set[str] = set()
    for path in changed_files:
        owners = {a.name for a in scopes.areas.values() if _any(a.paths, path)}
        if not owners and unowned is None:
            unowned = path
        touched |= owners
    return Reach(widening[0] if widening else None, unowned, frozenset(touched))


def _decide(
    event_name: str,
    payload: dict[str, object],
    changed_files: Sequence[str] | None,
    scopes: Scopes,
    honor_skip: bool = True,
) -> Decision:
    if event_name != "pull_request":
        return _full(f"A {event_name} event runs the full gate.")
    pull_request = _pull_request(payload)
    labels = _labels(pull_request)
    if "ci:skip" in labels and honor_skip:
        return Decision(
            "skip", dict.fromkeys(STEPS, ()), reason="ci:skip skips the gate."
        )
    if pull_request.get("draft") is True and "ci:full" not in labels:
        return Decision(
            "lint",
            {step: (STEPS[step],) if step in LINT_ONLY else () for step in STEPS},
            reason="A draft runs lint and formatting only; ci:full or marking"
            " it ready runs the rest.",
        )
    if "ci:full" in labels:
        return _full("ci:full runs the full gate.")

    asked = [
        label[len(LABEL_PREFIX) :]
        for label in labels
        if label.startswith(LABEL_PREFIX) and label[len(LABEL_PREFIX) :] in scopes.areas
    ]
    unknown = sorted(
        label
        for label in labels
        if label.startswith(LABEL_PREFIX)
        and label not in CONTROL_LABELS
        and label[len(LABEL_PREFIX) :] not in scopes.areas
    )
    note = f" Ignored the unknown label(s) {', '.join(unknown)}." if unknown else ""
    if not asked:
        return _full("No area label: the full gate." + note)
    if changed_files is None:
        return _full("The changed files could not be listed: the full gate." + note)
    reach = _reach(changed_files, scopes)
    if reach.widening:
        return _full(
            f"{reach.widening} changes what every check runs on: the full gate." + note
        )
    if reach.unowned:
        return _full(f"{reach.unowned} is in no area: the full gate." + note)
    touched = reach.touched

    chosen = [name for name in scopes.areas if name in touched or name in asked]
    targets: dict[str, tuple[str, ...]] = {}
    for step in STEPS:
        names: list[str] = list(scopes.always.get(step, ()))
        for name in chosen:
            names.extend(scopes.areas[name].targets[step])
        targets[step] = tuple(dict.fromkeys(names))
    added = sorted(touched - set(asked))
    return Decision(
        "narrowed",
        targets,
        areas=tuple(chosen),
        reason=f"Narrowed to {', '.join(chosen)}"
        + (f", {', '.join(added)} for the files it changes" if added else "")
        + "."
        + note,
    )


# --- the slow jobs ------------------------------------------------------------


def _parsed(text: str | None) -> dict[str, object] | None:
    if text is None:
        return None
    try:
        return tomllib.loads(text)
    except tomllib.TOMLDecodeError:
        return None


def job_changes(
    changed_files: Sequence[str], before: str | None, after: str | None
) -> list[str]:
    """The changed files a slow job's paths are matched against: `changed_files`
    less `.github/ci.toml` when `before` and `after`, its text on each side,
    parse to the same tables. An edit to its comments or layout alone then
    starts no slow job; a side that is missing or does not parse counts as a
    change."""
    name = SETTINGS.as_posix()
    if name in changed_files:
        old = _parsed(before)
        if old is not None and old == _parsed(after):
            return [path for path in changed_files if path != name]
    return list(changed_files)


def settings_at(root: Path, revision: str) -> str | None:
    """`.github/ci.toml` as `revision` holds it, the index for an empty one;
    None when it does not hold the file."""
    result = _git(root, "show", f"{revision}:{SETTINGS.as_posix()}")
    if result.returncode != 0:
        return None
    return result.stdout.decode(errors="replace")


def plan_jobs(
    event_name: str,
    payload: Mapping[str, object],
    changed_files: Sequence[str] | None,
    jobs: Mapping[str, Job],
    *,
    proof: Proof | None = None,
    scheduled: Scheduled | None = None,
    honor_skip: bool = True,
) -> dict[str, tuple[str, ...]]:
    """The targets each slow job runs for this event, by job, in table order; a
    job with none is not started. `changed_files` is None when they could not be
    listed.

    The rules, in order: a pull request labeled `ci:skip` names nothing (the
    workflow does not plan it at all), unless `honor_skip` is false; a draft without `ci:full` names nothing;
    a pull request labeled `ci:full` names every target, a draft's too. A pull
    request otherwise, and a push, name a job's targets when a changed file is
    under its paths, or when the changed files are unknown. Any other event --
    a scheduled run, a manual run, one added to the workflow later -- names
    every target, as it runs the full gate. An area label never narrows a job:
    the job runs by its own paths.

    A schedule event with a `scheduled` verdict splits the jobs by its
    `[schedule]` table: `moved` names every job but the `monthly` ones, `quiet`
    only the `weekly` ones, `full` all of them, and none reads the proof.

    A `proof`, the one `proof_for_event` honors for this event, then drops from
    each job the targets it names. A job's targets are leaves, as `_jobs`
    holds them, so they are compared with the proof's as written, never
    expanded as the gate's aggregates are. A full run never reads the proof, even one passed here."""
    every = {name: job.targets for name, job in jobs.items()}
    if event_name == "pull_request":
        pull_request = _pull_request(payload)
        labels = _labels(pull_request)
        if "ci:skip" in labels and honor_skip:
            return dict.fromkeys(jobs, ())
        if pull_request.get("draft") is True and "ci:full" not in labels:
            return dict.fromkeys(jobs, ())
        if "ci:full" in labels:
            return every
    elif event_name == "schedule" and scheduled and scheduled.schedule:
        listed = scheduled.schedule
        if scheduled.run == "moved":
            return {n: () if n in listed.monthly else t for n, t in every.items()}
        if scheduled.run == "quiet":
            return {n: t if n in listed.weekly else () for n, t in every.items()}
        return every
    elif event_name != "push":
        return every
    if changed_files is None:
        named = every
    else:
        named = {
            name: job.targets
            if any(_any(job.paths, path) for path in changed_files)
            else ()
            for name, job in jobs.items()
        }
    if proof is None:
        return named
    proven = set(proof.targets)
    return {
        name: tuple(target for target in targets if target not in proven)
        for name, targets in named.items()
    }


# --- the proof ----------------------------------------------------------------

# The events whose commit messages the gate may read a proof from. A pull request
# also has to pass the fork rule; an event not listed counts no proof.
PROOF_EVENTS = ("pull_request", "push")


def _git(root: Path, *args: str) -> subprocess.CompletedProcess[bytes]:
    return subprocess.run(
        ["git", "-C", str(root), *args], capture_output=True, check=False
    )


def _git_output(root: Path, *args: str) -> str:
    result = _git(root, *args)
    if result.returncode != 0:
        detail = result.stderr.decode(errors="replace").strip()
        raise ScopeError(f"git {' '.join(args)}: {detail or 'failed'}")
    return result.stdout.decode(errors="replace")


def tree_under_test(root: Path = Path()) -> str:
    """The tree of the checked-out commit: the only one a proof counts for."""
    return _git_output(root, "rev-parse", "HEAD^{tree}").strip()


# Why `main` before the push cannot be found below the pushed commit.
NO_FIRST_PARENT = "the pushed commit has no first parent in this checkout"
NOT_BEFORE = (
    "the commit main pointed at before the push is not on the pushed commit's"
    " first-parent chain in this checkout"
)
# How far down the pushed commit's first parents `before` is looked for. A
# native stack's merge pushes one merge commit per layer, and a rebase merge one
# commit per commit of the branch; the workflow deepens the checkout this far
# when the first parent is not `before`.
FIRST_PARENT_REACH = 50


def push_base(root: Path, before: object) -> tuple[str, str]:
    """The revision that stands for `main` before the push, and "" -- or "" and
    why there is none.

    It is `HEAD^1` when the pushed commit's first parent is `before`, the commit
    `main` pointed at before the push (the push payload's): a merge commit, a
    squash merge and a push of one commit. Otherwise it is `before` itself when
    `before` is on the pushed commit's first-parent chain, at most
    `FIRST_PARENT_REACH` commits down, as far as the checkout holds it: a native
    stack's merge, which pushes a merge commit per layer, a rebase merge and a
    push of several commits. Neither pushed commit wrote `before`, so the setting
    read from it is still the one `main` had. `NO_FIRST_PARENT` when the checkout
    has no first parent, `NOT_BEFORE` when `before` names no commit on that
    chain (a new branch has all zeros)."""
    parent = _git(root, "rev-parse", "-q", "--verify", "HEAD^1^{commit}")
    if parent.returncode != 0:
        return "", NO_FIRST_PARENT
    if not isinstance(before, str) or not before:
        return "", NOT_BEFORE
    if parent.stdout.decode().strip() == before:
        return "HEAD^1", ""
    chain = _git(
        root,
        "rev-list",
        "--first-parent",
        f"--max-count={FIRST_PARENT_REACH + 1}",
        "HEAD",
    )
    if chain.returncode == 0 and before in chain.stdout.decode().split()[1:]:
        return before, ""
    return "", NOT_BEFORE


def _first_parent_problem(root: Path, before: object) -> str:
    """Why no revision stands for `main` before the push, or "" (`push_base`)."""
    return push_base(root, before)[1]


def settings_before_merge(
    root: Path = Path(), path: Path = SETTINGS, before: object = None
) -> Settings:
    """The settings as `main` held them before the push.

    A push is decided by the setting `main` had before the push, so a change to
    the setting applies only once it has landed, and the push that changes it
    cannot decide for itself. The checkout holds that state as the revision
    `push_base` names: the pushed commit's first parent when that is `before`,
    else `before` itself when it is on the pushed commit's first-parent chain,
    which a native stack's merge, a rebase merge or a push of several commits
    leaves. `path` is relative to the repository. A base with no such file gives
    the defaults. A push with no first parent, a `before` that is not on the
    chain or names no commit (a new branch has all zeros), or a file the
    checkout cannot read, gives "full", with the reason."""
    base, problem = push_base(root, before)
    name = f"{base or 'HEAD^1'}:{path.as_posix()}"

    def full(why: str) -> Settings:
        return Settings(main="full", path=name, reason=why)

    if problem:
        return full(
            f"{problem}, so there is no setting to read"
            if problem == NO_FIRST_PARENT
            else f"{problem}, so the setting cannot be read from before it"
        )
    listing = _git(root, "ls-tree", "-z", "--full-tree", base, "--", path.as_posix())
    if listing.returncode != 0:
        return full(f"{name} cannot be listed: {_first_line(listing.stderr)}")
    if not listing.stdout:
        return Settings(path=name)
    shown = _git(root, "show", name)
    if shown.returncode != 0:
        return full(f"{name} cannot be read: {_first_line(shown.stderr)}")
    try:
        text = shown.stdout.decode("utf-8")
    except UnicodeDecodeError as error:
        raise ScopeError(f"{name}: not UTF-8 text") from error
    return parse_proof(text, name)


def _first_line(output: bytes) -> str:
    lines = output.decode(errors="replace").strip().splitlines()
    return lines[0] if lines else "failed"


def candidate_messages(root: Path = Path()) -> list[tuple[str, str]]:
    """`(commit, message)` for the checked-out commit and, when it is a merge
    commit, its second parent: a pull request's head, in a checkout of its merge
    commit. Without a second parent, or with one the checkout does not have, the
    checked-out commit is the only candidate."""
    commits = [_git_output(root, "rev-parse", "--verify", "HEAD").strip()]
    second = _git(root, "rev-parse", "-q", "--verify", "HEAD^2^{commit}")
    if second.returncode == 0:
        commits.append(second.stdout.decode().strip())
    return [
        (commit, _git_output(root, "show", "-s", "--format=%B", commit, "--"))
        for commit in commits
    ]


def _chosen(found: Sequence[tuple[str, Found]], tree: str) -> tuple[int, int] | None:
    """Where the proof for `tree` that counts sits: the first message holding one,
    and in it the last. As (message index, proof index), so that two messages
    sharing one `Found` still count as two."""
    for message, (_, f) in enumerate(found):
        for index in range(len(f.proofs) - 1, -1, -1):
            if f.proofs[index].tree == tree:
                return message, index
    return None


class Note(str):
    """A line the proof ignored: its text, `<where>: ignored (<reason>): <detail>`,
    and the parts, so that a reader shortens the detail and never the reason."""

    where: str
    reason: str
    detail: str

    def __new__(cls, where: str, reason: str, detail: str) -> Note:
        note = super().__new__(cls, f"{where}: ignored ({reason}): {detail}")
        note.where, note.reason, note.detail = where, reason, detail
        return note


def _notes(
    found: Sequence[tuple[str, Found]],
    tree: str,
    chosen: tuple[int, int] | None,
    why: str,
) -> list[str]:
    """A note for every line that does not count: a malformed line, a proof for
    another tree, and each proof for `tree` other than `chosen`, for `why`."""
    notes: list[str] = []
    for message, (commit, f) in enumerate(found):
        where = commit[:12]
        for bad in f.malformed:
            notes.append(Note(where, bad.reason, repr(bad.line)))
        for index, proof in enumerate(f.proofs):
            if proof.tree != tree:
                notes.append(
                    Note(
                        where,
                        f"it names tree {proof.tree}, the tree under test is {tree}",
                        " ".join(proof.targets),
                    )
                )
            elif (message, index) != chosen:
                notes.append(
                    Note(
                        where,
                        why,
                        f"a proof for tree {tree} naming {' '.join(proof.targets)}",
                    )
                )
    return notes


def choose_proof(
    messages: Sequence[tuple[str, str]],
    tree: str,
    find: Callable[[str], Found],
) -> tuple[Proof | None, list[str]]:
    """The proof that counts for `tree`, and a note for every line ignored.

    `find` reads a message's proofs (`tools.ci.proof.find_proof`). The first
    message, in the order given, that holds a proof for `tree` supplies it: the
    checked-out commit's own before its second parent's, and within a message
    the last such line. The notes name each other line and why it does not
    count: a malformed line, a proof for another tree, a second proof for
    `tree` that the chosen one outranks."""
    found = [(commit, find(message)) for commit, message in messages]
    chosen = _chosen(found, tree)
    proof = None if chosen is None else found[chosen[0]][1].proofs[chosen[1]]
    return proof, _notes(found, tree, chosen, "another proof for it counts")


def is_fork(payload: Mapping[str, object]) -> bool:
    """Whether a pull request's head repository is not its base repository.

    A head repository that is gone, as a deleted fork's is, counts as a fork. Any
    other payload that does not name both repositories is an error."""
    pull_request = _pull_request(payload)
    base = _repository(pull_request, "base")
    if base is None:
        raise ScopeError("the pull request's base has no repository name")
    return _repository(pull_request, "head") != base


def _repository(pull_request: dict[str, object], side: str) -> str | None:
    """The `full_name` of the pull request's `head` or `base` repository; None
    when that side's `repo` is null, as a deleted fork's is. A payload that is
    otherwise malformed is an error naming the field."""
    where = f"pull_request.{side}"
    branch = pull_request.get(side)
    if not isinstance(branch, dict):
        raise ScopeError(f"{where} is not an object")
    if "repo" not in branch:
        raise ScopeError(f"{where}.repo is missing")
    repo = branch["repo"]
    if repo is None:
        return None
    if not isinstance(repo, dict):
        raise ScopeError(f"{where}.repo is not an object")
    name = repo.get("full_name")
    if not isinstance(name, str) or not name:
        raise ScopeError(f"{where}.repo.full_name is not a non-empty string")
    return name


def _payload_labels(payload: Mapping[str, object]) -> list[str]:
    return _labels(_pull_request(payload))


def proof_for_event(
    event_name: str,
    payload: Mapping[str, object],
    messages: Sequence[tuple[str, str]],
    tree: str,
    find: Callable[[str], Found],
    settings: Settings = Settings(),  # noqa: B008 -- frozen, so safe to share
) -> tuple[Proof | None, list[str]]:
    """The proof the gate honors for this event, and a note for every line it
    ignored.

    Only the events in `PROOF_EVENTS` may honor a proof; any other counts none,
    so an event added to a workflow later fails closed: a scheduled run and a
    manual run always run the full gate. A pull request from a fork counts none
    either: its commit messages are the fork author's to write. So does a pull
    request labeled `ci:full`, a draft included: the label asks for the whole
    gate. A push honors a proof for exactly the merged tree unless the settings
    say `main = "full"`, which makes every push run the full gate (the
    workflow triggers a push on `main` only; the caller reads the setting from
    before the merge, see `settings_before_merge`). Each proof dropped that way
    is named in a note."""
    leading: list[str] = []
    if event_name not in PROOF_EVENTS:
        reason = f"a {event_name} event counts no proof"
        leading = [reason]
    elif event_name == "pull_request" and is_fork(payload):
        reason = "a fork's pull request counts no proof"
    elif event_name == "pull_request" and "ci:full" in _payload_labels(payload):
        reason = "ci:full ignores the proof"
        leading = [reason]
    elif event_name == "push" and settings.main == "full":
        reason = settings.reason or f'`{settings.path}` sets main = "full"'
        leading = [f"{reason}: the push to main runs the full gate"]
    else:
        return choose_proof(messages, tree, find)
    found = [(commit, find(message)) for commit, message in messages]
    return None, leading + _notes(found, tree, None, reason)


def proven_merge(
    event_name: str,
    messages: Sequence[tuple[str, str]],
    find: Callable[[str], Found],
    settings: Settings = Settings(),  # noqa: B008 -- frozen, so safe to share
) -> str:
    """The second parent that makes a push run nothing, or "".

    Only a push under `[proof] main = "skip-proven"` qualifies, and only when the
    pushed commit is a merge commit, so that `messages` holds a second candidate,
    the merged pull request's head (`candidate_messages`). That head qualifies
    when its message carries a well-formed proof for any tree: the tree it was
    verified as, usually its merge with `main` as `main` stood then, which a
    later merge of the other branch may since have moved. The setting trades
    that difference for a quiet `main`. A push that is not a merge commit, or a
    head without a proof, gets ""; the caller then reads the proof as under
    `"trust"`."""
    if event_name != "push" or settings.main != "skip-proven" or len(messages) < 2:
        return ""
    commit, message = messages[1]
    return commit if find(message).proofs else ""


def proven_decision(commit: str, settings: Settings) -> Decision:
    """The decision for a push `proven_merge` named: no step, no adapter check."""
    return Decision(
        "proven",
        dict.fromkeys(STEPS, ()),
        agents=(),
        reason=f'`{settings.path}` sets main = "skip-proven", and the merged'
        f" pull request's head {commit[:12]} carries a proof: the push to main"
        " runs nothing.",
    )


# --- command line -----------------------------------------------------------


def changed_files(
    event_name: str, payload: Mapping[str, object], root: Path = Path()
) -> list[str] | None:
    """The files the checked-out commit changes for this event, both names of a
    rename included; None when they cannot be listed.

    A pull request's are what its merge commit changes against the base. A
    push's are what the pushed commit changes against `main` before the push,
    the revision `push_base` names, so a push of several commits -- a native
    stack's merge commits, a rebase merge -- lists every pushed commit's
    changes. They are unknown with no usable `before` or no first parent. Any
    other event lists none: it runs every check whatever changed."""
    base = "HEAD^1"
    if event_name == "push":
        base, problem = push_base(root, payload.get("before"))
        if problem:
            return None
    if event_name not in ("pull_request", "push"):
        return []
    result = _git(root, "diff", "--no-renames", "--name-only", "-z", base, "HEAD")
    if result.returncode != 0:
        return None
    # A name that is not UTF-8 is listed with U+FFFD, never as raw bytes: it may
    # reach the reason line, and `**` still matches it.
    return sorted(p for p in result.stdout.decode(errors="replace").split("\0") if p)


def _has_control_character(path: str) -> bool:
    # Category Cc is C0, DEL and C1, U+0085 (NEL) included; Zl and Zp are
    # U+2028 and U+2029, the line and paragraph separators.
    return any(unicodedata.category(char) in {"Cc", "Zl", "Zp"} for char in path)


def _unreadable_name(path: str) -> bool:
    # U+FFFD stands for bytes that were not UTF-8: it is not the real path, so
    # a linter given it would lint nothing, or another file. A backslash is
    # refused by the linters' reader (`tools/ci/changed.py`), which takes it
    # for a path that is not relative, so a list holding one would fail the lint.
    return _has_control_character(path) or "\ufffd" in path or "\\" in path


# The most bytes the `changed` value may take. A Linux process environment holds
# one string of at most 128 KiB, and a GitHub step output at most 1 MB; half
# the smaller keeps the value well under both.
MAX_CHANGED_BYTES = 65536


def changed_output(
    event_name: str,
    payload: Mapping[str, object],
    files: Sequence[str] | None,
    narrow: Narrow | None,
) -> str:
    """The `changed` output: the changed files of a pull request, or of a push
    against its first parent, as a one-line JSON list, or "" when the run is
    for the whole tree.

    A push's files are listed only when that parent is the commit `main`
    pointed at before the push (`changed_files`), so a merge commit, a squash
    merge and a push of one commit are narrowed to what they change, and a
    rebase merge or a push of several commits is not.

    Empty for any event but a pull request or a push, for a pull request
    labeled `ci:full`, when the
    files cannot be listed, when `narrow` is None (the configuration has no
    `[narrow]` table), when there are more than `narrow.max_files`, when a file
    falls under a `narrow.widen` glob, when a name holds a control character, a
    newline above all, a line or paragraph separator, a backslash, or U+FFFD,
    which no consumer could read back as the one path, and when the value would take more than `MAX_CHANGED_BYTES`. A draft
    is narrowed like a ready pull request."""
    if event_name not in ("pull_request", "push") or files is None or narrow is None:
        return ""
    if event_name == "pull_request" and "ci:full" in _payload_labels(payload):
        return ""
    if len(files) > narrow.max_files:
        return ""
    if any(_any(narrow.widen, path) or _unreadable_name(path) for path in files):
        return ""
    # ASCII only, so U+2028 and the like are escaped and the value is one line.
    value = json.dumps(sorted(files), separators=(",", ":"))
    return "" if len(value.encode()) > MAX_CHANGED_BYTES else value


def branch_files(base: str, root: Path = Path()) -> list[str]:
    """The files the committed branch changes against the merge base of `base`
    and HEAD, both names of a rename included; a git failure raises."""
    merge_base = _git_output(root, "merge-base", base, "HEAD").strip()
    output = _git_output(
        root, "diff", "--no-renames", "--name-only", "-z", merge_base, "HEAD"
    )
    return sorted(p for p in output.split("\0") if p)


def area_lines(files: Sequence[str], scopes: Scopes, base: str) -> list[str]:
    """What `areas` prints: a `ci:<area>` label for each area the files fall
    under, in the scope file's order, or the file that makes it the full gate."""
    if not files:
        return [f"no files changed against {base}"]
    reach = _reach(files, scopes)
    if reach.widening:
        return [f"full gate: {reach.widening} is under [widen]"]
    if reach.unowned:
        return [f"full gate: {reach.unowned} falls under no area"]
    return [f"{LABEL_PREFIX}{name}" for name in scopes.areas if name in reach.touched]


def _one_line(value: str) -> str:
    # A label can carry a newline, which would add a line to $GITHUB_OUTPUT.
    return " ".join(value.split())


def _cut(text: str, limit: int) -> str:
    """`text`, or its first `limit` characters and an ellipsis."""
    return text if len(text) <= limit else text[: limit - 1] + "…"


def _keep_ends(text: str, limit: int) -> str:
    """`text`, or its beginning and its end around an ellipsis: the cause of a
    refusal is at the end of it."""
    if len(text) <= limit:
        return text
    head = (limit - 1) // 2
    return text[:head] + "…" + text[len(text) - (limit - 1 - head) :]


def _markdown(text: str) -> str:
    """`text` with what Markdown would format backslash-escaped."""
    return MARKDOWN_SPECIAL.sub(r"\\\1", text)


def describe_notes(notes: Sequence[str]) -> str:
    """The lines a proof ignored, as a sentence to end a reason with, or nothing.

    A note can carry commit text, so each is made one line, only the first
    `NOTE_COUNT` are named, and each is escaped for the Markdown summary. A
    `Note` puts its reason first and whole (`REASON_LIMIT`, beyond which it keeps
    its ends) and cuts only its detail, to `DETAIL_LIMIT`; any other string is
    cut as a whole."""
    if not notes:
        return ""
    named = []
    for note in notes[:NOTE_COUNT]:
        if isinstance(note, Note):
            reason = _keep_ends(_one_line(note.reason), REASON_LIMIT)
            detail = _cut(_one_line(note.detail), DETAIL_LIMIT)
            line = f"{_one_line(note.where)}: ignored ({reason}): {detail}"
        else:
            line = _cut(_one_line(note), REASON_LIMIT + DETAIL_LIMIT)
        named.append(_markdown(line))
    if len(notes) > NOTE_COUNT:
        named.append(f"{len(notes) - NOTE_COUNT} more")
    return " Ignored: " + "; ".join(named) + "."


def gate_outputs(decision: Decision, notes: Sequence[str]) -> list[str]:
    """The gate's `key=value` lines for `$GITHUB_OUTPUT`, as `decide` and `plan`
    both print them: one function, so the two cannot drift apart."""
    return [
        f"mode={decision.mode}",
        f"areas={' '.join(decision.areas)}",
        *(f"{step}={' '.join(names)}" for step, names in decision.targets.items()),
        f"agents={' '.join(decision.agents)}",
        f"setup={'true' if decision.setup else ''}",
        f"reason={_one_line(decision.reason + describe_notes(notes))}",
    ]


def job_outputs(planned: Mapping[str, Sequence[str]]) -> list[str]:
    """One `job_<name>=<targets>` line per slow job, empty when it is skipped.
    A name and a target are validated names, so no committed text reaches the
    outputs."""
    return [f"job_{name}={' '.join(targets)}" for name, targets in planned.items()]


def _event(args: argparse.Namespace) -> dict[str, object]:
    payload = json.loads(args.event_path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ScopeError("the event payload is not an object")
    return payload


def _parse_time(value: str, source: str) -> datetime:
    """An ISO 8601 time such as `2026-11-08T03:17:00Z`, timezone-aware; `source`
    names where it came from, for the error."""
    try:
        parsed = datetime.fromisoformat(value)
    except ValueError as error:
        raise ScopeError(f"{source} {value!r} is not an ISO 8601 time") from error
    if parsed.tzinfo is None:
        raise ScopeError(f"{source} {value!r} names no time zone; give UTC, with a Z")
    return parsed


def _scheduled(
    args: argparse.Namespace, payload: Mapping[str, object], config: Config
) -> Scheduled | None:
    """The verdict on a schedule event, None for any other event. The commit's
    date is read only for a weekly cron; without `--now` the run fails closed to
    the full run, and the reason says so."""
    if args.event_name != "schedule":
        return None
    schedule = config.schedule
    weekly = schedule is not None and payload.get("schedule") not in (
        None,
        schedule.full,
    )
    if not weekly:
        return Scheduled("full", schedule)
    if args.now is None:
        return Scheduled(
            "full",
            schedule,
            "The weekly scheduled run was given no --now, so whether main moved"
            " is unknown and the full gate runs.",
        )
    now = _parse_time(args.now, "--now")
    log = _git_output(Path(), "log", "-1", "--format=%cI").strip()
    committed = _parse_time(log, "the committer date")
    return Scheduled(scheduled_run(payload, schedule, committed, now), schedule)


def _outputs(args: argparse.Namespace, scopes: Scopes) -> list[str]:
    """What `decide` or `plan` prints, all of it decided before anything is
    printed, so a failure prints nothing."""
    payload = _event(args)
    if args.changed_files:
        lines = args.changed_files.read_text(encoding="utf-8").splitlines()
        files: list[str] | None = [line for line in lines if line.strip()]
    else:
        files = changed_files(args.event_name, payload)
    # `plan` reads the job table from the tree under test, like the workflow.
    config = load_config(args.settings) if args.command == "plan" else None
    scheduled = None
    if args.event_name == "schedule":
        scheduled = _scheduled(args, payload, config or load_config(args.settings))
    steps = None
    proof = None
    notes: list[str] = []
    if args.steps:
        steps = parse_steps(args.steps.read_text(encoding="utf-8"))
        if args.event_name == "push":
            # A push is decided by the setting as main held it before the push.
            settings = settings_before_merge(
                Path(), args.settings, payload.get("before")
            )
        else:
            settings = (
                config.proof if config is not None else load_settings(args.settings)
            )
        messages = candidate_messages()
        proven = proven_merge(args.event_name, messages, find_proof, settings)
        if proven:
            lines = gate_outputs(proven_decision(proven, settings), [])
            if config is not None:
                lines += job_outputs(dict.fromkeys(config.jobs, ()))
                lines.append("changed=")
            return lines
        # Read once: the gate and every slow job are decided by the same proof.
        proof, notes = proof_for_event(
            args.event_name,
            payload,
            messages,
            tree_under_test(),
            find_proof,
            settings,
        )
    decision = decide(
        args.event_name,
        payload,
        files,
        scopes,
        steps=steps,
        proof=proof,
        scheduled=scheduled,
        honor_skip=steps is not None,
    )
    lines = gate_outputs(decision, notes)
    if config is not None:
        job_files = files
        if files is not None and not args.changed_files:
            # The files come from the base..HEAD, so the settings do too.
            base = "HEAD^1"
            if args.event_name == "push":
                base = push_base(Path(), payload.get("before"))[0] or base
            job_files = job_changes(
                files, settings_at(Path(), base), settings_at(Path(), "HEAD")
            )
        planned = plan_jobs(
            args.event_name,
            payload,
            job_files,
            config.jobs,
            proof=proof,
            scheduled=scheduled,
            honor_skip=steps is not None,
        )
        lines += job_outputs(planned)
        lines.append(
            f"changed={changed_output(args.event_name, payload, files, config.narrow)}"
        )
    return lines


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("--scopes", type=Path, default=SCOPES)
    parser.add_argument(
        "--settings",
        type=Path,
        default=SETTINGS,
        help="the configuration file: a path within the repository, whose"
        " [proof] is read when --steps is given, from the pushed commit's first"
        " parent on a push, whose job table `plan` reads, and whose [schedule]"
        " table a schedule event reads",
    )
    # What `decide` and `plan` both take: the event and how to read the proof.
    event = argparse.ArgumentParser(add_help=False)
    event.add_argument("--event-name", required=True)
    event.add_argument("--event-path", type=Path, required=True)
    event.add_argument(
        "--changed-files",
        type=Path,
        help="one path per line (default: what the checked-out commit changes)",
    )
    event.add_argument(
        "--steps",
        type=Path,
        help="the output of `make -s ci-steps`: read the commit's proof and"
        " remove the leaves it names (default: no proof is read)",
    )
    event.add_argument(
        "--now",
        help="the run's time, ISO 8601 UTC such as 2026-11-08T03:17:00Z: a"
        " weekly scheduled run compares the commit's date with it, and without"
        " it runs in full",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("decide", parents=[event], help="print what the gate runs")
    commands.add_parser(
        "plan",
        parents=[event],
        help="print what the gate runs, then each slow job's targets",
    )
    commands.add_parser("labels", help="print each area's label and description")
    commands.add_parser(
        "gate-conditions",
        help="print the `[gate.conditions]` of the settings file, one"
        " `<output>\\t<condition>` line each",
    )
    areas = commands.add_parser(
        "areas",
        help="print the area labels the branch's changes fall under, or why the"
        " full gate runs",
        description="List the files the branch has committed since it left BASE"
        " (git diff against the merge base of BASE and HEAD; uncommitted work is"
        " not seen, as CI sees only what was pushed) and print the ci:<area>"
        " label of every area they fall under. Prints a full-gate line instead"
        " when a file is under [widen] or under no area.",
    )
    areas.add_argument(
        "--base",
        default="origin/main",
        help="the ref to compare with (default: %(default)s)",
    )
    args = parser.parse_args(argv)
    # Passed to git as an argument: a base that reads as an option would make
    # merge-base answer some other question, with nothing changed.
    if args.command == "areas" and (not args.base or args.base.startswith("-")):
        parser.error("--base expects a revision, not an option")
    try:
        if args.command == "gate-conditions":
            for key, condition in load_config(args.settings).gate_conditions.items():
                print(f"{key}\t{condition}")
            return 0
        scopes = load_scopes(args.scopes)
        if args.command == "labels":
            for area in scopes.areas.values():
                print(f"{LABEL_PREFIX}{area.name}\t{_one_line(area.description)}")
            return 0
        lines = (
            area_lines(branch_files(args.base), scopes, args.base)
            if args.command == "areas"
            else _outputs(args, scopes)
        )
    except (OSError, ValueError) as error:
        print(f"scope: {error}", file=sys.stderr)
        return 2
    for line in lines:
        print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
