"""Settings a change folder carries, and what they resolve to.

A change's `.openspec.yaml` names its `schema:` and may carry two more
lines:

- `loop:` names the review cadence of the task loop: `per-task`, `per-wp`,
  `batch` or `none`;
- `autonomy:` names where the loop stops for the person: `supervised`,
  `task`, `workpackage`, `unattended` or `full-unattended`;
- `profile:` names the model profile its steps run on. This module
  reports that line and does not resolve it: the names it may hold, and
  the sources that outrank it, live in the step-model registry
  (`tools/agents/step_models.py`);
- `parallel:` names the most work packages a run executes at the same
  time;
- `testing:` names how a task is tested: `tdd`, test first, or
  `test-after`, the test written once the change is made;
- `refine:` names whether a run needs the refine step's verdict first:
  `required`, `recommended` or `off` (`tools/planning/refine.py` reads
  the verdict and gates the run);
- `grants:` names, as a flow list such as `[toolchain, scope]`, the
  classes of hard stop the change grants: a run handles a granted class
  as a `decide` finding at its level instead of stopping. Where the change
  names none, its grants come from the workflow that applies, and no flag
  or session value adds any;
- `workflow:` names the workflow, from `.agents/workflow.toml`, whose
  values the change takes where it names none of its own;
- `decisions:` names the status a run records a decision it took on its
  own with: `open`, for a person to review before the archive, or
  `defaulted`, the run's own recommendation, which does not block it.

`resolve_loop`, `resolve_autonomy`, `resolve_testing` and
`resolve_refine` pick a value by one precedence,
highest first: this invocation's flag, a value stated earlier in the
session, the change's own line, the workflow that applies, then the
schema's default. `choose_workflow` picks that workflow: the run's
`--workflow` flag, else the change's `workflow:` line, else the default
the registry names. `resolve_grants` takes a change's grants from its
`grants:` line, else the applying workflow's `grants`, else none; it takes
no flag or session value, so a grant stays a person's recorded choice in the
change or the registry. `resolve_decisions` takes the change's
`decisions:` line, else `open`; no flag, session value, workflow or
schema sets it. The registry is read from the repository a change
folder sits in at `<root>/openspec/changes/<name>`. A workflow named by
the flag or the line must exist and be on the change's `schema`, or
resolving fails naming the source; the default applies only to a change
on its own `schema`, and a folder anywhere else, or a repository without
the file, has no such level (`tools/planning/workflow.py` holds the file
to its shape). Every value
given is validated, including one a higher source outranks, so a typo in
a session override is reported rather than silently beaten by a flag.

The module reads the lines itself and imports nothing from task_format.py,
which imports this module to reject an unknown `loop:` or `autonomy:`
value.

    uv run python -m tools.planning.change_settings resolve <folder> \\
        [--loop=<value>] [--session-loop=<value>] \\
        [--autonomy=<value>] [--session-autonomy=<value>] \\
        [--parallel=<n>] [--session-parallel=<n>] \\
        [--testing=<value>] [--session-testing=<value>] \\
        [--refine=<value>] [--session-refine=<value>] \\
        [--workflow=<name>]

`resolve` prints nine tab-separated lines: `loop`, the strategy and its
source; `autonomy`, the level and its source; `profile`, the change's
profile and `change`, or `-` and `none` where the change names none;
`parallel`, the limit and its source; `testing` and `refine`, each value
and its source; `grants`, the granted classes joined by commas and their
source, `change` or `workflow <name>` -- `-` for an empty list -- or `-`
and `none` where neither the change nor the applying workflow grants any;
`decisions`, the status and `change`, or `open` and `default` where the
change names none; and `workflow`, the workflow
that applies and `flag`, `change` or `default`, or `-` and `none` where
none applies. A source is `flag`, `session`,
`change`, `workflow <name>` or `schema <name>`, and for the limit also
`default local`,
`default online`, or a reason that forced it to 1. An unknown
strategy, level, mode, refine setting, grant, decisions setting,
workflow or schema, from
any source,
prints the error to stderr and exits 2. `full-unattended` is the fifth level and no schema defaults
to it: locally, from any source but the flag, it resolves to `unattended`,
its source saying `-- named in the run's start for a local run`; from the
flag, or where `CLAUDE_CODE_REMOTE` is `true`, it stays itself. An unknown
profile is not reported here, since this module does not know the
registry's profiles.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import tomllib
from collections.abc import Sequence
from pathlib import Path

LOOPS = ("per-task", "per-wp", "batch", "none")
AUTONOMIES = (
    "supervised",
    "task",
    "workpackage",
    "unattended",
    "full-unattended",
)
# The fifth level, which no schema defaults to and which a local run keeps
# only from the run's own flag.
FULL_UNATTENDED = "full-unattended"

# The strategy each schema runs when nothing else names one.
SCHEMA_LOOPS = {
    "strict": "per-task",
    "spec-driven": "per-task",
    "lean": "per-wp",
    "poc": "none",
}

# The level each schema runs at when nothing else names one.
SCHEMA_AUTONOMIES = {
    "strict": "supervised",
    "spec-driven": "supervised",
    "lean": "unattended",
    "poc": "unattended",
}

TESTINGS = ("tdd", "test-after")
REFINES = ("required", "recommended", "off")

# The status a run records a decision it took on its own with, and the one
# a change without a `decisions:` line records.
DECISIONS = ("open", "defaulted")
DEFAULT_DECISIONS = "open"

# The mode each schema tests in when nothing else names one: test first,
# but for a proof of concept, whose code is meant to answer a question.
SCHEMA_TESTING = {
    "strict": "tdd",
    "spec-driven": "tdd",
    "lean": "tdd",
    "poc": "test-after",
}

# Whether each schema needs the refine step's verdict before a run.
SCHEMA_REFINES = {
    "strict": "required",
    "spec-driven": "required",
    "lean": "recommended",
    "poc": "off",
}

# The classes of hard stop a change may grant, and the ones it never may:
# a person can accept a toolchain change or a re-baseline in advance, but
# not a credential in a commit or a gate meant for a person.
GRANTS = ("toolchain", "recorded-contract", "scope", "architecture", "compatibility")
NEVER_GRANTED = ("credential", "never-commit", "gate", "prerequisite")

# Top-level setting lines, a trailing comment allowed.
SCHEMA_RE = re.compile(r"^schema:\s*(.*?)\s*(?:\s#.*)?$")
LOOP_RE = re.compile(r"^loop:\s*(.*?)\s*(?:\s#.*)?$")
AUTONOMY_RE = re.compile(r"^autonomy:\s*(.*?)\s*(?:\s#.*)?$")
PROFILE_RE = re.compile(r"^profile:\s*(.*?)\s*(?:\s#.*)?$")
PARALLEL_RE = re.compile(r"^parallel:\s*(.*?)\s*(?:\s#.*)?$")
TESTING_RE = re.compile(r"^testing:\s*(.*?)\s*(?:\s#.*)?$")
REFINE_RE = re.compile(r"^refine:\s*(.*?)\s*(?:\s#.*)?$")
GRANTS_RE = re.compile(r"^grants:\s*(.*?)\s*(?:\s#.*)?$")
WORKFLOW_RE = re.compile(r"^workflow:\s*(.*?)\s*(?:\s#.*)?$")
DECISIONS_RE = re.compile(r"^decisions:\s*(.*?)\s*(?:\s#.*)?$")

CONFIG = ".openspec.yaml"
WORKFLOW_REGISTRY = Path(".agents/workflow.toml")
# The workflows the speed tiers replaced: `plan` and `poc` keep resolving as
# the tiers they became. `spec` is refused, since either tier would silently
# change a change's cadence or schema.
WORKFLOW_ALIASES = {"plan": "standard", "poc": "fast"}
REFUSED_WORKFLOWS = ("spec",)


def canonical_workflow(name: str, source: str) -> str:
    """The tier a workflow name stands for: an alias becomes its tier, and
    `spec` is refused with the line a `lean` change takes per-task review
    from. `source` says where the name came from, for the message."""
    if name in REFUSED_WORKFLOWS:
        raise ValueError(
            f"workflow '{name}' from the {source} is not defined: a `lean` "
            "change takes per-task review from a `loop: per-task` line"
        )
    return WORKFLOW_ALIASES.get(name, name)


def unquote(value: str) -> str:
    return value.strip("'\"")


def _config_line(change_dir: Path, pattern: re.Pattern[str]) -> str | None:
    config = change_dir / CONFIG
    if not config.is_file():
        return None
    for line in config.read_text(encoding="utf-8").splitlines():
        match = pattern.match(line)
        if match:
            return unquote(match.group(1))
    return None


def change_loop(change_dir: Path) -> str | None:
    """The raw value of the change's `loop:` line, or None when it has none.
    The value is not validated."""
    return _config_line(change_dir, LOOP_RE)


def change_autonomy(change_dir: Path) -> str | None:
    """The raw value of the change's `autonomy:` line, or None when it has
    none. The value is not validated."""
    return _config_line(change_dir, AUTONOMY_RE)


def change_profile(change_dir: Path) -> str | None:
    """The raw value of the change's `profile:` line, or None when it has
    none -- a line with no value after it names none, since an empty value
    is not one a caller could forward. The value is not validated: the
    profiles a run may name are the step-model registry's, not this
    module's."""
    return _config_line(change_dir, PROFILE_RE) or None


def change_workflow(change_dir: Path) -> str | None:
    """The raw value of the change's `workflow:` line, or None when it has
    none. The value is not validated here: `choose_workflow` checks it
    against the registry."""
    return _config_line(change_dir, WORKFLOW_RE)


def change_testing(change_dir: Path) -> str | None:
    """The raw value of the change's `testing:` line, or None."""
    return _config_line(change_dir, TESTING_RE)


def change_refine(change_dir: Path) -> str | None:
    """The raw value of the change's `refine:` line, or None."""
    return _config_line(change_dir, REFINE_RE)


def change_decisions(change_dir: Path) -> str | None:
    """The raw value of the change's `decisions:` line, or None."""
    return _config_line(change_dir, DECISIONS_RE)


def check_grants(names: list[str], source: str) -> list[str]:
    """The classes `names` lists, validated. `source` says where they were
    written, for the message. Raises ValueError for an empty item, a class
    listed twice, a class that is never grantable and an unknown class."""
    for name in names:
        if not name:
            raise ValueError(f"{source}: an empty item in the list")
        if names.count(name) > 1:
            raise ValueError(f"{source}: '{name}' is listed twice")
        if name in NEVER_GRANTED:
            raise ValueError(
                f"{source}: a {name} stop is never grantable; "
                f"grants take {', '.join(GRANTS)}"
            )
        if name not in GRANTS:
            raise ValueError(
                f"{source}: unknown grant '{name}'; grants take {', '.join(GRANTS)}"
            )
    return names


def parse_grants(value: str) -> list[str]:
    """The classes a `grants:` value names, validated. Raises ValueError for
    a value that is not a flow list, a class that is never grantable, and
    an unknown class."""
    source = f"grants '{value}'"
    if not (value.startswith("[") and value.endswith("]")):
        raise ValueError(
            f"{source}: the grants: line takes a flow list, such as [toolchain, scope]"
        )
    inner = value[1:-1].strip()
    names = [unquote(item.strip()) for item in inner.split(",")] if inner else []
    return check_grants(names, source)


def change_grants(change_dir: Path) -> list[str] | None:
    """The classes the change's own `grants:` line grants, or None when it
    has no such line. Raises ValueError for a value `parse_grants` rejects."""
    value = _config_line(change_dir, GRANTS_RE)
    return None if value is None else parse_grants(value)


def resolve_grants(
    folder: Path, workflow: str | None = None
) -> tuple[list[str] | None, str]:
    """The classes a folder grants and where they come from: its own
    `grants:` line (`change`), else the applying workflow's `grants`
    (`workflow <name>`), else None with the source `none`. `workflow` is the
    run's `--workflow` flag, which picks the workflow as it does for the
    other settings. No flag or session value adds grants. Every value given
    is validated, including one a higher source outranks."""
    if not folder.is_dir():
        raise ValueError(f"no such folder: {folder}")
    line = change_grants(folder)
    applying = workflow_value(folder, "grants", workflow)
    if applying is not None:
        source, raw = applying
        if not isinstance(raw, list) or not all(isinstance(item, str) for item in raw):
            raise ValueError(
                f'{source}\'s grants: expected a list of classes, such as ["toolchain"]'
            )
        names = check_grants([str(item) for item in raw], f"{source}'s grants")
        if line is None:
            return names, source
    if line is not None:
        return line, "change"
    return None, "none"


def _schema(folder: Path) -> str:
    """The schema a change folder names. No `schema:` line at all reads as
    spec-driven, the way OpenSpec itself reads it."""
    schema = _config_line(folder, SCHEMA_RE)
    return "spec-driven" if schema is None else schema


def _registry(folder: Path) -> dict[str, object] | None:
    """The workflow registry of the repository a change folder sits in at
    `<root>/openspec/changes/<name>`, or None for a folder anywhere else or
    a repository without the file."""
    folder = folder.resolve()
    if folder.parent.name != "changes" or folder.parent.parent.name != "openspec":
        return None
    path = folder.parents[2] / WORKFLOW_REGISTRY
    if not path.is_file():
        return None
    try:
        with path.open("rb") as handle:
            return tomllib.load(handle)
    except tomllib.TOMLDecodeError as error:
        raise ValueError(f"{path}: {error}") from error


def _workflows(registry: dict[str, object] | None) -> dict[str, object]:
    workflows = registry.get("workflows") if registry else None
    return workflows if isinstance(workflows, dict) else {}


def choose_workflow(folder: Path, flag: str | None = None) -> tuple[str, str] | None:
    """The workflow whose values a change takes, and where that came from:
    `flag`, `change` for its `workflow:` line, or `default` for the
    registry's. A named workflow must exist and be on the change's schema,
    and fails naming its source otherwise; the default applies to a change
    on its own schema only. None where no workflow applies."""
    if not folder.is_dir():
        raise ValueError(f"no such folder: {folder}")
    if not (folder / CONFIG).is_file():
        raise ValueError(f"no {CONFIG} in {folder}: not a change folder")
    registry = _registry(folder)
    workflows = _workflows(registry)
    written = [
        (source, raw, canonical_workflow(raw, source))
        for source, raw in (("flag", flag), ("change", change_workflow(folder)))
        if raw is not None
    ]
    named = [(source, name) for source, _, name in written]
    # Each one named is validated, the change's line under a flag too.
    for source, raw, name in written:
        shown = f"'{raw}'" if raw == name else f"'{raw}' (an alias of '{name}')"
        if registry is None:
            raise ValueError(
                f"workflow {shown} from the {source}, but no workflow registry "
                f"applies: the folder is not at <root>/openspec/changes/<name>, "
                f"or <root> has no {WORKFLOW_REGISTRY}"
            )
        if not isinstance(flow := workflows.get(name), dict):
            raise ValueError(
                f"unknown workflow {shown} from the {source}: expected one of "
                f"{', '.join(sorted(workflows)) or 'none'}"
            )
        if flow.get("schema") != _schema(folder):
            hint = (
                "; run it without --workflow, as /opsx:apply does"
                if source == "flag"
                else "; remove the line or change the schema"
            )
            raise ValueError(
                f"workflow '{name}' from the {source} is for schema "
                f"'{flow.get('schema')}', not the change's '{_schema(folder)}'" + hint
            )
    if named:
        return named[0][1], named[0][0]
    default = registry.get("default") if registry else None
    if not isinstance(default, str):
        return None
    default = canonical_workflow(default, "registry default")
    flow = workflows.get(default)
    if not isinstance(flow, dict):
        return None
    if flow.get("schema") != _schema(folder):
        return None
    return default, "default"


def workflow_value(
    folder: Path, key: str, workflow: str | None = None
) -> tuple[str, object] | None:
    """The applying workflow's value for one setting, with the source to
    print, `workflow <name>`; `workflow` is the run's flag. None where no
    workflow applies or it leaves the key out. The value is returned as
    the file holds it and validated by the caller, as any other source's
    is."""
    chosen = choose_workflow(folder, workflow)
    if chosen is None:
        return None
    flow = _workflows(_registry(folder))[chosen[0]]
    if not isinstance(flow, dict) or key not in flow:
        return None
    return f"workflow {chosen[0]}", flow[key]


def _resolve(
    folder: Path,
    kind: str,
    accepted: tuple[str, ...],
    schema_defaults: dict[str, str],
    values: list[tuple[str, str | None]],
    workflow: str | None = None,
) -> tuple[str, str]:
    """The value a folder runs for one setting and where it came from. Every
    value given is validated, including one a higher source outranks.
    `workflow` is the run's `--workflow` flag."""
    if not folder.is_dir():
        raise ValueError(f"no such folder: {folder}")
    if not (folder / CONFIG).is_file():
        raise ValueError(f"no {CONFIG} in {folder}: not a change folder")
    key = _KEYS[kind]
    applying = workflow_value(folder, key, workflow)
    if applying is not None:
        source, raw = applying
        values = [*values, (source, raw if isinstance(raw, str) else repr(raw))]
    for source, value in values:
        if value is not None and value not in accepted:
            raise ValueError(
                f"unknown {kind} '{value}' from the {source}: "
                f"expected one of {', '.join(accepted)}"
            )
    for source, value in values:
        if value is not None:
            return value, source
    # A bare `schema:` line is an unknown schema, the way the task-format
    # check reports it.
    schema = _schema(folder)
    if schema not in schema_defaults:
        raise ValueError(
            f"unknown schema '{schema}': expected one of {', '.join(schema_defaults)}"
        )
    return schema_defaults[schema], f"schema {schema}"


# The registry key of each setting `_resolve` reads, by the kind it names
# in an error.
_KEYS = {
    "loop strategy": "loop",
    "autonomy level": "autonomy",
    "testing mode": "testing",
    "refine setting": "refine",
}


def resolve_loop(
    folder: Path,
    flag: str | None = None,
    session: str | None = None,
    workflow: str | None = None,
) -> tuple[str, str]:
    """The strategy a folder runs and where it came from. Every value given
    is validated, including one a higher source outranks."""
    return _resolve(
        folder,
        "loop strategy",
        LOOPS,
        SCHEMA_LOOPS,
        [("flag", flag), ("session", session), ("change", change_loop(folder))],
        workflow,
    )


def resolve_testing(
    folder: Path,
    flag: str | None = None,
    session: str | None = None,
    workflow: str | None = None,
) -> tuple[str, str]:
    """The testing mode a folder runs in and where it came from."""
    return _resolve(
        folder,
        "testing mode",
        TESTINGS,
        SCHEMA_TESTING,
        [("flag", flag), ("session", session), ("change", change_testing(folder))],
        workflow,
    )


def resolve_refine(
    folder: Path,
    flag: str | None = None,
    session: str | None = None,
    workflow: str | None = None,
) -> tuple[str, str]:
    """Whether a folder's run needs the refine verdict, and where that came
    from."""
    return _resolve(
        folder,
        "refine setting",
        REFINES,
        SCHEMA_REFINES,
        [("flag", flag), ("session", session), ("change", change_refine(folder))],
        workflow,
    )


def resolve_decisions(folder: Path) -> tuple[str, str]:
    """The status a folder's run records its own decisions with, and where
    that came from: the change's `decisions:` line (`change`), else
    `open` (`default`). The line is the change's own: no flag, session
    value, workflow or schema sets it."""
    if not folder.is_dir():
        raise ValueError(f"no such folder: {folder}")
    if not (folder / CONFIG).is_file():
        raise ValueError(f"no {CONFIG} in {folder}: not a change folder")
    value = change_decisions(folder)
    if value is None:
        return DEFAULT_DECISIONS, "default"
    if value not in DECISIONS:
        raise ValueError(
            f"unknown decisions setting '{value}' from the change: "
            f"expected one of {', '.join(DECISIONS)}"
        )
    return value, "change"


def _online() -> bool:
    return os.environ.get("CLAUDE_CODE_REMOTE", "").strip().lower() == "true"


def resolve_autonomy(
    folder: Path,
    flag: str | None = None,
    session: str | None = None,
    workflow: str | None = None,
) -> tuple[str, str]:
    """The level a folder runs at and where it came from. Every value given
    is validated, including one a higher source outranks.

    `full-unattended` opens a pull request and pushes the commits that get
    its CI green. Where `CLAUDE_CODE_REMOTE` is `true` it resolves as itself
    from any source: an online session's own default already covers that.
    Locally it does only from the flag, which `openspec-ship` passes on its
    hand-off and a person's words in the turn starting the run are turned
    into; from the session, which holds a statement made at any point, the
    change's line or a workflow it resolves to `unattended`, its source
    saying why, so a line alone never pushes a local branch."""
    level, source = _resolve(
        folder,
        "autonomy level",
        AUTONOMIES,
        SCHEMA_AUTONOMIES,
        [("flag", flag), ("session", session), ("change", change_autonomy(folder))],
        workflow,
    )
    if level == FULL_UNATTENDED and source != "flag" and not _online():
        return "unattended", f"{source} -- named in the run's start for a local run"
    return level, source


# Whether this repository ships waves. The `!advanced-runs` line comes first so
# that the template, which carries both lines, reads the module's own last.
WAVES_SHIPPED = True
# With the module the per-task cadence does not serialize: a wave reviews
# each task in its work package's worktree.

# The limits a run falls back to where nothing names one: fewer in an
# online session, where the sandbox is smaller than a development machine.
DEFAULT_PARALLEL_LOCAL = 3
DEFAULT_PARALLEL_ONLINE = 2

# The schemas and levels that run one work package at a time whatever
# limit a source gave: a change under characterization, and a level that
# stops for a person at least once a task.
SERIAL_SCHEMAS = ("strict", "spec-driven")
SERIAL_AUTONOMIES = ("supervised", "task")


def change_parallel(change_dir: Path) -> str | None:
    """The raw value of the change's `parallel:` line, or None where the
    change has no such line. An empty value is returned as the empty string,
    not as None: the line is there, so the resolver reports it rather than
    falling through to a default, which is what the format check does too."""
    return _config_line(change_dir, PARALLEL_RE)


def resolve_parallel(
    folder: Path,
    flag: str | None = None,
    session: str | None = None,
    autonomy: str | None = None,
    workflow: str | None = None,
) -> tuple[int, str]:
    """The most work packages a run executes at the same time, and where
    that came from. Every value given is validated, including one a higher
    source outranks and one a forced serial run would ignore. The run is
    serial -- 1, the source naming the reason -- for a change on a schema
    under characterization and at the `supervised` and `task` levels; the
    `per-task` cadence does not force it.

    It is serial too in a repository without the advanced-runs module, which
    ships no waves; the values given are validated first all the same.

    `autonomy` is the level the caller already resolved; where it is None
    the folder's own is resolved here, so a caller that wants only the
    limit needs no second call."""
    if not folder.is_dir():
        raise ValueError(f"no such folder: {folder}")
    if not (folder / CONFIG).is_file():
        raise ValueError(f"no {CONFIG} in {folder}: not a change folder")
    values = [("flag", flag), ("session", session), ("change", change_parallel(folder))]
    applying = workflow_value(folder, "parallel", workflow)
    if applying is not None:
        source, raw = applying
        number = (
            str(raw)
            if isinstance(raw, int) and not isinstance(raw, bool)
            else repr(raw)
        )
        values.append((source, number))
    for source, value in values:
        if value is None:
            continue
        if not value.isdigit() or int(value) < 1:
            raise ValueError(
                f"invalid parallel limit '{value}' from the {source}: "
                "expected a positive integer"
            )
    schema = _schema(folder) or "spec-driven"
    if autonomy is None:
        autonomy = resolve_autonomy(folder, workflow=workflow)[0]
    if not WAVES_SHIPPED:
        return 1, "advanced-runs left out"
    if schema in SERIAL_SCHEMAS:
        return 1, f"schema {schema}"
    if autonomy in SERIAL_AUTONOMIES:
        return 1, f"autonomy {autonomy}"
    for source, value in values:
        if value is not None:
            return int(value), source
    if _online():
        return DEFAULT_PARALLEL_ONLINE, "default online"
    return DEFAULT_PARALLEL_LOCAL, "default local"


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="change_settings",
        description="Resolve the settings a change folder runs with.",
    )
    parser.add_argument("command", choices=["resolve"])
    parser.add_argument("folder", type=Path, help="the change folder")
    parser.add_argument("--loop", help="the strategy this invocation names")
    parser.add_argument("--session-loop", help="the strategy stated in the session")
    parser.add_argument("--autonomy", help="the level this invocation names")
    parser.add_argument("--session-autonomy", help="the level stated in the session")
    parser.add_argument("--parallel", help="the parallel limit this invocation names")
    parser.add_argument(
        "--session-parallel", help="the parallel limit stated in the session"
    )
    parser.add_argument("--testing", help="the testing mode this invocation names")
    parser.add_argument("--session-testing", help="the mode stated in the session")
    parser.add_argument("--refine", help="the refine setting this invocation names")
    parser.add_argument("--session-refine", help="the setting stated in the session")
    parser.add_argument("--workflow", help="the workflow this invocation names")
    args = parser.parse_args(argv)
    flow = args.workflow
    try:
        chosen = choose_workflow(args.folder, flow)
        loop, loop_source = resolve_loop(
            args.folder, args.loop, args.session_loop, flow
        )
        level, level_source = resolve_autonomy(
            args.folder, args.autonomy, args.session_autonomy, flow
        )
        limit, limit_source = resolve_parallel(
            args.folder,
            args.parallel,
            args.session_parallel,
            level,
            flow,
        )
        mode, mode_source = resolve_testing(
            args.folder, args.testing, args.session_testing, flow
        )
        refine, refine_source = resolve_refine(
            args.folder, args.refine, args.session_refine, flow
        )
        grants, grants_source = resolve_grants(args.folder, flow)
        decided, decided_source = resolve_decisions(args.folder)
    except ValueError as error:
        print(error, file=sys.stderr)
        return 2
    profile = change_profile(args.folder)
    print(f"loop\t{loop}\t{loop_source}")
    print(f"autonomy\t{level}\t{level_source}")
    if profile is None:
        print("profile\t-\tnone")
    else:
        print(f"profile\t{profile}\tchange")
    print(f"parallel\t{limit}\t{limit_source}")
    print(f"testing\t{mode}\t{mode_source}")
    print(f"refine\t{refine}\t{refine_source}")
    if grants is None:
        print("grants\t-\tnone")
    else:
        print(f"grants\t{','.join(grants) or '-'}\t{grants_source}")
    print(f"decisions\t{decided}\t{decided_source}")
    if chosen is None:
        print("workflow\t-\tnone")
    else:
        print(f"workflow\t{chosen[0]}\t{chosen[1]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
