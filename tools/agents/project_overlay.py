"""The repository's own rules, read from `.agents/project.toml`.

The overlay holds a project's hard stops (`[[stops]]`), its strict,
recorded and generated paths (`[paths]`), its validation checks
(`[[checks]]`), its review priorities (`[review]`), its security surfaces
(`[[surfaces]]`) and how it spells the commands the skills name
(`[commands]`). The skills read it by name: the task loop and the task
review, `openspec-propose`, `code-review`, `security-audit` and
`code-auditor`. Each asks this tool, rather than matching globs itself.

A skill names a command in the template's spelling: `make <target>`, or
`uv run python -m <module>` for a tool. A repository whose command surface
differs -- one that builds and tests everything through Bazel, with no
Makefile -- maps each in `[commands]`: `module`, the form a tool module
runs in, with `{module}` (dotted) and `{path}` (its file) placeholders, and
`[commands.make]`, a target's own command, where a `NAME=value` the
skill passes fills a `{NAME}` or `{NAME:default}` variable. `command` prints the line to run
for a line a skill names; a line the table does not map prints unchanged, so
asking costs nothing where the table is empty.

    uv run python -m tools.agents.project_overlay command -- make check
docs/development/agent-tooling.md describes the file. It is tracked with no
local override, since a personal file could weaken a stop for one person's
runs where nobody reviews it.

`check` holds the file to its keys and types: an unknown key at any level, a
value of the wrong type, a missing `id`, `why`, `name` or `run`, an empty
`run` list, two stops with one `id`, a stop `id` that names a grant class or
a never-granted class, a `grant` that is not a grant class, and a glob that
is empty, absolute, negated with a leading `!`, climbing out of the
repository with `..`, or not in normal form (`./a`, `a/`, `a//b`), since no
changed file's path is written that way. A stop's or a surface's `paths`
is either absent or a non-empty list: a stop without paths omits the key.
A file that does not exist counts as empty.

    uv run python -m tools.agents.project_overlay check [--overlay=<path>]

It prints each finding and exits 1, exits 0 on a clean file, and exits 2 on
a file it cannot read as TOML. The check also holds `[commands]` to its keys:
`module` a string naming `{module}` or `{path}`, and `[commands.make]` a
table from a target name -- lowercase words joined by hyphens -- to a
non-empty command.
"""

from __future__ import annotations

import argparse
import posixpath
import re
import shlex
import sys
import tomllib
from collections.abc import Mapping, Sequence
from pathlib import Path, PurePosixPath
from typing import Any

from tools.ci.scope import matches

# A copy, not an import. tools/planning owns the grant classes for the
# optional openspec module, and tools/agents ships to every repository,
# including one generated without that module. tools/agents/tests compares
# this copy with tools.planning.change_settings wherever that module exists.
GRANTS = ("toolchain", "recorded-contract", "scope", "architecture", "compatibility")
NEVER_GRANTED = ("credential", "never-commit", "gate", "prerequisite")

ROOT = Path(__file__).resolve().parents[2]
OVERLAY = Path(".agents/project.toml")

TOP_KEYS = ("stops", "paths", "checks", "review", "surfaces", "commands")
STOP_KEYS = ("id", "why", "paths", "grant")
PATH_KEYS = ("strict", "recorded", "generated")
CHECK_KEYS = ("paths", "run", "why", "ci")
REVIEW_KEYS = ("priorities",)
SURFACE_KEYS = ("name", "why", "paths")
COMMAND_KEYS = ("module", "make")
TARGET_RE = re.compile(r"^[a-z0-9]+(?:-[a-z0-9]+)*$")
# A make variable a target's command takes: `{NAME}`, or `{NAME:default}`.
VARIABLE_RE = re.compile(r"\{([A-Z][A-Z0-9_]*)(?::([^{}]*))?\}")
ASSIGNMENT_RE = re.compile(r"^([A-Z][A-Z0-9_]*)=(.*)$", re.DOTALL)
# The spellings a skill runs a tool module in; each maps through `module`.
MODULE_RUNNERS = (
    ("uv", "run", "python", "-m"),
    ("uv", "run", "python3", "-m"),
    ("python", "-m"),
    ("python3", "-m"),
)


def load(path: Path = ROOT / OVERLAY) -> dict[str, Any]:
    """Reads the overlay. A file that does not exist reads as empty; one that
    cannot be read as TOML is a ValueError naming the file."""
    if not path.exists():
        return {}
    try:
        with path.open("rb") as handle:
            return tomllib.load(handle)
    except (OSError, tomllib.TOMLDecodeError) as error:
        raise ValueError(f"{path}: {error}") from error


def _glob_problem(glob: str) -> str:
    """Why a glob can never name a path in the repository, or nothing."""
    if not glob.strip():
        return "is empty"
    if glob.startswith("!"):
        return "is negated; a glob names the paths it includes"
    if glob.startswith("/"):
        return "is absolute; a glob is relative to the repository"
    if ".." in PurePosixPath(glob).parts:
        return "climbs out of the repository with '..'"
    if (normal := posixpath.normpath(glob)) != glob:
        return f"is written {normal!r} in normal form"
    return ""


def _unknown_keys(
    where: str, table: Mapping[str, Any], keys: Sequence[str]
) -> list[str]:
    return [
        f"{where}: unknown key {key!r}; the keys are {', '.join(keys)}"
        for key in table
        if key not in keys
    ]


def _text(where: str, table: Mapping[str, Any], key: str) -> list[str]:
    """Findings for a required, non-empty string under `key`."""
    if key not in table:
        return [f"{where}: missing {key}"]
    value = table[key]
    if not isinstance(value, str) or not value.strip():
        return [f"{where}: {key} must be a non-empty string"]
    return []


def _strings(
    where: str, key: str, value: object, *, globs: bool = False, nonempty: bool = False
) -> list[str]:
    """Findings for a list of strings: each entry non-empty, or a glob the
    repository can match; `nonempty` also refuses an empty list."""
    if not isinstance(value, list) or not all(isinstance(item, str) for item in value):
        return [f"{where}: {key} must be a list of strings"]
    findings: list[str] = []
    if nonempty and not value:
        findings.append(f"{where}: {key} must not be empty")
    for item in value:
        if globs:
            problem = _glob_problem(item)
            if problem:
                findings.append(f"{where}: {key} glob {item!r} {problem}")
        elif not item.strip():
            findings.append(f"{where}: {key} has an empty entry")
    return findings


def _tables(
    overlay: Mapping[str, Any], name: str
) -> tuple[list[tuple[str, dict[str, Any]]], list[str]]:
    """The `[[name]]` tables, each with its location, or a finding when the
    key is not an array of tables."""
    value = overlay.get(name, [])
    if not isinstance(value, list) or not all(isinstance(item, dict) for item in value):
        return [], [f"{name} must be an array of [[{name}]] tables"]
    return [(f"{name}[{index}]", item) for index, item in enumerate(value)], []


def _label(where: str, table: Mapping[str, Any], key: str) -> str:
    """A table's location, with its name when it has a usable one."""
    name = table.get(key)
    return f"{where} {name!r}" if isinstance(name, str) and name.strip() else where


def _paths_key(label: str, value: object) -> list[str]:
    """Findings for a stop's or a surface's `paths`: globs, and never an empty
    list, since a stop without paths is one that omits the key."""
    if value == []:
        return [
            f"{label}: paths must not be empty; omit the key for an entry without paths"
        ]
    return _strings(label, "paths", value, globs=True)


def _stops(overlay: Mapping[str, Any]) -> list[str]:
    tables, findings = _tables(overlay, "stops")
    seen: dict[str, str] = {}
    for where, stop in tables:
        label = _label(where, stop, "id")
        findings += _unknown_keys(label, stop, STOP_KEYS)
        if "id" not in stop:
            findings.append(f"{where}: missing id")
        elif not isinstance(stop["id"], str) or not stop["id"].strip():
            findings.append(f"{where}: id must be a non-empty string")
        else:
            stop_id = stop["id"]
            if stop_id in GRANTS or stop_id in NEVER_GRANTED:
                findings.append(
                    f"{label}: id names a grant class; a stop id must not be "
                    f"one of {', '.join(GRANTS + NEVER_GRANTED)}"
                )
            if stop_id in seen:
                findings.append(
                    f"{where}: id {stop_id!r} is already the id of {seen[stop_id]}"
                )
            seen.setdefault(stop_id, where)
        findings += _text(label, stop, "why")
        if "grant" in stop and stop["grant"] not in GRANTS:
            findings.append(
                f"{label}: grant {stop['grant']!r} is not one of {', '.join(GRANTS)}"
            )
        if "paths" in stop:
            findings += _paths_key(label, stop["paths"])
    return findings


def _paths(overlay: Mapping[str, Any]) -> list[str]:
    table = overlay.get("paths", {})
    if not isinstance(table, dict):
        return ["paths must be a table with strict, recorded and generated lists"]
    findings = _unknown_keys("paths", table, PATH_KEYS)
    for key in PATH_KEYS:
        if key in table:
            findings += _strings("paths", key, table[key], globs=True)
    return findings


def _checks(overlay: Mapping[str, Any]) -> list[str]:
    tables, findings = _tables(overlay, "checks")
    for where, check in tables:
        findings += _unknown_keys(where, check, CHECK_KEYS)
        if "paths" not in check:
            findings.append(f"{where}: missing paths")
        else:
            findings += _strings(
                where, "paths", check["paths"], globs=True, nonempty=True
            )
        if "run" not in check:
            findings.append(f"{where}: missing run")
        else:
            findings += _strings(where, "run", check["run"], nonempty=True)
        findings += _text(where, check, "why")
        if "ci" in check and not isinstance(check["ci"], bool):
            findings.append(f"{where}: ci must be true or false")
    return findings


def _review(overlay: Mapping[str, Any]) -> list[str]:
    table = overlay.get("review", {})
    if not isinstance(table, dict):
        return ["review must be a table with a priorities list"]
    findings = _unknown_keys("review", table, REVIEW_KEYS)
    if "priorities" in table:
        findings += _strings("review", "priorities", table["priorities"])
    return findings


def _surfaces(overlay: Mapping[str, Any]) -> list[str]:
    tables, findings = _tables(overlay, "surfaces")
    for where, surface in tables:
        label = _label(where, surface, "name")
        findings += _unknown_keys(label, surface, SURFACE_KEYS)
        findings += _text(label, surface, "name")
        findings += _text(label, surface, "why")
        if "paths" in surface:
            findings += _paths_key(label, surface["paths"])
    return findings


def _commands(overlay: Mapping[str, Any]) -> list[str]:
    table = overlay.get("commands", {})
    if not isinstance(table, dict):
        return ["commands must be a table with module and a make table"]
    findings = _unknown_keys("commands", table, COMMAND_KEYS)
    if "module" in table:
        module = table["module"]
        if not isinstance(module, str) or not module.strip():
            findings.append("commands: module must be a non-empty string")
        elif "{module}" not in module and "{path}" not in module:
            findings.append("commands: module must name {module} or {path}")
        else:
            try:
                module.format(module="m", path="p")
            except (IndexError, KeyError, ValueError):
                findings.append(
                    "commands: module may use only the {module} and {path} placeholders"
                )
    make = table.get("make", {})
    if not isinstance(make, dict):
        findings.append("commands: make must be a table of target = command")
        return findings
    for target, command in make.items():
        if not TARGET_RE.match(target):
            findings.append(
                f"commands.make: target {target!r} is not lowercase words joined by hyphens"
            )
        if not isinstance(command, str) or not command.strip():
            findings.append(f"commands.make: {target} must be a non-empty command")
        elif "{" in VARIABLE_RE.sub("", command) or "}" in VARIABLE_RE.sub("", command):
            findings.append(
                f"commands.make: {target} has a brace that is not a {{NAME}} "
                "or {NAME:default} variable"
            )
    return findings


def check(overlay: Mapping[str, Any]) -> list[str]:
    """Every finding in a parsed overlay, each naming the table and key it
    concerns. An empty list is a clean overlay."""
    findings = _unknown_keys("top level", overlay, TOP_KEYS)
    findings += _stops(overlay)
    findings += _paths(overlay)
    findings += _checks(overlay)
    findings += _review(overlay)
    findings += _surfaces(overlay)
    findings += _commands(overlay)
    return findings


def command(overlay: Mapping[str, Any], line: str) -> str:
    """The command this repository runs for `line`, a command a skill names in
    the template's spelling. `make <target>` maps through `[commands.make]`,
    its `NAME=value` words filling the command's `{NAME}` or `{NAME:default}`
    variables, as written, as make expands them, and its other words
    following, quoted; a tool module run maps through
    `[commands] module`, keeping the words that follow. Any other line, or one
    the table does not map, comes back unchanged. Raises ValueError on a
    variable the command does not take, or one it requires and the line does
    not give."""
    table = overlay.get("commands", {})
    words = shlex.split(line)
    rest = line
    if len(words) >= 2 and words[0] == "make":
        mapped = table.get("make", {}).get(words[1])
        if not mapped:
            return rest
        given: dict[str, str] = {}
        others: list[str] = []
        for word in words[2:]:
            assignment = ASSIGNMENT_RE.match(word)
            if assignment:
                given[assignment.group(1)] = assignment.group(2)
            else:
                others.append(word)
        named = {match.group(1) for match in VARIABLE_RE.finditer(mapped)}
        unknown = sorted(set(given) - named)
        if unknown:
            raise ValueError(
                f"make {words[1]}: this repository's command takes no "
                f"{', '.join(unknown)}"
            )

        def value(match: re.Match[str]) -> str:
            name, default = match.group(1), match.group(2)
            if name in given:
                # As make expands a variable in a recipe: unquoted, so a
                # value of several words is several words.
                return given[name]
            if default is None:
                raise ValueError(f"make {words[1]}: {name}= is required here")
            return default

        return " ".join([VARIABLE_RE.sub(value, mapped), *map(shlex.quote, others)])
    for runner in MODULE_RUNNERS:
        size = len(runner)
        if tuple(words[:size]) == runner and len(words) > size:
            template = table.get("module")
            if not template:
                return rest
            module = words[size]
            path = module.replace(".", "/") + ".py"
            head = template.format(module=module, path=path)
            return " ".join([head, *map(shlex.quote, words[size + 1 :])])
    return rest


def _entries(overlay: Mapping[str, Any], name: str) -> list[Mapping[str, Any]]:
    """The `[[name]]` tables of a parsed overlay; a value that is not an
    array of tables has none."""
    value = overlay.get(name, [])
    if not isinstance(value, list):
        return []
    return [item for item in value if isinstance(item, dict)]


def _globs(value: object) -> list[str]:
    """The string entries of a list of globs; anything else has none."""
    if not isinstance(value, list):
        return []
    return [item for item in value if isinstance(item, str)]


def _matched(globs: Sequence[str], paths: Sequence[str]) -> list[str]:
    """The given paths, once each and in order, that one of `globs` matches."""
    return [
        path
        for path in dict.fromkeys(paths)
        if any(matches(glob, path) for glob in globs)
    ]


def match(overlay: Mapping[str, Any], paths: Sequence[str]) -> list[str]:
    """One tab-separated line for each overlay entry that applies to `paths`.

    The columns are the kind, the entry's label and what it applies to:
    `stop` with its `id` and the matched paths, `strict`, `recorded` and
    `generated` with the glob and the matched paths, `check` with the globs
    that matched, the matched paths and then each `run` command as its own
    column, and `surface`
    with its `name` and the matched paths. A stop without `paths` has no
    glob to match and is printed for every call, as `judged`. Globs are
    matched by `tools.ci.scope.matches`, the matcher the CI scopes use.
    """
    lines: list[str] = []
    for stop in _entries(overlay, "stops"):
        globs = _globs(stop.get("paths"))
        stop_id = str(stop.get("id", ""))
        if not globs:
            lines.append(f"stop\t{stop_id}\tjudged")
            continue
        hit = _matched(globs, paths)
        if hit:
            lines.append(f"stop\t{stop_id}\t{', '.join(hit)}")
    table = overlay.get("paths", {})
    for kind in ("strict", "recorded", "generated"):
        for glob in _globs(table.get(kind) if isinstance(table, dict) else None):
            hit = _matched([glob], paths)
            if hit:
                lines.append(f"{kind}\t{glob}\t{', '.join(hit)}")
    for check in _entries(overlay, "checks"):
        globs = _globs(check.get("paths"))
        hit = _matched(globs, paths)
        if hit:
            matched_globs = [glob for glob in globs if _matched([glob], paths)]
            columns = ["check", ", ".join(matched_globs), ", ".join(hit)]
            lines.append("\t".join(columns + _globs(check.get("run"))))
    for surface in _entries(overlay, "surfaces"):
        hit = _matched(_globs(surface.get("paths")), paths)
        if hit:
            lines.append(f"surface\t{surface.get('name', '')}\t{', '.join(hit)}")
    return lines


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m tools.agents.project_overlay",
        description="Check and match the repository's own rules in .agents/project.toml.",
    )
    parser.add_argument(
        "--overlay",
        type=Path,
        default=ROOT / OVERLAY,
        help="the overlay to read (default: .agents/project.toml)",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("check", help="check the overlay's keys, types and globs")
    matching = commands.add_parser(
        "match", help="print the entries that apply to the given paths"
    )
    matching.add_argument("paths", nargs="*", help="repository-relative paths")
    resolving = commands.add_parser(
        "command", help="print how this repository runs a command a skill names"
    )
    resolving.add_argument("words", nargs="+", help="the command, after --")
    args = parser.parse_args(argv)
    try:
        overlay = load(args.overlay)
    except ValueError as error:
        print(error, file=sys.stderr)
        return 2
    findings = check(overlay)
    if args.command == "command":
        if findings:
            for finding in findings:
                print(finding, file=sys.stderr)
            return 1
        try:
            print(command(overlay, shlex.join(args.words)))
        except ValueError as error:
            print(error, file=sys.stderr)
            return 2
        return 0
    if args.command == "match":
        # A matcher answers from a file that passes the check only: a
        # malformed stop or glob would otherwise be silently skipped.
        if findings:
            for finding in findings:
                print(finding, file=sys.stderr)
            return 1
        for line in match(overlay, args.paths):
            print(line)
        return 0
    for finding in findings:
        print(finding)
    if findings:
        return 1
    print("Project overlay check passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
