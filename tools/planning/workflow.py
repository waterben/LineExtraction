"""The repository's workflows, the speed tiers, and the check that holds them.

`.agents/workflow.toml` names the repository's `default` workflow and one
table per workflow, `[workflows.<name>]`: a `description`, the `schema`
it applies to, and any of `loop`, `autonomy`, `testing`, `refine`,
`parallel`, `grants`, `profile` and `decisions`. The template's workflows
are the three speed tiers, `fast`, `standard` and `strict`; `plan` and
`poc` are accepted as aliases of `standard` and `fast`, and `spec` is
refused. A top-level `[commands.<group>]` table maps a command name to a
skill under `.agents/skills/`. `change_settings` takes a setting a
change does not name from the workflow that applies to it -- the one a
run or the change names, else the default for a change on its schema --
before the schema's default. `tools/agents/generate-claude-adapters.sh`
turns each command into `/<group>:<name>` for Claude Code and
`/<group>-<name>` for Copilot.

`check` returns one finding per problem, each naming the workflow and the
key: a missing or unknown `default`, a missing `fast`, `standard` or
`strict` table, a table named after an alias or `spec`, a missing or empty
`description`, a schema with no folder under `openspec/schemas/`, an
unknown key, any value `change_settings` does not accept, a `profile` the
models registry does not define, a `grants` value that is not a list of
grantable classes, a `commands` table inside a workflow, a command name
that is not lowercase words joined by hyphens or names no skill, and a
command group named `opsx`, which would collide with the OpenSpec family's
own.

    uv run python -m tools.planning.workflow check [--registry=<path>]
    uv run python -m tools.planning.workflow commands [--registry=<path>]
    uv run python -m tools.planning.workflow list [--registry=<path>]
    uv run python -m tools.planning.workflow write <tier> <change folder>
        [--decisions=<value>]

`check` prints each finding and exits 1, exits 0 on a clean registry, and
exits 2 on a file it cannot read. `commands` prints one tab-separated
line per command -- group, command name, skill -- and nothing for a
registry without any. `list` runs the check, then prints one
tab-separated line per tier: name, schema, loop, autonomy and profile, `-`
for a value it leaves out, and `default` after the default tier.

`write` runs the check, then writes the tier's `workflow:` and `profile:`
lines into the folder's `.openspec.yaml`, its `decisions:` line where the
flag or the tier sets one and its `grants:` line where the tier lists some:
a top-level line of that name already there is replaced in place and one
that is absent is appended, and every other line is left as it was. It
writes no `loop:` or `autonomy:` line, so the change keeps the lines it was
given and a later edit to the registry changes nothing already written. It
prints the error to stderr, exits 1 and changes nothing when the tier is
unknown, is `spec`, the folder has no `.openspec.yaml`, the change's
`schema:` differs from the tier's, or `--decisions` is neither `open` nor
`defaulted`. `--registry`, `--schemas` and `--skills` replace the committed
file and folders.
"""

from __future__ import annotations

import argparse
import re
import sys
import tomllib
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from tools.planning.change_settings import (
    AUTONOMIES,
    DECISIONS,
    DECISIONS_RE,
    GRANTS_RE,
    LOOPS,
    PROFILE_RE,
    REFINES,
    REFUSED_WORKFLOWS,
    SCHEMA_RE,
    TESTINGS,
    WORKFLOW_ALIASES,
    WORKFLOW_RE,
    canonical_workflow,
    check_grants,
    unquote,
)

TIERS = ("fast", "standard", "strict")
REQUIRED = TIERS
SETTINGS: dict[str, tuple[str, ...]] = {
    "loop": LOOPS,
    "autonomy": AUTONOMIES,
    "testing": TESTINGS,
    "refine": REFINES,
}
KEYS = (
    "description",
    "schema",
    *SETTINGS,
    "parallel",
    "grants",
    "profile",
    "decisions",
)
# A command becomes a file name and a slash command, so it is lowercase
# words joined by hyphens; `opsx` is the OpenSpec family's own namespace.
COMMAND_RE = re.compile(r"^[a-z][a-z0-9]*(?:-[a-z0-9]+)*$")
RESERVED = ("opsx",)

ROOT = Path(__file__).resolve().parents[2]

Registry = dict[str, Any]


def load(path: Path) -> Registry:
    """Reads a workflow registry file."""
    with path.open("rb") as handle:
        return tomllib.load(handle)


def commands(registry: Registry) -> list[tuple[str, str, str]]:
    """Every command, as (group, command, skill), in the registry's order,
    from its top-level `[commands.<group>]` tables; a `commands` value that
    is not a table of tables has none."""
    listed: list[tuple[str, str, str]] = []
    groups = registry.get("commands", {})
    if not isinstance(groups, dict):
        return listed
    for group, table in groups.items():
        if isinstance(table, dict):
            listed.extend(
                (group, command, str(skill)) for command, skill in table.items()
            )
    return listed


def _profiles(models_path: Path) -> set[str]:
    """The profile names `.agents/models.toml` defines for Claude."""
    return set(load(models_path).get("claude", {}).get("profiles", {}))


def _check_commands(registry: Registry, skills_dir: Path) -> list[str]:
    """Findings for the top-level `[commands.<group>]` tables."""
    findings: list[str] = []
    groups = registry.get("commands")
    if groups is None:
        return findings
    if not isinstance(groups, dict):
        return ["commands: expected a table of [commands.<group>] tables"]
    for group, table in groups.items():
        if not isinstance(table, dict):
            findings.append(
                f"commands {group}: expected a [commands.{group}] table of "
                "command names"
            )
            continue
        if group in RESERVED:
            findings.append(
                f"commands {group}: the name is reserved for the OpenSpec "
                "family's own commands"
            )
        if not COMMAND_RE.match(group):
            findings.append(
                f"commands {group}: a group needs a name of lowercase words "
                "joined by hyphens"
            )
        for command, skill in table.items():
            if not COMMAND_RE.match(command):
                findings.append(
                    f"commands {group}: command {command!r} is not lowercase "
                    "words joined by hyphens"
                )
            if (
                not isinstance(skill, str)
                or not (skills_dir / skill / "SKILL.md").is_file()
            ):
                findings.append(
                    f"commands {group}: command {command!r} names {skill!r}, "
                    f"which is no skill under {skills_dir}"
                )
    # Copilot's prompts are flat, <group>-<command>, so two pairs may name
    # one file.
    prompts: dict[str, str] = {}
    for group, command, _ in commands(registry):
        prompt = f"{group}-{command}"
        if prompt in prompts:
            findings.append(
                f"commands {group}: command {command!r} and {prompts[prompt]} "
                f"both make the prompt {prompt}.prompt.md"
            )
        prompts.setdefault(prompt, f"group {group} command {command!r}")
    return findings


def check(
    registry: Registry,
    schemas_dir: Path,
    skills_dir: Path | None = None,
    models_path: Path | None = None,
) -> list[str]:
    """Findings for a registry, each naming the workflow and the key.
    `skills_dir` is where a command's skill must be and `models_path` the
    models registry a `profile` is held to; they default to the
    repository's own."""
    skills_dir = skills_dir if skills_dir is not None else ROOT / ".agents/skills"
    models_path = (
        models_path if models_path is not None else ROOT / ".agents/models.toml"
    )
    profiles = _profiles(models_path) if models_path.is_file() else set()
    findings: list[str] = []
    workflows = registry.get("workflows", {})
    if not isinstance(workflows, dict):
        return ["workflows: expected a table of workflows"]
    for key in registry:
        if key not in ("default", "workflows", "commands"):
            findings.append(
                f"unknown top-level key {key!r}; "
                "expected default, workflows and commands"
            )
    default = registry.get("default")
    if not isinstance(default, str) or not default:
        findings.append("default: not set; name one of the workflows")
    else:
        try:
            tier = canonical_workflow(default, "registry default")
        except ValueError as error:
            findings.append(f"default: {error}")
        else:
            if tier not in workflows:
                findings.append(
                    f"default: {default!r} is not one of "
                    f"{', '.join(workflows) or 'none'}"
                )
    for name in REQUIRED:
        if name not in workflows:
            findings.append(f"workflow {name}: missing required workflow")
    schemas = (
        {entry.name for entry in schemas_dir.iterdir() if entry.is_dir()}
        if schemas_dir.is_dir()
        else set()
    )
    for name in (*WORKFLOW_ALIASES, *REFUSED_WORKFLOWS):
        if name in workflows:
            try:
                canonical_workflow(name, "registry")
            except ValueError as error:
                findings.append(f"workflow {name}: {error}")
            else:
                findings.append(
                    f"workflow {name}: an alias of {WORKFLOW_ALIASES[name]}, "
                    "which cannot also be a tier; rename the table"
                )
    for name in RESERVED:
        if name in workflows:
            findings.append(
                f"workflow {name}: the name is reserved for the OpenSpec "
                "family's own commands"
            )
    for name, flow in workflows.items():
        if not isinstance(flow, dict):
            findings.append(f"workflow {name}: expected a table of settings")
            continue
        for key in flow:
            if key not in KEYS and key != "commands":
                findings.append(
                    f"workflow {name}: unknown key {key!r}; "
                    f"expected one of {', '.join(KEYS)}"
                )
        description = flow.get("description")
        if not isinstance(description, str) or not description.strip():
            findings.append(f"workflow {name}: description is not a non-empty string")
        schema = flow.get("schema")
        if not isinstance(schema, str) or schema not in schemas:
            findings.append(
                f"workflow {name}: schema {schema!r} is not one of "
                f"{', '.join(sorted(schemas)) or 'none'}"
            )
        # Starting a full-unattended run is the request to open its pull
        # request, so a person makes it per change, never by default.
        if flow.get("autonomy") == "full-unattended":
            findings.append(
                f"workflow {name}: autonomy 'full-unattended' is chosen per "
                "change or per run, never by a workflow"
            )
        for key, accepted in SETTINGS.items():
            value = flow.get(key)
            if value is not None and value not in accepted:
                findings.append(
                    f"workflow {name}: {key} {value!r} is not one of "
                    f"{', '.join(accepted)}"
                )
        parallel = flow.get("parallel")
        if parallel is not None and (
            isinstance(parallel, bool) or not isinstance(parallel, int) or parallel < 1
        ):
            findings.append(
                f"workflow {name}: parallel {parallel!r} is not a positive integer"
            )
        profile = flow.get("profile")
        if profile is not None and (
            not isinstance(profile, str) or profile not in profiles
        ):
            findings.append(
                f"workflow {name}: profile {profile!r} is not one of "
                f"{', '.join(sorted(profiles)) or 'none'}"
            )
        decisions = flow.get("decisions")
        if decisions is not None and decisions not in DECISIONS:
            findings.append(
                f"workflow {name}: decisions {decisions!r} is not one of "
                f"{', '.join(DECISIONS)}"
            )
        if "commands" in flow:
            findings.append(
                f"workflow {name}: commands belong in a top-level "
                "[commands.<group>] table, not inside a workflow"
            )
        grants = flow.get("grants")
        if grants is not None:
            if not isinstance(grants, list) or not all(
                isinstance(item, str) for item in grants
            ):
                findings.append(
                    f"workflow {name}: grants {grants!r} is not a list of classes"
                )
            else:
                try:
                    check_grants(grants, "grants")
                except ValueError as error:
                    findings.append(f"workflow {name}: {error}")
    return findings + _check_commands(registry, skills_dir)


def listing(registry: Registry) -> list[list[str]]:
    """One row per tier: name, schema, cadence, level and profile, `-` for
    a value the tier leaves out, and `default` after the registry's default
    tier."""
    workflows = registry.get("workflows", {})
    default = registry.get("default")
    if isinstance(default, str):
        default = WORKFLOW_ALIASES.get(default, default)
    rows: list[list[str]] = []
    for name, flow in workflows.items():
        row = [name] + [
            str(flow.get(key, "-")) for key in ("schema", "loop", "autonomy", "profile")
        ]
        if name == default:
            row.append("default")
        rows.append(row)
    return rows


def _change_schema(lines: Sequence[str]) -> str | None:
    """The schema a change's `.openspec.yaml` lines name, or None."""
    for line in lines:
        match = SCHEMA_RE.match(line)
        if match:
            return unquote(match.group(1))
    return None


def write(
    registry: Registry,
    tier: str,
    change_dir: Path,
    decisions: str | None = None,
) -> str | None:
    """Writes a tier into a change's `.openspec.yaml`; returns the refusal,
    if any. The tier's `workflow:` and `profile:` lines are written, its
    `decisions:` line where the flag or the tier sets one, and its `grants:`
    line where it sets a list that is not empty; a line of that name already
    there is replaced in place, one that is absent is appended, and every
    other line is left as it was."""
    workflows = registry["workflows"]
    try:
        name = canonical_workflow(tier, "command line")
    except ValueError as error:
        return str(error)
    if name not in workflows:
        return f"unknown tier {tier!r}; the tiers are {', '.join(workflows)}"
    if decisions is not None and decisions not in DECISIONS:
        return f"decisions {decisions!r} is not one of {', '.join(DECISIONS)}"
    config = change_dir / ".openspec.yaml"
    if not config.is_file():
        return f"{config} does not exist"
    flow = workflows[name]
    lines = config.read_text(encoding="utf-8").splitlines()
    schema = _change_schema(lines)
    if schema != flow["schema"]:
        return (
            f"tier {name} is for schema {flow['schema']}, but the change is on "
            f"schema {schema or 'none'}"
        )
    written = [(WORKFLOW_RE, f"workflow: {name}")]
    if "profile" in flow:
        written.append((PROFILE_RE, f"profile: {flow['profile']}"))
    chosen = decisions if decisions is not None else flow.get("decisions")
    if chosen is not None:
        written.append((DECISIONS_RE, f"decisions: {chosen}"))
    if flow.get("grants"):
        written.append((GRANTS_RE, f"grants: [{', '.join(flow['grants'])}]"))
    for pattern, line in written:
        for index, existing in enumerate(lines):
            if pattern.match(existing):
                lines[index] = line
                break
        else:
            lines.append(line)
    config.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return None


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="workflow",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("command", choices=("check", "commands", "list", "write"))
    parser.add_argument(
        "target", nargs="*", help="write: the tier and the change folder"
    )
    parser.add_argument(
        "--decisions", help="write: the decisions status, open or defaulted"
    )
    parser.add_argument("--registry", type=Path, default=ROOT / ".agents/workflow.toml")
    parser.add_argument("--schemas", type=Path, default=ROOT / "openspec/schemas")
    parser.add_argument("--skills", type=Path, default=ROOT / ".agents/skills")
    args = parser.parse_args(argv)
    if len(args.target) != (2 if args.command == "write" else 0):
        parser.error("write takes <tier> <change folder>; others take no argument")
    if args.decisions is not None and args.command != "write":
        parser.error("--decisions belongs to write")
    try:
        registry = load(args.registry)
    except (OSError, tomllib.TOMLDecodeError) as error:
        print(f"workflow: {error}", file=sys.stderr)
        return 2
    if args.command == "commands":
        for flow, command, skill in commands(registry):
            print(f"{flow}\t{command}\t{skill}")
        return 0
    findings = check(registry, args.schemas, args.skills)
    for finding in findings:
        print(finding)
    if findings:
        return 1
    if args.command == "list":
        for row in listing(registry):
            print("\t".join(row))
        return 0
    if args.command == "write":
        refusal = write(registry, args.target[0], Path(args.target[1]), args.decisions)
        if refusal:
            print(f"workflow: {refusal}", file=sys.stderr)
            return 1
        return 0
    count = len(registry.get("workflows", {}))
    print(f"{args.registry}: {count} workflow(s), default {registry['default']}.")
    return 0


if __name__ == "__main__":  # pragma: no cover - CLI entry point
    raise SystemExit(main())
