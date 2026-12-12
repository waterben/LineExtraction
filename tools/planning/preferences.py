"""The repository's preferences, and how one key resolves across its files.

`.agents/preferences.toml` holds the repository's preferences as TOML
tables, one per group of keys. A person may set the same keys in the
gitignored `.agents/preferences.local.toml`. A missing file reads as
empty. There are six keys, and `DECLARED_IN` names the file that declares
each:

- `suggest.mode` says how a step ends with a line naming the next command:
  `aggressive`, `normal` or `off`.
- Five standing answers each stand in for a question a step asks, and each
  defaults to `ask`, which keeps the question: `archive.spec-links`
  (`ask`, `add` or `skip`), `archive.commit`, `walkthrough.commit` and
  `propose.commit` (`ask` or `commit`), and `run.scope-overflow` (`ask` or
  `narrow-and-backlog`).

A key resolves to the first of these that sets it, highest first: a value
passed with `--session`, the local file, the tracked file, then the key's
default. Every value given is validated, including one a higher source
outranks, so a bad value in a file is reported rather than silently beaten
by a session value. The source is `session`, `local`, `tracked` or
`default`.

    uv run python -m tools.planning.preferences resolve <key> \\
        [--session=<value>] [--local=<path>] [--tracked=<path>]

`resolve` prints the value and its source, tab separated. It prints the
error to stderr and exits 2 on an unknown key, a value the key does not
accept from any source, or a file that is not valid TOML. `--local` and
`--tracked` replace the committed paths, which tests use.

    uv run python -m tools.planning.preferences check [--local=<path>] [--tracked=<path>]

`check` reads both files, and a missing one reads as empty. It prints one
line per problem, naming the file and the key: a key or table no step
declares, and a value a declared key does not accept. It exits 1 on a
finding, 2 on a file that is not valid TOML, and 0 otherwise.

    uv run python -m tools.planning.preferences list [--local=<path>] [--tracked=<path>]

`list` prints every key with its value and its source, one key per line, in
the order `ACCEPTED` declares them, tab separated. It takes no key and no
`--session`, because a session value belongs to one key. It exits 2 as
`resolve` does, on a value a key does not accept or a file that is not valid
TOML.

    uv run python -m tools.planning.preferences record <key> \\
        [--session=<value>] [--local=<path>] [--tracked=<path>]

`record` resolves the key as `resolve` does and prints the one line a skill
shows when it acts on the answer without asking, naming the key, the value and
where it came from: ``standing answer `archive.commit` = `commit`
(`.agents/preferences.local.toml`)``. The origin is the file that set the value,
relative to the repository root where it lies under it, `stated this session`
for `--session`, and `the default` where no source set the key. A key that
resolves to `ask` prints nothing and exits 0, because the skill asks as it does
without the key and has nothing to record; a caller reads empty output as "ask",
and `resolve` is the command that says why. It exits 2 as `resolve` does.

`check` also holds the registry itself to `FORBIDDEN_TERMS`: push, pull
request, merge, credential, never-commit, gate and prerequisite. A declared
key or accepted value that names one is reported, saying no standing answer
covers it, because a preference is a standing answer to a question and none of
these may be answered in advance. A term matches whatever separates its words
(`pull-request`, `pull_request`, `PullRequest`), and anywhere in a word except
a term in `WORD_START_TERMS`, which matches only at the start of one, so
`pushed` and `automerge` name a push and a merge and `delegate` does not name a
gate.

    uv run python -m tools.planning.preferences remember <key> <value> \\
        [--local=<path>]

`remember` writes one answer to the local file, never the tracked one, and
prints a line naming the key, the value and the file. It edits the file's text,
so every other line, comment and table stays as written: it replaces the value
of a key the file already sets, adds the key after the last line of its table,
or appends the table. A missing file is created. It exits 2, with the reason on
stderr and nothing written, on an unknown key, a value the key does not accept,
a file that is not valid TOML, or a file the edit cannot extend, which it
detects by parsing the new text and comparing it with the old file's tables
plus the one answer. It takes no `--session` and writes nothing under
`--tracked`.
"""

from __future__ import annotations

import argparse
import copy
import os
import re
import sys
import tempfile
import tomllib
from collections.abc import Sequence
from pathlib import Path
from typing import Any

# The values each key accepts, and the value each takes when no source sets it.
ACCEPTED: dict[str, tuple[str, ...]] = {
    "suggest.mode": ("aggressive", "normal", "off"),
    "archive.spec-links": ("ask", "add", "skip"),
    "archive.commit": ("ask", "commit"),
    "walkthrough.commit": ("ask", "commit"),
    "propose.commit": ("ask", "commit"),
    "run.scope-overflow": ("ask", "narrow-and-backlog"),
}
DEFAULTS: dict[str, str] = {
    "suggest.mode": "aggressive",
    "archive.spec-links": "ask",
    "archive.commit": "ask",
    "walkthrough.commit": "ask",
    "propose.commit": "ask",
    "run.scope-overflow": "ask",
}
# The tracked file, relative to the repository root, that declares each key:
# the one whose step asks the question the key answers.
DECLARED_IN: dict[str, str] = {
    "suggest.mode": ".agents/skills/change-workflow/references/next-step.md",
    "archive.spec-links": ".agents/skills/openspec-archive/SKILL.md",
    "archive.commit": ".agents/skills/openspec-archive/SKILL.md",
    "walkthrough.commit": ".agents/skills/openspec-walkthrough/SKILL.md",
    "propose.commit": ".agents/skills/openspec-propose/SKILL.md",
    "run.scope-overflow": ".agents/skills/change-workflow/references/task-loop.md",
}

# What no key or accepted value may name: a standing answer never covers these.
FORBIDDEN_TERMS: tuple[str, ...] = (
    "push",
    "pull request",
    "merge",
    "credential",
    "never-commit",
    "gate",
    "prerequisite",
)
# The terms that match only at the start of a word, because they hide inside
# ordinary words: `gate` in `delegate`. Every other term matches anywhere, so
# a compound such as `automerge` or `autopush` is reported too.
WORD_START_TERMS: frozenset[str] = frozenset({"gate"})

ROOT = Path(__file__).resolve().parents[2]
TRACKED = ROOT / ".agents/preferences.toml"
LOCAL = ROOT / ".agents/preferences.local.toml"


def load(path: Path) -> dict[str, Any]:
    """The tables a preference file holds; a missing file reads as empty.
    Raises ValueError, naming the file, for a file that is not valid TOML."""
    if not path.is_file():
        return {}
    with path.open("rb") as handle:
        try:
            return tomllib.load(handle)
        except tomllib.TOMLDecodeError as error:
            raise ValueError(f"{path} is not valid TOML: {error}") from error


def lookup(table: dict[str, Any], key: str) -> Any:
    """The value a dotted key names in `table`, or None when it is not set."""
    node: Any = table
    for part in key.split("."):
        if not isinstance(node, dict) or part not in node:
            return None
        node = node[part]
    return node


def _accepts(key: str, value: Any, source: str) -> None:
    """Raises ValueError unless `value` is one `key` accepts."""
    if value not in ACCEPTED[key]:
        raise ValueError(
            f"{source}: {key} {value!r} is not one of {', '.join(ACCEPTED[key])}"
        )


def _names(text: str) -> list[str]:
    """The forbidden terms `text` names, in `FORBIDDEN_TERMS` order. A term
    matches anywhere, with any separator or none between its words, so
    `pull_request`, `PullRequest` and `automerge` all name one; a term in
    `WORD_START_TERMS` matches only at the start of a word, where a camel-case
    boundary counts as one."""
    spelled = re.sub(r"(?<=[a-z])(?=[A-Z])", " ", text).lower()
    named: list[str] = []
    for term in FORBIDDEN_TERMS:
        words = re.split(r"[ -]", term)
        start = r"(?<![a-z])" if term in WORD_START_TERMS else ""
        if re.search(start + r"[^a-z]*".join(words), spelled):
            named.append(term)
    return named


def _registry_findings() -> list[str]:
    """One finding per declared key, and per value a key accepts, that names
    a forbidden term."""
    findings: list[str] = []
    for key, values in ACCEPTED.items():
        for term in _names(key):
            findings.append(
                f"registry: {key} names {term!r}; no standing answer covers it"
            )
        for value in values:
            for term in _names(value):
                findings.append(
                    f"registry: {key} accepts {value!r}, which names {term!r}; "
                    "no standing answer covers it"
                )
    return findings


def _findings(node: dict[str, Any], prefix: str, path: Path) -> list[str]:
    """One finding per key or table in `node` no step declares, and per
    value a declared key does not accept. A table no step declares is
    reported once, not for each key under it."""
    findings: list[str] = []
    for name, value in node.items():
        dotted = f"{prefix}{name}"
        if not any(key == dotted or key.startswith(dotted + ".") for key in ACCEPTED):
            kind = "table" if isinstance(value, dict) else "key"
            findings.append(f"{path}: {dotted} is a {kind} no step declares")
        elif dotted in ACCEPTED:
            if value not in ACCEPTED[dotted]:
                accepted = ", ".join(ACCEPTED[dotted])
                findings.append(f"{path}: {dotted} {value!r} is not one of {accepted}")
        elif isinstance(value, dict):
            findings.extend(_findings(value, dotted + ".", path))
        else:
            findings.append(f"{path}: {dotted} must be a table, not {value!r}")
    return findings


def check(*, tracked: Path = TRACKED, local: Path = LOCAL) -> list[str]:
    """Every problem in the registry and the two files, each naming its file
    or the registry. Raises ValueError for a file that is not valid TOML,
    which is not a finding."""
    findings = _registry_findings()
    for path in (tracked, local):
        findings.extend(_findings(load(path), "", path))
    return findings


def resolve(
    key: str,
    *,
    session: str | None = None,
    local: Path = LOCAL,
    tracked: Path = TRACKED,
) -> tuple[str, str]:
    """The value of `key` and its source. Raises ValueError for an unknown
    key, or a value no source may give the key, from any source given."""
    if key not in ACCEPTED:
        raise ValueError(f"unknown key {key!r}; keys are {', '.join(ACCEPTED)}")
    sources: list[tuple[str, Any]] = []
    if session is not None:
        _accepts(key, session, "session")
        sources.append(("session", session))
    for name, path in (("local", local), ("tracked", tracked)):
        value = lookup(load(path), key)
        if value is not None:
            _accepts(key, value, f"{name} {path}")
            sources.append((name, value))
    if sources:
        source, value = sources[0]
        return value, source
    return DEFAULTS[key], "default"


def _origin(source: str, local: Path, tracked: Path) -> str:
    """Where a value of `source` came from, for a record line: the file that
    set it, relative to the repository root where it lies under it."""
    if source == "session":
        return "stated this session"
    if source == "default":
        return "the default"
    path = local if source == "local" else tracked
    try:
        path = path.resolve().relative_to(ROOT)
    except ValueError:
        pass
    return f"`{path}`"


def record(
    key: str,
    *,
    session: str | None = None,
    local: Path = LOCAL,
    tracked: Path = TRACKED,
) -> str | None:
    """The one-line record of the answer `key` resolves to, or None when it
    resolves to `ask`. Raises ValueError as `resolve` does."""
    value, source = resolve(key, session=session, local=local, tracked=tracked)
    if value == "ask":
        return None
    origin = _origin(source, local, tracked)
    return f"standing answer `{key}` = `{value}` ({origin})"


def _edited(text: str, key: str, value: str) -> str:
    """`text` with `key` set to `value`, every other line kept as written."""
    group, _, name = key.rpartition(".")
    lines = text.splitlines(keepends=True)
    header = re.compile(rf"^\s*\[\s*{re.escape(group)}\s*\]\s*(#.*)?$")
    start = next((i for i, line in enumerate(lines) if header.match(line)), None)
    if start is None:
        base = text if not text or text.endswith("\n") else text + "\n"
        gap = "\n" if base.strip() else ""
        return f'{base}{gap}[{group}]\n{name} = "{value}"\n'
    end = next(
        (i for i in range(start + 1, len(lines)) if lines[i].lstrip().startswith("[")),
        len(lines),
    )
    setting = re.compile(
        rf"^(\s*{re.escape(name)}\s*=\s*)(?:\"[^\"\n]*\"|'[^'\n]*')(\s*(?:#.*)?\r?\n?)$"
    )
    for i in range(start + 1, end):
        if re.match(rf"^\s*{re.escape(name)}\s*=", lines[i]):
            match = setting.match(lines[i])
            if match is None:
                raise ValueError(f"cannot edit the line that sets {key}")
            lines[i] = f'{match.group(1)}"{value}"{match.group(2)}'
            return "".join(lines)
    last = max(
        (i for i in range(start, end) if lines[i].strip() or i == start), default=start
    )
    if not lines[last].endswith("\n"):
        lines[last] += "\n"
    lines.insert(last + 1, f'{name} = "{value}"\n')
    return "".join(lines)


def _with_answer(tables: dict[str, Any], key: str, value: str) -> dict[str, Any]:
    """A copy of `tables` with `key` set to `value`, as the file should parse."""
    expected = copy.deepcopy(tables)
    node = expected
    *groups, name = key.split(".")
    for part in groups:
        node = node.setdefault(part, {})
        if not isinstance(node, dict):
            raise ValueError(f"{part} is not a table")
    node[name] = value
    return expected


def remember(key: str, value: str, *, local: Path = LOCAL) -> None:
    """Write `key = value` to the local file, keeping its other lines, and
    create the file when it is missing. Raises ValueError, writing nothing, for
    an unknown key, a value the key does not accept, a file that is not valid
    TOML, or a file whose edit does not parse to the old tables plus the one
    answer."""
    if key not in ACCEPTED:
        raise ValueError(f"unknown key {key!r}; keys are {', '.join(ACCEPTED)}")
    _accepts(key, value, "value")
    old = load(local)
    # A linked file is written through its link, and its line endings are kept.
    target = local.resolve()
    text = target.read_bytes().decode("utf-8") if target.is_file() else ""
    try:
        new = _edited(text, key, value)
        parsed = tomllib.loads(new)
        expected = _with_answer(old, key, value)
    except (tomllib.TOMLDecodeError, ValueError) as error:
        raise ValueError(f"{local} cannot take {key}: {error}") from error
    if parsed != expected:
        raise ValueError(f"{local} cannot take {key}: the edit changed other keys")
    handle, name = tempfile.mkstemp(dir=target.parent, prefix=".preferences-")
    try:
        with os.fdopen(handle, "w", encoding="utf-8", newline="") as out:
            out.write(new)
        if target.exists():
            os.chmod(name, target.stat().st_mode & 0o777)
        else:
            os.chmod(name, 0o644)
        os.replace(name, target)
    except BaseException:
        Path(name).unlink(missing_ok=True)
        raise


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="preferences",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "command", choices=("resolve", "record", "remember", "list", "check")
    )
    parser.add_argument(
        "key",
        nargs="?",
        help="resolve, record and remember: a dotted key, such as suggest.mode",
    )
    parser.add_argument("value", nargs="?", help="remember: the value to write")
    parser.add_argument("--session", default=None, help="a value stated this session")
    parser.add_argument("--local", type=Path, default=LOCAL)
    parser.add_argument("--tracked", type=Path, default=TRACKED)
    args = parser.parse_args(argv)
    takes_key = args.command in ("resolve", "record", "remember")
    if (args.key is not None) != takes_key:
        parser.error("resolve, record and remember take a key; list and check none")
    if (args.value is not None) != (args.command == "remember"):
        parser.error("remember takes a value after the key; no other command does")
    if args.session is not None and args.command in ("list", "check", "remember"):
        parser.error("--session is a value for resolve or record, which take a key")
    try:
        if args.command == "remember":
            remember(args.key, args.value, local=args.local)
            print(f"preferences: {args.key} = {args.value} in {args.local}")
            return 0
        if args.command == "list":
            rows = [
                (key, *resolve(key, local=args.local, tracked=args.tracked))
                for key in ACCEPTED
            ]
            for row in rows:
                print("\t".join(row))
            return 0
        if args.command == "record":
            line = record(
                args.key, session=args.session, local=args.local, tracked=args.tracked
            )
            if line is not None:
                print(line)
            return 0
        if args.command == "check":
            findings = check(tracked=args.tracked, local=args.local)
            for finding in findings:
                print(finding)
            if findings:
                return 1
            print(f"preferences: no finding in {args.tracked} or {args.local}.")
            return 0
        value, source = resolve(
            args.key, session=args.session, local=args.local, tracked=args.tracked
        )
    except (OSError, ValueError) as error:
        print(f"preferences: {error}", file=sys.stderr)
        return 2
    print(f"{value}\t{source}")
    return 0


if __name__ == "__main__":  # pragma: no cover - CLI entry point
    raise SystemExit(main())
