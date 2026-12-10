"""Read the workflows beside `ci.yml` and check `[ci_only]` against them.

    python3 -m tools.ci.workflows check [--root DIR]

A pull request labeled `ci:skip` runs no gate, and a local proof of the tree
stands in for it. A workflow beside `ci.yml` that runs on a pull request only
when its changed files match a `paths:` filter, and that also skips a
`ci:skip` pull request, is a check only CI can run: no `make` target proves
it. `.github/ci.toml`'s `[ci_only]` table lists those workflows, so the verdict
`tools.ci.evidence` gives for `ci:skip` can say when a change reaches one.
`check` keeps the table and the workflows in step.

`check` reads every `.github/workflows/*.yml` and `*.yaml` under the root and
lists the ones that have a `pull_request` paths filter and a `ci:skip` guard.
It reports, one line each on stderr, every such workflow the table does not
list -- the line names the table in `.github/ci.toml` to add it to, a file with
no `[ci_only]` table included -- and every listed workflow that does not exist.
Exit codes: 0 clean, 1 something reported, 2 a malformed `.github/ci.toml` or a
root that is not a directory.

Deliberate choices:

- Only the `pull_request` event's `paths:` counts. A workflow's `push` filter
  may differ from it, and a push to `main` is never skipped by the label.
- The reader is line-based and standard library only, because the lint
  contract runs it with the system `python3` before anything is installed. It
  reads the plain block-YAML shape the repository's workflows use: a
  top-level `on:` (quoted or not) with `pull_request:` under it and a `paths:`
  list of `- "glob"` items (indented under the key or level with it),
  comments and blank lines allowed between them, or a one-line `paths: [...]`
  list of quoted items. A shape it cannot read never reads as "no filter" or as
  an empty list, which would hide a path-filtered workflow: `pull_request_paths`
  raises `WorkflowError` for a `paths-ignore` filter, a flow mapping on `on:` or
  `pull_request:`, and a `paths:` value that is not one of the two lists above
  (a list spread over several lines, an unquoted flow item, no globs), and
  `check` reports it as a problem. `actionlint` is what holds the workflow's own
  syntax.
- A guard is any line of the workflow that names `'ci:skip'`, comments aside,
  so an `if:` folded over several lines counts. Over-reporting only forces a
  listing, while a missed guard would leave a workflow unchecked. A workflow
  without a paths filter is not listed even with that guard: it runs on every
  pull request, so `ci:skip` alone decides whether it does, and a change never
  reaches it by path.

`check` also holds every job's runner to one expression, `RUNS_ON`: the
repository variable `LINUX_RUNS_ON` where it is set, a GitHub-hosted
`ubuntu-24.04` where it is not, and, on a pull request labeled
`ci:self-hosted`, `LINUX_RUNS_ON` only if it names a `self-hosted` runner.
Otherwise the expression hands `fromJSON` text that is not JSON, so the job
fails as it is evaluated, before any runner is asked for, instead of falling
back to a paid one. A job whose `runs-on:` is anything else -- a Windows or
macOS runner no self-hosted machine provides -- must name the label in its
own lines, which is how its `if:` skips it.
"""

from __future__ import annotations

import argparse
import re
import sys
from collections.abc import Sequence
from pathlib import Path

from tools.ci import scope

WORKFLOWS = Path(".github/workflows")
GUARD = "'ci:skip'"
SELF_HOSTED_LABEL = "'ci:self-hosted'"
RUNS_ON = (
    "${{ fromJSON("
    "!contains(github.event.pull_request.labels.*.name, 'ci:self-hosted')"
    " && (vars.LINUX_RUNS_ON || '\"ubuntu-24.04\"')"
    " || contains(vars.LINUX_RUNS_ON, 'self-hosted') && vars.LINUX_RUNS_ON"
    " || 'ci:self-hosted, and LINUX_RUNS_ON names no self-hosted runner'"
    ") }}"
)
_RUNS_ON = re.compile(r"^\s*runs-on:\s*(.*?)\s*$")
_JOB = re.compile(r"^  ([A-Za-z_][A-Za-z0-9_\-]*):\s*(?:#.*)?$")
_ON = re.compile(r"""^(?:on|"on"|'on'):\s*(.*?)\s*$""")
_QUOTED = r"""(?:"[^"]*"|'[^']*')"""
_FLOW_LIST = re.compile(rf"^\[\s*({_QUOTED}(?:\s*,\s*{_QUOTED})*)\s*\]\s*(?:#.*)?$")
_ITEM = re.compile(_QUOTED)
_KEY = re.compile(r"^(\s*)([A-Za-z_\-]+):\s*(.*?)\s*$")


class WorkflowError(ValueError):
    """A workflow whose pull_request filter the reader cannot read."""


def _indent(line: str) -> int:
    return len(line) - len(line.lstrip(" "))


def _content(lines: Sequence[str]) -> list[str]:
    """The lines that are neither blank nor a comment."""
    return [
        line for line in lines if line.strip() and not line.lstrip().startswith("#")
    ]


def _scalar(text: str) -> str:
    """One list item's value: quotes removed, a trailing comment cut off."""
    text = text.strip()
    if text[:1] in "\"'":
        end = text.find(text[0], 1)
        return text[1:end] if end > 0 else text[1:]
    return re.split(r"\s+#", text, maxsplit=1)[0].strip()


def _block(lines: Sequence[str], start: int) -> list[str]:
    """The lines indented deeper than `lines[start]`, up to the first that is not."""
    base = _indent(lines[start])
    block: list[str] = []
    for line in lines[start + 1 :]:
        if line.strip() and not line.lstrip().startswith("#") and _indent(line) <= base:
            break
        block.append(line)
    return block


def _child(lines: Sequence[str], name: str) -> tuple[str, list[str]] | None:
    """The value and body of the first `name:` at the lines' own top level."""
    shown = _content(lines)
    if not shown:
        return None
    top = min(_indent(line) for line in shown)
    for index, line in enumerate(lines):
        match = _KEY.match(line)
        if match and len(match[1]) == top and match[2] == name:
            return match[3], _block(lines, index)
    return None


def pull_request_paths(path: Path) -> tuple[str, ...] | None:
    """The globs of a workflow's `on: pull_request: paths:`, or None without one.

    The `push` event's own list is never read. Raises `WorkflowError`, naming the
    file, for a filter or event it cannot read rather than reading it as none."""
    lines = path.read_text(encoding="utf-8").splitlines()
    for index, line in enumerate(lines):
        match = _ON.match(line)
        if not match:
            continue
        if match[1].startswith("{"):
            raise WorkflowError(f"{path.as_posix()}: `on:` is a flow mapping")
        found = _child(_block(lines, index), "pull_request")
        if found is None:
            return None
        value, event = found
        if value.startswith("{") and not value.startswith("{}"):
            raise WorkflowError(f"{path.as_posix()}: `pull_request:` is a flow mapping")
        return _paths(event, path)
    return None


def _paths(event: Sequence[str], path: Path) -> tuple[str, ...] | None:
    name = path.as_posix()
    shown = _content(event)
    top = min((_indent(line) for line in shown), default=0)
    found: tuple[str, ...] | None = None
    for index, line in enumerate(event):
        match = _KEY.match(line)
        if not match or _indent(line) != top:
            continue
        key, value = match[2], match[3]
        if key == "paths-ignore":
            raise WorkflowError(f"{name}: pull_request has a `paths-ignore` filter")
        if key != "paths":
            continue
        if value.startswith("["):
            flow = _FLOW_LIST.match(value)
            if not flow:
                raise WorkflowError(
                    f"{name}: `paths:` is a list the reader cannot read; "
                    "write quoted items on one line, or a block list"
                )
            found = tuple(item[1:-1] for item in _ITEM.findall(flow[1]))
        elif value and not value.startswith("#"):
            raise WorkflowError(f"{name}: `paths:` is not a list of globs")
        else:
            found = _block_items(event, index, top)
            if not found:
                raise WorkflowError(f"{name}: `paths:` names no glob")
    return found


def _block_items(event: Sequence[str], index: int, base: int) -> tuple[str, ...]:
    """The `- item` lines under `event[index]`, indented or level with its key."""
    items: list[str] = []
    for line in _content(event[index + 1 :]):
        stripped = line.strip()
        if _indent(line) > base or (_indent(line) == base and stripped[:1] == "-"):
            if stripped.startswith("-"):
                items.append(_scalar(stripped[1:]))
            continue
        break
    return tuple(item for item in items if item)


def skips_ci_skip(path: Path) -> bool:
    """Whether a line of the workflow names `'ci:skip'`, an `if:` folded or not."""
    return any(
        GUARD in line
        for line in _content(path.read_text(encoding="utf-8").splitlines())
    )


def ci_only_candidates(root: Path) -> tuple[list[str], list[str]]:
    """Each workflow with a pull_request paths filter and a `ci:skip` guard, and
    a message for each guarded workflow whose filter the reader cannot read."""
    found: list[str] = []
    problems: list[str] = []
    folder = root / WORKFLOWS
    for path in sorted([*folder.glob("*.yml"), *folder.glob("*.yaml")]):
        if not skips_ci_skip(path):
            continue
        try:
            filtered = pull_request_paths(path) is not None
        except WorkflowError as error:
            problems.append(f"{error}: rewrite it in a shape the reader reads")
            continue
        if filtered:
            found.append(path.relative_to(root).as_posix())
    return found, problems


def runner_problems(path: Path) -> list[str]:
    """Each job of a workflow whose runner could fall back to a paid one.

    A job is a key two spaces in under the top-level `jobs:`. Its `runs-on:`
    must be `RUNS_ON`, or its own lines must name `'ci:self-hosted'`, the
    label its `if:` skips it by."""
    name = path.as_posix()
    lines = path.read_text(encoding="utf-8").splitlines()
    problems: list[str] = []
    in_jobs = False
    jobs: list[tuple[str, list[str]]] = []
    for line in lines:
        if line.strip() and not line.startswith((" ", "#")):
            in_jobs = line.rstrip() == "jobs:"
            continue
        if not in_jobs:
            continue
        job = _JOB.match(line)
        if job:
            jobs.append((job[1], []))
        elif jobs:
            jobs[-1][1].append(line)
    for job_name, body in jobs:
        shown = _content(body)
        runners = [m[1] for m in map(_RUNS_ON.match, shown) if m]
        if not runners or all(runner == RUNS_ON for runner in runners):
            continue
        text = "\n".join(shown)
        if SELF_HOSTED_LABEL in text:
            continue
        problems.append(
            f"{name}: job {job_name} has a runs-on: other than "
            f"tools.ci.workflows.RUNS_ON, so it could run on a GitHub-hosted "
            f"runner on a pull request labeled {SELF_HOSTED_LABEL}: use that "
            f"expression, or skip the job by that label in its if:"
        )
    return problems


def check(root: Path) -> list[str]:
    """What is wrong between the workflows and `[ci_only]`, one message each."""
    config = scope.load_config(root / scope.SETTINGS)
    listed = set(config.ci_only)
    candidates, problems = ci_only_candidates(root)
    problems.extend(
        f"{name} has a pull_request paths filter and skips ci:skip, so only CI "
        f"runs it when its paths change: add it to the [ci_only] table in "
        f"{scope.SETTINGS.as_posix()}"
        + ("" if config.ci_only else " (its [ci_only] table is missing or empty)")
        for name in candidates
        if name not in listed
    )
    problems.extend(
        f"{name} is listed in [ci_only] in {scope.SETTINGS.as_posix()} but "
        f"does not exist: remove it from the table"
        for name in config.ci_only
        if not (root / name).is_file()
    )
    folder = root / WORKFLOWS
    for path in sorted([*folder.glob("*.yml"), *folder.glob("*.yaml")]):
        problems.extend(runner_problems(path))
    return problems


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    check_parser = commands.add_parser(
        "check",
        help="compare [ci_only] with the path-filtered workflows, and check "
        "every job's runner",
    )
    check_parser.add_argument(
        "--root", type=Path, default=Path("."), help="the repository (default: .)"
    )
    args = parser.parse_args(argv)
    if not args.root.is_dir():
        print(f"workflows: {args.root} is not a directory", file=sys.stderr)
        return 2
    try:
        problems = check(args.root)
    except (ValueError, OSError) as error:
        print(f"workflows: {error}", file=sys.stderr)
        return 2
    for problem in problems:
        print(f"workflows: {problem}", file=sys.stderr)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
