"""Run the gate's targets, with make or with the commands a repository maps.

The gate, its proof and its scoping name targets in the template's spelling,
`lint-py`, `test-cpp`. By default each runs as `make <target>`, and
`make -s ci-steps` lists each gate step's targets. A repository that runs
everything through Bazel and keeps no Makefile sets `runner = "commands"` in
`.github/ci.toml`'s `[gate]` table instead: a target then runs as the command
`.agents/project.toml`'s `[commands.make]` table maps it to, and
`[gate.steps]` in the same file lists each step's targets
(docs/development/ci.md#a-repository-without-a-makefile).

    python3 -m tools.ci.targets steps
    python3 -m tools.ci.targets run [NAME=value...] TARGET...

`steps` prints the steps as `make -s ci-steps` does. `run` runs each target
in turn and stops at the first that fails, with its exit status. A
`NAME=value` word is a make variable on the command line under make; under
`commands` it is an environment variable of every command, and fills the
command's `{NAME}` where its mapping names one. Only the standard library
is used, so CI can call this before anything is installed.
"""

from __future__ import annotations

import argparse
import os
import re
import shlex
import subprocess
import sys
import tomllib
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

from tools.ci.proof import STEP_NAMES
from tools.ci.scope import SETTINGS, Config, load_config

OVERLAY = Path(".agents/project.toml")
ASSIGNMENT = re.compile(r"^([A-Z][A-Z0-9_]*)=(.*)$", re.DOTALL)


class TargetError(RuntimeError):
    """A target this repository cannot run, or a setting that says how not."""


def config(root: Path) -> Config:
    """The repository's `.github/ci.toml`, or the defaults without one."""
    return load_config(root / SETTINGS)


def _overlay(root: Path) -> dict[str, Any]:
    path = root / OVERLAY
    if not path.is_file():
        raise TargetError(f'{OVERLAY} is missing; runner = "commands" reads it')
    try:
        return tomllib.loads(path.read_text(encoding="utf-8"))
    except tomllib.TOMLDecodeError as error:
        raise TargetError(f"{OVERLAY}: {error}") from error


def steps_text(root: Path) -> str:
    """Each gate step's leaf targets, one line per step, as `make -s ci-steps`
    prints them."""
    settings = config(root)
    if settings.runner == "make":
        done = subprocess.run(
            ["make", "-s", "--no-print-directory", "ci-steps"],
            cwd=root,
            check=False,
            capture_output=True,
            text=True,
        )
        if done.returncode != 0:
            detail = done.stderr.strip()
            raise TargetError(f"make ci-steps exited {done.returncode}: {detail}")
        return done.stdout
    steps = settings.steps or {}
    return "".join(" ".join([step, *steps.get(step, ())]) + "\n" for step in STEP_NAMES)


def command(
    root: Path, target: str, variables: Mapping[str, str] | None = None
) -> list[str]:
    """The argument list that runs `target` here, with `variables`.

    Under make the variables are command-line assignments. Under `commands`
    the target's mapping must exist; a `{NAME}` or `{NAME:default}` in it is
    filled from `variables`, as `project_overlay command` fills it, and the
    command runs under bash."""
    variables = dict(variables or {})
    if config(root).runner == "make":
        return ["make", *(f"{k}={v}" for k, v in variables.items()), target]
    # Imported here: a repository on make needs no overlay at all.
    from tools.agents.project_overlay import VARIABLE_RE
    from tools.agents.project_overlay import command as mapped_command

    overlay = _overlay(root)
    mapping = overlay.get("commands", {}).get("make", {}).get(target)
    if not isinstance(mapping, str) or not mapping.strip():
        raise TargetError(
            f"{OVERLAY} [commands.make] maps no {target}, and "
            '.github/ci.toml runs the gate with runner = "commands"'
        )
    named = {match.group(1) for match in VARIABLE_RE.finditer(mapping)}
    words = [f"{k}={v}" for k, v in variables.items() if k in named]
    try:
        line = mapped_command(overlay, shlex.join(["make", target, *words]))
    except ValueError as error:
        raise TargetError(str(error)) from error
    return ["bash", "-c", line]


def describe(root: Path, target: str) -> str:
    """The command `target` runs, as one line for a person or a check."""
    argv = command(root, target)
    return argv[2] if argv[:2] == ["bash", "-c"] else shlex.join(argv)


def recipe(root: Path, target: str) -> str:
    """What `target` would run, as text, without running it: `make -n`'s
    output under make, the mapped command under `commands`. A check reads it
    to see that a target runs the tool it should, whichever runner is on."""
    if config(root).runner != "make":
        return describe(root, target)
    done = subprocess.run(
        ["make", "-n", "--no-print-directory", target],
        cwd=root,
        check=False,
        capture_output=True,
        text=True,
    )
    if done.returncode != 0:
        raise TargetError(f"make -n {target} exited {done.returncode}: {done.stderr}")
    return done.stdout


def run(
    root: Path,
    targets: Sequence[str],
    variables: Mapping[str, str] | None = None,
    env: Mapping[str, str] | None = None,
) -> int:
    """Run each target in turn; 0, or the exit status of the first that
    failed. Under `commands` the variables are also in every command's
    environment, as make exports a command-line variable to its recipes."""
    variables = dict(variables or {})
    environment = {**(os.environ if env is None else env)}
    if config(root).runner == "make":
        # One make for them all, as `make a b` runs: it stops at the first
        # that fails.
        argv = ["make", *(f"{k}={v}" for k, v in variables.items()), *targets]
        return subprocess.run(argv, cwd=root, check=False, env=environment).returncode
    environment.update(variables)
    for target in targets:
        argv = command(root, target, variables)
        status = subprocess.run(argv, cwd=root, check=False, env=environment)
        if status.returncode != 0:
            return status.returncode
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    sub = parser.add_subparsers(dest="verb", required=True)
    sub.add_parser("steps", help="print each gate step's targets, as make ci-steps")
    running = sub.add_parser("run", help="run targets, make's way or as mapped")
    running.add_argument("words", nargs="+", metavar="[NAME=value...] TARGET")
    args = parser.parse_args(argv)
    root = Path.cwd()
    try:
        if args.verb == "steps":
            sys.stdout.write(steps_text(root))
            return 0
        variables: dict[str, str] = {}
        targets: list[str] = []
        for word in args.words:
            assignment = ASSIGNMENT.match(word)
            if assignment and not targets:
                variables[assignment.group(1)] = assignment.group(2)
            else:
                targets.append(word)
        if not targets:
            parser.error("run needs a target")
        return run(root, targets, variables)
    except TargetError as error:
        print(f"targets: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
