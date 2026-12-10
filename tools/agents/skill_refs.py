"""The references a skill or guide makes resolve in the tree.

A skill tells its reader to run `make foo`, build `//pkg:target` and open
`tools/x/y.py`; when the target is renamed or the directory moves, nothing
else fails. This check reads every code span and fenced block of the skills
(`.agents/skills/**/*.md`), `AGENTS.md`, `CLAUDE.md`, `README.md` and the
tracked documents under `docs/` -- except `docs/internal/`, `docs/planning/`,
`docs/proposals/` and `docs/untracked/`, which write plans, outputs and future
files -- and reports a reference that does not resolve:

- `make <target>`: the Makefile defines the target;
- `//pkg` and `//pkg:target`: the package directory has a `BUILD.bazel`
  (`//dir/`, with a trailing slash, names a directory);
- a path whose first segment is a tracked top-level directory: it is a
  tracked file or directory, or `tools/agents/skill_refs_exceptions.txt`
  lists it for that file (`<file>: <reference>`, one per line).

A placeholder (`<x>`, `*`, `{a,b}`, `$X`), a user-local `*.local.*` file and a
build output (`dist/`, `build/`, `node_modules/`) is never a reference.

The check runs in the template only. A generated repository, which has a
`.agents/selection.toml`, keeps the template's skills and guides but not every
stack and module they name, so a reference there may dangle by design: the
check prints a note and passes. The one exception is a generated repository
whose `.agents/project.toml` maps commands in `[commands.make]`: there every
`make <target>` a skill names must be one the Makefile defines or the table
maps, so a skill never sends an agent to a command the repository cannot run.

    uv run python -m tools.agents.skill_refs [--root <repository>] [--files <path> ...]

It reads the files Git lists, tracked or untracked and not ignored, so a
reference to a file a change adds is found before it is staged.

It prints each finding as `<file>:<line>: <message>` and exits 1 on any, 2
when Git cannot list the files.
"""

from __future__ import annotations

import argparse
import re
import shlex
import subprocess
import sys
from collections.abc import Collection, Sequence
from pathlib import Path

from tools.agents import project_overlay
from tools.agents.adr_index import Finding

EXCEPTIONS = "tools/agents/skill_refs_exceptions.txt"
ANSWERS = ".agents/selection.toml"
ROOT_FILES = ("AGENTS.md", "CLAUDE.md", "README.md")
SKILLS = ".agents/skills/"
DOCS = "docs/"
# Documents under docs/ that hold plans, outputs and future files.
UNREAD = (
    "docs/internal/",
    "docs/planning/",
    "docs/proposals/",
    "docs/untracked/",
)
OUTPUTS = ("dist/", "build/", "node_modules/")

_FENCE_RE = re.compile(r"^\s*(`{3,}|~{3,})(.*)$")
_SPAN_RE = re.compile(r"`([^`]+)`")
_TARGET_RE = re.compile(r"^([A-Za-z0-9_.%-][\w.% \t-]*?)[ \t]*::?(?![=:])", re.M)
_TARGET_WORD_RE = re.compile(r"^[A-Za-z][\w-]*$")
# make options that take their value as the next word.
_MAKE_VALUE_FLAGS = ("-C", "-f", "-I", "-j", "-o", "-W", "-l")
_PLACEHOLDER_RE = re.compile(r"[<>*{}$|]")
_PATH_RE = re.compile(r"^[\w.@+-][\w./@+-]*$")
_LABEL_RE = re.compile(r"^//([\w./+-]*)(?::[\w./+-]+)?$")


def parse_exceptions(text: str) -> set[tuple[str, str]]:
    """The `<file>: <reference>` lines of the exceptions file; blank lines and
    `#` comments are skipped."""
    pairs: set[tuple[str, str]] = set()
    for line in text.splitlines():
        line = line.strip()
        if line and not line.startswith("#") and ": " in line:
            file, reference = line.split(": ", 1)
            pairs.add((file.strip(), reference.strip()))
    return pairs


def is_read(path: str) -> bool:
    """Whether the check reads this tracked file."""
    if not path.endswith(".md"):
        return False
    if path in ROOT_FILES or path.startswith(SKILLS):
        return True
    return path.startswith(DOCS) and not path.startswith(UNREAD)


def make_targets(makefile: str) -> set[str]:
    """Every name the Makefile defines as a target, a `.PHONY` entry too."""
    names: set[str] = set()
    for match in _TARGET_RE.finditer(makefile):
        names.update(match.group(1).split())
    for match in re.finditer(r"^\.PHONY:(.*(?:\\\n.*)*)", makefile, re.M):
        names.update(match.group(1).replace("\\", " ").split())
    return names


def _segments(text: str) -> list[tuple[int, str]]:
    """The code spans and fenced lines of `text`, each with its line number."""
    found: list[tuple[int, str]] = []
    fence: str | None = None
    for number, line in enumerate(text.splitlines(), start=1):
        opener = _FENCE_RE.match(line)
        if fence is None:
            if opener and not (opener.group(1)[0] == "`" and "`" in opener.group(2)):
                fence = opener.group(1)
                continue
            found.extend((number, span) for span in _SPAN_RE.findall(line))
        elif (
            opener
            and opener.group(1)[0] == fence[0]
            and len(opener.group(1)) >= len(fence)
            and not opener.group(2).strip()
        ):
            fence = None
        else:
            found.append((number, line))
    return found


def make_goals(segment: str) -> list[str]:
    """The targets named after each `make` in a code span or fenced line,
    past its options, its `NAME=value` arguments and its option values, up
    to a word that is not a target name -- a redirect, `&&`, a comment, a
    placeholder."""
    if segment.lstrip().startswith("<!--"):
        return []  # prose in a generated-file marker, not a command
    try:
        words = shlex.split(segment, comments=True)
    except ValueError:
        words = segment.split()
    goals: list[str] = []
    for start, word in enumerate(words):
        if word != "make":
            continue
        skip = False
        for goal in words[start + 1 :]:
            if skip:
                skip = False
            elif goal in _MAKE_VALUE_FLAGS:
                skip = True
            elif goal.startswith("-") or "=" in goal:
                continue
            elif _TARGET_WORD_RE.match(goal):
                goals.append(goal)
            else:
                break
    return goals


def _clean(token: str) -> str:
    token = token.strip("`\"'(),;")
    if token.startswith("-") and "=" in token:
        token = token.rsplit("=", 1)[1]
    token = token.removeprefix("./")
    token = re.split(r"::|#", token, maxsplit=1)[0]
    token = re.sub(r":\d+(?::\d+)?$", "", token)
    return token.rstrip(".:") if not token.endswith("/") else token


def check_refs(
    root: Path, tracked: Sequence[str], exceptions: Collection[tuple[str, str]]
) -> list[Finding]:
    """Every reference in the read files of `tracked`, under `root`, that does
    not resolve."""
    files = set(tracked)
    dirs = {str(parent) for f in files for parent in Path(f).parents}
    dirs.discard(".")
    toplevel = {f.split("/", 1)[0] for f in files if "/" in f}
    targets = make_targets(
        (root / "Makefile").read_text(encoding="utf-8")
        if (root / "Makefile").is_file()
        else ""
    )

    def problems(segment: str) -> list[tuple[str, str]]:
        """The (reference, message) pairs of one code span or fenced line."""
        found: list[tuple[str, str]] = []
        for target in make_goals(segment):
            if not target.endswith("-") and target not in targets:
                found.append(
                    (
                        f"make {target}",
                        f"names `make {target}`, which the Makefile does not define",
                    )
                )
        for raw in segment.split():
            token = _clean(raw)
            if not token or _PLACEHOLDER_RE.search(token):
                continue
            label = _LABEL_RE.match(token)
            if label:
                package = label.group(1).split("/...")[0].rstrip("/")
                if not package or package.startswith("...") or package == "visibility":
                    continue
                if token.endswith("/") and package in dirs:
                    continue
                if not any(f"{package}/{n}" in files for n in ("BUILD.bazel", "BUILD")):
                    found.append(
                        (
                            token,
                            f"names the Bazel package `{token}`, which has no "
                            "BUILD.bazel",
                        )
                    )
                continue
            if "/" not in token or not _PATH_RE.match(token):
                continue
            if (
                ".local." in token
                or token.startswith(UNREAD)
                or any(out in f"{token}/" or token.startswith(out) for out in OUTPUTS)
            ):
                continue
            if token.split("/", 1)[0] not in toplevel:
                continue
            resolved = token.rstrip("/")
            if resolved not in files and resolved not in dirs:
                found.append((token, f"names `{token}`, which is not in the tree"))
        return found

    findings: list[Finding] = []
    for file in sorted(f for f in files if is_read(f)):
        path = root / file
        if not path.is_file():
            continue
        for number, segment in _segments(path.read_text(encoding="utf-8")):
            seen: set[str] = set()
            for reference, message in problems(segment):
                if (file, reference) in exceptions or reference in seen:
                    continue
                seen.add(reference)
                findings.append(Finding(file, number, message))
    return findings


def unmapped_targets(
    root: Path, tracked: Sequence[str], mapped: Collection[str]
) -> list[Finding]:
    """Every `make <target>` a skill names that neither the Makefile defines
    nor `[commands.make]` maps, for a generated repository whose overlay maps
    its commands."""
    targets = set(mapped) | make_targets(
        (root / "Makefile").read_text(encoding="utf-8")
        if (root / "Makefile").is_file()
        else ""
    )
    findings: list[Finding] = []
    for file in sorted(
        f for f in tracked if f.startswith(SKILLS) and f.endswith(".md")
    ):
        path = root / file
        if not path.is_file():
            continue
        seen: set[str] = set()
        for number, segment in _segments(path.read_text(encoding="utf-8")):
            for target in make_goals(segment):
                if target.endswith("-") or target in targets or target in seen:
                    continue
                seen.add(target)
                findings.append(
                    Finding(
                        file,
                        number,
                        f"names `make {target}`, which neither the Makefile "
                        "defines nor .agents/project.toml's [commands.make] maps",
                    )
                )
    return findings


def _tracked(root: Path) -> list[str] | None:
    try:
        result = subprocess.run(
            [
                "git",
                "-C",
                str(root),
                "ls-files",
                "--cached",
                "--others",
                "--exclude-standard",
            ],
            capture_output=True,
            text=True,
            check=True,
        )
    except (OSError, subprocess.CalledProcessError):
        return None
    return [f for f in result.stdout.splitlines() if (root / f).exists()]


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="skill_refs",
        description="Check that the references skills and guides make resolve.",
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="the repository whose skills and guides are checked",
    )
    parser.add_argument(
        "--files",
        nargs="+",
        help="the tracked files, instead of the list Git gives",
    )
    args = parser.parse_args(argv)
    if (args.root / ANSWERS).is_file():
        try:
            overlay = project_overlay.load(args.root / project_overlay.OVERLAY)
        except ValueError as error:
            print(error, file=sys.stderr)
            return 2
        make = overlay.get("commands", {}).get("make", {})
        if isinstance(make, dict) and make:
            tracked = args.files if args.files else _tracked(args.root)
            if tracked is None:
                print("skill_refs: cannot list the files with Git", file=sys.stderr)
                return 2
            findings = unmapped_targets(args.root, tracked, make)
            for finding in findings:
                print(finding, file=sys.stderr)
            if findings:
                return 1
            print("Every make target the skills name is defined or mapped.")
            return 0
        print(
            f"note: {ANSWERS} exists, so this is a generated repository, whose "
            "skills and guides name stacks it may not keep; references are not "
            "checked"
        )
        return 0
    tracked = args.files if args.files else _tracked(args.root)
    if tracked is None:
        print("skill_refs: cannot list the files with Git", file=sys.stderr)
        return 2
    exceptions_file = args.root / EXCEPTIONS
    exceptions = parse_exceptions(
        exceptions_file.read_text(encoding="utf-8") if exceptions_file.is_file() else ""
    )
    findings = check_refs(args.root, tracked, exceptions)
    for finding in findings:
        print(finding, file=sys.stderr)
    if findings:
        return 1
    print("Skill references passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
