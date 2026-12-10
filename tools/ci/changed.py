"""Run the linters that read one file at a time over a pull request's changed
files only.

`CHANGED_FILES` names a file holding a JSON list of the repository-relative
paths a pull request changes (the plan's `changed` output; `tools/ci/scope.py`).
A Makefile lint target calls this module when the variable is set and runs its
whole-tree recipe otherwise:

    python3 -m tools.ci.changed run py
    python3 -m tools.ci.changed run yaml
    python3 -m tools.ci.changed run spell --skip GLOBS -- CODESPELL_FLAGS...
    python3 -m tools.ci.changed run cpp
    python3 -m tools.ci.changed run shell -- SCRIPTS...

Each subcommand keeps the paths its linter owns, drops a path that no longer
exists, and runs the linter itself with the paths as separate arguments after
`--`. No shell reads a name, so a pull request's file names cannot become
commands or options. A name that is not a plain relative path -- not a string,
absolute, holding a `..` segment or a control character -- fails the run
instead of being skipped, since a list that holds one cannot be trusted.
Nothing owned by the linter means it does nothing and exits 0.

The linters' own exclusions still apply to the listed paths:

- ruff gets `--force-exclude`, which makes it honor its excludes for a path
  named on the command line;
- yamllint applies its `ignore-from-file` list to a named path on its own;
- codespell does not apply `--skip` to a named path, so the `--skip` globs
  are matched here, against the path and each directory above it, the way
  codespell's own walk matches them;
- buildifier gets only what `tools.cpp.sources bazel` lists, which leaves out
  the paths in `tools/quality/format-exclusions.txt`.

`shellcheck -x` reads the files a script sources, so a listed file that
another script names can change that script's result: then every script is
linted. The rule is deliberately blunt: the listed file's name anywhere in the
text of any script other than itself, whether in a `source` line, a `. FILE`
after a test, a directive or a comment, widens the run, and `/dev/null` is not
a name. A script that sources a path held in a variable with no mention of the
listed file's name cannot be seen.

codespell's whole-tree walk skips every hidden directory and file, but a file
named on its command line is skipped only for a hidden name of its own, so a
path with a hidden segment is dropped here unless the flags carry
`--check-hidden` or `-H`.

Every path reaches a linter as `./<path>`, after `--`, so a name that starts
with a dash, or is a lone `-`, is never an option or standard input. The
linters treat `./x` as `x`: ruff's `--force-exclude` and yamllint's
`ignore-from-file` match a `./`-prefixed path against the same rules.
"""

from __future__ import annotations

import argparse
import fnmatch
import json
import os
import posixpath
import subprocess
import sys
import unicodedata
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path

ENV = "CHANGED_FILES"
LINTERS = ("py", "yaml", "spell", "cpp", "shell")

PYTHON_SUFFIXES = (".py", ".pyi", ".ipynb")
PYTHON_NAMES = ("pyproject.toml",)
YAML_SUFFIXES = (".yml", ".yaml")
YAML_NAMES = (".yamllint",)


class ChangedError(Exception):
    """The list or the invocation cannot be trusted; the run fails."""


def _bad_character(char: str) -> bool:
    return unicodedata.category(char) in {"Cc", "Zl", "Zp"} or char == "�"


def _checked(entry: object) -> str:
    if not isinstance(entry, str):
        raise ChangedError(f"{ENV} lists {entry!r}, which is not a string")
    if not entry:
        raise ChangedError(f"{ENV} lists an empty path")
    if any(_bad_character(char) for char in entry):
        raise ChangedError(f"{ENV} lists {entry!r}, which holds a control character")
    if entry.startswith("/") or "\\" in entry:
        raise ChangedError(f"{ENV} lists {entry!r}, which is not a relative path")
    if ".." in entry.split("/"):
        raise ChangedError(f"{ENV} lists {entry!r}, which holds a '..' segment")
    return posixpath.normpath(entry)


def checked(entry: object) -> str:
    """`entry` as a plain relative path in normal form; raises `ChangedError`
    for anything else, as a listed entry would."""
    return _checked(entry)


def load(environ: Mapping[str, str]) -> list[str] | None:
    """The listed paths, or None when `CHANGED_FILES` is unset or empty: the
    whole tree. Raises `ChangedError` for a value that is not a JSON list of
    plain relative paths."""
    value = environ.get(ENV, "").strip()
    if not value:
        return None
    try:
        data = json.loads(Path(value).read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ChangedError(
            f"{ENV} {value!r} is not a readable JSON file: {error}"
        ) from error
    if not isinstance(data, list):
        raise ChangedError(f"{ENV} {value!r} does not hold a JSON list")
    seen: dict[str, None] = {}
    for entry in data:
        seen[_checked(entry)] = None
    return list(seen)


def existing(paths: Sequence[str], root: Path = Path()) -> list[str]:
    """The paths that are still files: a deleted or renamed-away one is
    dropped before any linter runs."""
    return [path for path in paths if (root / path).is_file()]


def _is_python(path: str) -> bool:
    return path.endswith(PYTHON_SUFFIXES) or posixpath.basename(path) in PYTHON_NAMES


def _is_yaml(path: str) -> bool:
    return path.endswith(YAML_SUFFIXES) or posixpath.basename(path) in YAML_NAMES


def spell_skipped(path: str, skip: str) -> bool:
    """Whether codespell's `--skip` globs (comma separated, written with a
    leading `./`) skip `path`, or a directory above it."""
    globs = [glob for glob in skip.split(",") if glob]
    parts = path.split("/")
    candidates = ["./" + "/".join(parts[: i + 1]) for i in range(len(parts))]
    return any(fnmatch.fnmatchcase(c, g) for c in candidates for g in globs)


def hidden(path: str) -> bool:
    """Whether a segment of `path` starts with a dot. codespell's own walk
    skips a hidden directory or file, but a file named on its command line is
    skipped only for a hidden name of its own, not for a hidden directory
    above it."""
    return any(part.startswith(".") for part in path.split("/"))


def checks_hidden(flags: Sequence[str]) -> bool:
    """Whether codespell's flags ask for hidden paths: `--check-hidden`, or `-H`
    alone or in a cluster of short flags. Unsure counts as asked, which lints
    more."""
    return any(
        flag.startswith("--check-h")
        or (flag.startswith("-") and not flag.startswith("--") and "H" in flag)
        for flag in flags
    )


def names_a_listed_file(
    listed: Sequence[str], scripts: Sequence[str], root: Path = Path()
) -> bool:
    """Whether the text of a script, other than a listed one itself, holds the
    name of a listed file. `/dev/null`, which a directive uses to say a file
    is not followed, does not count."""
    names = {posixpath.basename(path) for path in listed}
    for script in scripts:
        if script in listed:
            continue
        try:
            text = (root / script).read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        text = text.replace("/dev/null", "")
        if any(name in text for name in names):
            return True
    return False


def shell_scripts(
    listed: Sequence[str], scripts: Sequence[str], root: Path = Path()
) -> list[str]:
    """The scripts to lint: those listed, or every one when another script
    names a listed file."""
    scripts = existing([posixpath.normpath(s) for s in scripts], root)
    if names_a_listed_file(listed, scripts, root):
        return scripts
    return [script for script in scripts if script in set(listed)]


def bazel_files(listed: Sequence[str]) -> list[str]:
    """The listed Bazel files `tools.cpp.sources bazel` lists."""
    done = subprocess.run(
        [sys.executable, "-m", "tools.cpp.sources", "bazel"],
        capture_output=True,
        text=True,
        check=False,
    )
    if done.returncode != 0:
        raise ChangedError(f"tools.cpp.sources failed: {done.stderr.strip()}")
    owned = set(done.stdout.splitlines())
    return [path for path in listed if path in owned]


def command(
    linter: str,
    listed: Sequence[str],
    skip: str = "",
    extra: Sequence[str] = (),
    root: Path = Path(),
) -> list[str] | None:
    """The linter's argv over the listed paths it owns, or None when it owns
    none and has nothing to do."""
    paths = existing(listed, root)
    argv: list[str]
    if linter == "py":
        argv = ["ruff", "check", "--force-exclude"]
        paths = [path for path in paths if _is_python(path)]
    elif linter == "yaml":
        argv = ["yamllint", "-c", ".yamllint.yml"]
        paths = [path for path in paths if _is_yaml(path)]
    elif linter == "spell":
        argv = ["codespell", *extra]
        paths = [path for path in paths if not spell_skipped(path, skip)]
        if not checks_hidden(extra):
            paths = [path for path in paths if not hidden(path)]
    elif linter == "cpp":
        argv = ["buildifier", "-mode=check", "-lint=warn"]
        paths = bazel_files(paths)
    elif linter == "shell":
        argv = ["shellcheck", "-x"]
        # Every listed name counts as a source, a deleted one included.
        paths = shell_scripts(listed, extra, root)
    else:
        raise ChangedError(f"unknown linter {linter!r}")
    # `--` first, and every path as `./<path>`: a name that starts with a dash,
    # or is a lone `-`, is a path, never an option or standard input.
    return [*argv, "--", *(f"./{path}" for path in paths)] if paths else None


def run(
    linter: str,
    environ: Mapping[str, str],
    skip: str = "",
    extra: Sequence[str] = (),
    runner: Callable[[list[str]], int] | None = None,
) -> int:
    listed = load(environ)
    if listed is None:
        raise ChangedError(f"{ENV} is not set; a whole-tree run does not come here")
    argv = command(linter, listed, skip, extra)
    if argv is None:
        print(f"changed: no {linter} file is listed; nothing to lint")
        return 0
    if runner is not None:
        return runner(argv)
    try:
        return subprocess.run(argv, check=False).returncode
    except OSError as error:
        raise ChangedError(f"cannot run {argv[0]}: {error}") from error


def main(argv: Sequence[str] | None = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    extra: list[str] = []
    if "--" in args:
        split = args.index("--")
        args, extra = args[:split], args[split + 1 :]
    parser = argparse.ArgumentParser(prog="python3 -m tools.ci.changed")
    commands = parser.add_subparsers(dest="command", required=True)
    runner = commands.add_parser("run", help="run one linter over the listed files")
    runner.add_argument("linter", choices=LINTERS)
    runner.add_argument("--skip", default="", help="codespell's --skip globs")
    parsed = parser.parse_args(args)
    try:
        return run(parsed.linter, os.environ, parsed.skip, extra)
    except ChangedError as error:
        print(f"changed: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
