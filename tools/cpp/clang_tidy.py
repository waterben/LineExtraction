"""The clang-tidy gate: the C++ sources under the C++ roots, no finding allowed.

The roots are tools/cpp/roots.txt's, and the checks the root `.clang-tidy`'s;
this runs them and fails on any finding, with no advisory mode. A header is
analyzed through the sources that include it, when it is under a root too
(`--header-filter`), so a header no source includes is not analyzed at all
-- a header-only package needs a test that includes it, which it needs
anyway. A header a target reaches through a dependency's `includes` is
searched as a system header here (`DEPENDENCY_HEADERS`), so its findings stay
hidden; docs/internal/backlog.md has the item on them.

Coverage is checked, not assumed: every C++ source under a root that
tools/cpp/sources.py lists must have an entry in the compile database, so a
file no target compiles fails the gate instead of passing it unread.

    python3 -m tools.cpp.clang_tidy [--files PATH...] [BAZEL_FLAG...]

By default every translation unit is analyzed. Given a list of changed files
-- `--files`, or `CHANGED_FILES` naming a JSON list as `tools/ci/changed.py`
reads it -- only the translation units a changed file can affect are, chosen
by `select`:

- a changed global input, one that can change what clang-tidy says about any
  file, analyzes everything: a `.clang-tidy`, the Bazel module, lock and
  settings (`.bazelrc`, `.bazelversion`, `.bazelignore`, `REPO.bazel`, a
  `WORKSPACE` file), a `.bzl` file, anything under `tools/cpp/` or
  `tools/bazel/`, the compiler's and the toolchain's pins
  (`containers/packages/ubuntu-cpp.txt`, `containers/packages/toolchain.env`)
  and the Makefile that runs this;
- a changed source is analyzed itself, and must be in the compile database
  unless it was deleted;
- a changed `BUILD` or `BUILD.bazel` file analyzes every translation unit
  under its directory and every one that includes a file under it, since a
  package's `defines` and `includes` reach its dependents;
- any other changed path -- a header above all -- analyzes the translation
  units that include it, read from the dependency file (`-MF`) Bazel wrote
  for each compile action while it built the packages for the database.
  When a translation unit's dependency file is missing or unreadable, which
  units include the path is unknown and everything is analyzed. That holds
  for a path under a root or with a header's suffix; any other path, a
  document say, that no known dependency names is ignored.

Each widening says why, and a narrowed run says how many units it kept. When
no changed path can reach a translation unit, nothing is built and the gate
passes at once. The coverage check is narrowed with it, to the changed sources.

The database is generated into a scratch directory, never over the
workspace's own compile_commands.json, which belongs to the editor.
"""

from __future__ import annotations

import argparse
import os
import posixpath
import shlex
import shutil
import subprocess
import sys
import tempfile
from collections.abc import Callable, Iterable, Mapping, Sequence
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from tools.ci import changed
from tools.cpp import compile_commands, roots, sources

# The build itself searches these headers with -I, so the compilers report
# their warnings. The checks clang-tidy adds have about 170 findings in them,
# which would fail every run; drop this once they are fixed.
DEPENDENCY_HEADERS = "--features=system_include_paths"
SOURCE_SUFFIXES = (".c", ".cc", ".cpp")
HEADER_SUFFIXES = (".h", ".hh", ".hpp", ".hxx", ".inc", ".inl", ".ipp", ".tpp")
PACKAGE_NAMES = ("BUILD", "BUILD.bazel")
# A changed file that can change what clang-tidy says about any file.
GLOBAL_NAMES = frozenset(
    {
        ".clang-tidy",
        ".bazelrc",
        ".bazelversion",
        ".bazelignore",
        "MODULE.bazel",
        "MODULE.bazel.lock",
        "REPO.bazel",
    }
)
GLOBAL_FILES = frozenset(
    {
        "Makefile",
        "containers/packages/ubuntu-cpp.txt",
        "containers/packages/toolchain.env",
    }
)
GLOBAL_DIRECTORIES = ("tools/cpp/", "tools/bazel/")


def unanalyzed(expected: Iterable[str], database: Iterable[str]) -> list[str]:
    """The expected sources that have no entry in the compile database."""
    have = set(database)
    return sorted(path for path in expected if path not in have)


def global_reason(path: str) -> str:
    """Why a changed `path` can change what clang-tidy says about any file,
    or "" when it cannot."""
    name = posixpath.basename(path)
    if name in GLOBAL_NAMES or path in GLOBAL_FILES:
        return "a global input of the analysis"
    if name.startswith("WORKSPACE") or name.endswith(".bzl"):
        return "a Bazel file every target can depend on"
    if path.startswith(GLOBAL_DIRECTORIES):
        return "the C++ and Bazel tooling itself"
    return ""


# --- which units a change reaches ---------------------------------------------


def parse_dependency_file(text: str) -> list[str]:
    """The prerequisites a make-style dependency file (`-MD -MF`) lists: every
    word after the first target's colon, continuation lines joined. An
    escaped space stays in its name."""
    joined = text.replace("\\\r\n", " ").replace("\\\n", " ")
    _, colon, rest = joined.partition(":")
    if not colon:
        return []
    words = rest.replace("\\ ", "\0").split()
    return [word.replace("\0", " ") for word in words]


def dependency_file(entry: Mapping[str, Any]) -> str | None:
    """The dependency file a compile command writes, as the command names it:
    the word after `-MF`, or `-MF` joined to it. None when it writes none."""
    arguments = list(entry.get("arguments") or shlex.split(entry.get("command", "")))
    for at, argument in enumerate(arguments):
        if argument == "-MF" and at + 1 < len(arguments):
            return str(arguments[at + 1])
        if argument.startswith("-MF") and len(argument) > 3:
            return str(argument[3:])
    return None


def read_dependencies(entry: Mapping[str, Any], workspace: str) -> set[str] | None:
    """The workspace-relative paths a translation unit's compile read, from
    its dependency file; None when there is none to read.

    A prerequisite is relative to the command's directory, Bazel's execution
    root, where a source directory and a `_virtual_includes` header are both
    links: each name is kept as written and as the workspace path it resolves
    to, so either spelling of a changed file finds it."""
    named = dependency_file(entry)
    if named is None:
        return None
    directory = str(entry.get("directory", ""))
    path = named if os.path.isabs(named) else os.path.join(directory, named)
    try:
        text = Path(path).read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    found: set[str] = set()
    base = workspace.rstrip("/") + "/"
    for dependency in parse_dependency_file(text):
        if not os.path.isabs(dependency):
            found.add(posixpath.normpath(dependency))
            dependency = os.path.join(directory, dependency)
        real = os.path.realpath(dependency)
        if real.startswith(base):
            found.add(real[len(base) :])
    return found


@dataclass(frozen=True)
class Selection:
    """What a narrowed run analyzes: `everything`, with the reason, or the
    workspace-relative `units`, and the changed `sources` the coverage check
    expects in the database."""

    everything: bool
    reason: str = ""
    units: tuple[str, ...] = ()
    sources: tuple[str, ...] = ()


def _in_directory(path: str, directory: str) -> bool:
    return not directory or path.startswith(directory.rstrip("/") + "/")


def reaches_a_unit(path: str, under: Sequence[str]) -> bool:
    """Whether a changed `path` may need the compile database at all: a
    global input, or a path under a root, a package file or a header
    anywhere. Anything else is ignored without building."""
    name = posixpath.basename(path)
    return bool(
        global_reason(path)
        or roots.root_of(path, under) is not None
        or name in PACKAGE_NAMES
        or name.endswith(HEADER_SUFFIXES + SOURCE_SUFFIXES)
    )


def select(
    listed: Sequence[str],
    units: Sequence[str],
    dependencies: Callable[[str], set[str] | None],
    under: Sequence[str],
) -> Selection:
    """The translation units a list of changed files reaches.

    `units` are the database's sources, workspace-relative, and
    `dependencies(unit)` the workspace-relative paths that unit's compile read,
    or None when that is unknown. It is asked at most once per unit."""
    for path in listed:
        reason = global_reason(path)
        if reason:
            return Selection(True, f"{path}: {reason}")
    known = set(units)
    chosen: set[str] = set()
    changed_sources: list[str] = []
    # (directory, why) for a package file; (path, needs) for anything else,
    # where `needs` says whether an unknown dependency file widens the run.
    packages: list[str] = []
    included: list[tuple[str, bool]] = []
    for path in listed:
        name = posixpath.basename(path)
        under_root = roots.root_of(path, under) is not None
        if name.endswith(SOURCE_SUFFIXES) and under_root:
            changed_sources.append(path)
            if path in known:
                chosen.add(path)
        elif name in PACKAGE_NAMES:
            directory = posixpath.dirname(path)
            packages.append(directory)
            chosen.update(unit for unit in units if _in_directory(unit, directory))
        else:
            included.append((path, under_root or name.endswith(HEADER_SUFFIXES)))
    if packages or included:
        cache: dict[str, set[str] | None] = {}
        for unit in units:
            if unit in chosen:
                continue
            if unit not in cache:
                cache[unit] = dependencies(unit)
            read = cache[unit]
            if read is None:
                needed = packages or [path for path, needs in included if needs]
                if needed:
                    return Selection(
                        True,
                        f"{needed[0]}: which units include it is unknown, "
                        f"{unit} has no readable dependency file",
                    )
                continue
            if any(path in read for path, _ in included) or any(
                _in_directory(dependency, directory)
                for directory in packages
                for dependency in read
            ):
                chosen.add(unit)
    return Selection(
        False,
        units=tuple(unit for unit in units if unit in chosen),
        sources=tuple(sorted(changed_sources)),
    )


# --- running -----------------------------------------------------------------


def _tidy(
    binary: str, database: Path, headers: str, source: str
) -> tuple[str, int, str]:
    result = subprocess.run(
        [binary, "--quiet", f"--header-filter={headers}", "-p", str(database), source],
        capture_output=True,
        text=True,
        check=False,
    )
    return source, result.returncode, (result.stdout + result.stderr).strip()


def _listed(files: Sequence[str] | None) -> list[str] | None:
    """The changed files: `--files` when given, else `CHANGED_FILES`'s list,
    else None for the whole tree. Both are held to `tools.ci.changed`'s rules
    for a path."""
    if files:
        return list(dict.fromkeys(changed.checked(path) for path in files))
    return changed.load(os.environ)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python3 -m tools.cpp.clang_tidy",
        description=(__doc__ or "").split("\n\n")[0],
    )
    parser.add_argument(
        "--files",
        nargs="+",
        action="extend",
        metavar="PATH",
        help="analyze only what these changed files reach (default: "
        "CHANGED_FILES's list, else every translation unit)",
    )
    # Every other argument is a flag for each Bazel command, as BAZEL_FLAGS is.
    args, flags = parser.parse_known_args(list(sys.argv[1:] if argv is None else argv))
    try:
        listed = _listed(args.files)
    except changed.ChangedError as error:
        print(f"clang_tidy: {error}", file=sys.stderr)
        return 2
    under = roots.read()
    if listed is not None and not any(reaches_a_unit(p, under) for p in listed):
        print("clang_tidy: no changed file reaches a C++ translation unit")
        return 0
    binary = shutil.which("clang-tidy")
    if binary is None:
        print(
            "clang_tidy: clang-tidy is not installed (containers/packages/ubuntu-cpp.txt)"
        )
        return 2
    workspace = Path.cwd()
    headers = roots.header_filter(under)
    with tempfile.TemporaryDirectory() as scratch:
        database = Path(scratch)
        entries = compile_commands.generate(
            database / "compile_commands.json", [DEPENDENCY_HEADERS, *flags]
        )
        everything = [str(entry["file"]) for entry in entries]
        narrowed = (
            None
            if listed is None
            else _narrowed(listed, entries, str(workspace), under)
        )
        if narrowed is None:
            files, expected = everything, _every_source(str(workspace), under)
        else:
            files, expected = narrowed
        missing = unanalyzed(expected, everything)
        for path in missing:
            print(
                f"FAIL: {os.path.relpath(path)} is in no compile action; no target builds it"
            )
        with ThreadPoolExecutor(max_workers=os.cpu_count() or 2) as pool:
            results = list(
                pool.map(lambda f: _tidy(binary, database, headers, f), files)
            )
    failed = [result for result in results if result[1] != 0]
    for source, _, output in failed:
        print(f"FAIL: {os.path.relpath(source)}\n{output}\n")
    print(f"clang_tidy: {len(files)} file(s), {len(failed)} with findings")
    return 1 if failed or missing else 0


def _every_source(workspace: str, under: Sequence[str]) -> list[str]:
    """Every C++ source under a root that sources.py lists, absolute."""
    candidates, exclusions = sources.candidates(), sources.exclusions()
    return [
        os.path.join(workspace, path)
        for root in under
        for path in sources.files("cpp", candidates, exclusions, under=root)
        if path.endswith(SOURCE_SUFFIXES)
    ]


def _narrowed(
    listed: Sequence[str],
    entries: Sequence[Mapping[str, Any]],
    workspace: str,
    under: Sequence[str],
) -> tuple[list[str], list[str]] | None:
    """The absolute sources to analyze for `listed` and the absolute changed
    sources the coverage check expects, those that still exist and that
    sources.py does not exclude; None when everything is analyzed."""
    base = workspace.rstrip("/") + "/"
    by_unit = {
        str(entry["file"])[len(base) :]: entry
        for entry in entries
        if str(entry["file"]).startswith(base)
    }
    selection = select(
        listed,
        sorted(by_unit),
        lambda unit: read_dependencies(by_unit[unit], workspace),
        under,
    )
    if selection.everything:
        print(f"clang_tidy: analyzing every unit: {selection.reason}", file=sys.stderr)
        return None
    exclusions = sources.exclusions()
    expected = [
        base + path
        for path in selection.sources
        if os.path.isfile(base + path) and not sources.is_excluded(path, exclusions)
    ]
    print(
        f"clang_tidy: the changed files reach {len(selection.units)} of "
        f"{len(by_unit)} translation unit(s)",
        file=sys.stderr,
    )
    return [base + unit for unit in selection.units], expected


if __name__ == "__main__":
    sys.exit(main())
