"""The Bazel target patterns `make test-cpp` runs for a pull request's changes.

`CHANGED_FILES` names a file holding a JSON list of the repository-relative
paths a pull request changes (`tools/ci/changed.py` reads and validates it).
Unset or empty, the whole tree is meant and this prints `//...`. Otherwise
each listed path is classified:

- a Bazel file -- `BUILD`, `BUILD.bazel`, a `.bzl` file, `MODULE.bazel`, its
  lock, `.bazelrc`, `.bazelversion`, `.bazelignore`, `REPO.bazel`, a
  `WORKSPACE` file, or anything under `tools/bazel/` -- can change any target,
  so it prints `//...`;
- a path under a C++ root (`tools/cpp/roots.txt`) is asked of Bazel, all of
  them in one `bazel cquery`: the test targets among
  `rdeps(//..., <the files>)` are printed, except a test tagged `manual`,
  which `//...` skips. A file Bazel does not know as a target -- deleted,
  outside every package, declared by no rule, `glob` or `exports_files` --
  fails the query, and a name Bazel could not be asked about safely is never
  asked: both print `//...`. When no rule other than one tagged `manual`
  depends on any of the files asked about, it prints `//...` too; a target Bazel knows that no rule depends on,
  beside a file a rule does depend on, cannot affect a test and is left out;
- a path in a Bazel package outside every C++ root, such as a vendored library
  under its own `BUILD.bazel`, prints `//...`: a test under a root can depend
  on it, and `//...` builds it;
- any other path is ignored.

When no path needs Bazel, or the tests found are none, nothing is printed and
the caller runs no Bazel. Any failure of the query prints `//...` as well: a
narrower run is only ever trusted when Bazel answered for every file. Every
widening says why on standard error, so a run that never narrows is visible.

`cquery` is used rather than `query` because it resolves `select()` under the
build's flags: `query` loads every branch of one, which fetches dependencies
the build never uses (a benchmark library's `libpfm`), and so fails where a
build succeeds. It takes the build and test flags the caller passes as
`BAZEL_FLAGS`; a startup flag does not belong there.

The patterns are one per line, so the caller can pass them to `bazel test`
unquoted. A path never reaches a shell: it is checked against a plain-name
pattern and quoted inside a single query argument. The command line:

    python3 -m tools.cpp.affected [--bazel BAZEL] [BAZEL_FLAG ...]
"""

from __future__ import annotations

import argparse
import os
import posixpath
import re
import subprocess
import sys
from collections.abc import Mapping, Sequence
from pathlib import Path

from tools.ci import changed
from tools.cpp import roots as roots_module

EVERYTHING = "//..."
# A test the `//...` wildcard skips, which naming it would run.
MANUAL = r'attr(tags, "\bmanual\b", //...)'

BAZEL_NAMES = frozenset(
    {
        "BUILD",
        "BUILD.bazel",
        "MODULE.bazel",
        "MODULE.bazel.lock",
        "REPO.bazel",
        ".bazelignore",
        ".bazelrc",
        ".bazelversion",
    }
)
BAZEL_DIRECTORY = "tools/bazel/"
# `cquery` ends a label_kind line with the configuration: ` (3b98930)`.
CONFIGURATION = r"(?: \([^)]*\))?"
TEST_LINE = re.compile(rf"^\S*_test rule (?P<label>//\S+?){CONFIGURATION}$")
RULE_LINE = re.compile(rf"^\S+ rule //\S+?{CONFIGURATION}$")


def is_bazel_file(path: str) -> bool:
    """Whether `path` can change what any target builds or runs."""
    name = posixpath.basename(path)
    return (
        name in BAZEL_NAMES
        or name.startswith("WORKSPACE")
        or name.endswith(".bzl")
        or path.startswith(BAZEL_DIRECTORY)
    )


def in_bazel_package(path: str, workdir: Path) -> bool:
    """Whether the nearest directory above `path` holding a `BUILD` or
    `BUILD.bazel` exists, up to the repository root. A `bazel-*` output
    symlink at the root is not a package."""
    if path.split("/", 1)[0].startswith("bazel-"):
        return False
    directory = posixpath.dirname(path)
    while True:
        if any(
            (workdir / directory / name).is_file() for name in ("BUILD", "BUILD.bazel")
        ):
            return True
        if not directory:
            return False
        directory = posixpath.dirname(directory)


def widen(subject: str, reason: str) -> list[str]:
    """`//...`, after saying on standard error what widened the run."""
    print(f"affected: widening to {EVERYTHING}: {subject}: {reason}", file=sys.stderr)
    return [EVERYTHING]


def _failure(stderr: str) -> str:
    """The line of Bazel's standard error that says why it failed."""
    lines = [line.strip() for line in stderr.splitlines() if line.strip()]
    first = next((line for line in lines if "ERROR" in line), None)
    return (first or (lines[0] if lines else "Bazel failed without a message"))[:300]


def _query(
    bazel: Sequence[str], flags: Sequence[str], paths: Sequence[str]
) -> tuple[list[str] | None, str]:
    """The test labels among the reverse dependencies of `paths`, or None and
    the reason when no target owns them or Bazel could not answer."""
    named = " ".join(f'"{path}"' for path in paths)
    expression = f"rdeps({EVERYTHING}, set({named})) except {MANUAL}"
    try:
        done = subprocess.run(
            [*bazel, "cquery", *flags, "--output=label_kind", expression],
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError as error:
        return None, str(error)
    if done.returncode != 0:
        return None, _failure(done.stderr)
    lines = done.stdout.splitlines()
    if not any(RULE_LINE.match(line) for line in lines):
        return None, "no rule reaches the changed files"
    return [m["label"] for line in lines if (m := TEST_LINE.match(line))], ""


def patterns(
    listed: Sequence[str] | None,
    roots: Sequence[str],
    bazel: Sequence[str] = ("bazel",),
    flags: Sequence[str] = (),
    workdir: Path = Path(),
) -> list[str]:
    """The patterns to test: `//...`, the test targets that reach the listed
    files, or nothing. `workdir` is the repository root."""
    if listed is None:
        return [EVERYTHING]
    asked: list[str] = []
    for path in listed:
        if is_bazel_file(path):
            return widen(path, "a Bazel file can change any target")
        if roots_module.root_of(path, roots) is None:
            if in_bazel_package(path, workdir):
                return widen(path, "in a Bazel package outside every C++ root")
            continue
        if not roots_module.SAFE.match(path):
            return widen(path, "not a plain name to put in a query")
        asked.append(path)
    if not asked:
        return []
    found, reason = _query(bazel, flags, sorted(set(asked)))
    if found is None:
        return widen("the query", reason)
    return sorted(set(found))


def affected(
    environ: Mapping[str, str],
    bazel: Sequence[str] = ("bazel",),
    flags: Sequence[str] = (),
) -> list[str]:
    """`patterns` for the files `CHANGED_FILES` lists in `environ`."""
    return patterns(changed.load(environ), roots_module.read(), bazel, flags)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument(
        "--bazel", default="bazel", help="the Bazel command (default: bazel)"
    )
    # Every other argument is a flag for each Bazel command, as BAZEL_FLAGS is.
    args, flags = parser.parse_known_args(argv)
    try:
        found = affected(os.environ, args.bazel.split(), flags)
    except (changed.ChangedError, roots_module.RootsError, OSError) as error:
        print(f"affected: {error}", file=sys.stderr)
        return 2
    for pattern in found:
        print(pattern)
    return 0


if __name__ == "__main__":
    sys.exit(main())
