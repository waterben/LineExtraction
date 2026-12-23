"""A compile database for the C++ packages, from Bazel's own action graph.

clangd and clang-tidy read `compile_commands.json`: one entry per translation
unit, with the exact command Bazel compiles it with. `entries` turns
`bazel aquery --output=jsonproto` into those entries. It is pure, so it is a
plain unit test; the command line builds the packages first -- the
`_virtual_includes` an include path names exist only once Bazel has made
them -- then queries and writes the file:

    python3 -m tools.cpp.compile_commands [--output FILE] [BAZEL_FLAG...]

The database is made under `--config=clang`, because both of its readers are
clang and a gcc-only flag would be an error to them. Each entry runs in
Bazel's execution root, where every relative path in the command resolves,
and names its source by its path in the workspace, which is where an editor
and clang-tidy look for it. A vendored library's include directory is a system
one here, as a fetched dependency's is, since nothing here edits its headers.
Only the packages under the C++ roots
(tools/cpp/roots.txt) are built and listed; a source outside them -- a
dependency's, or a vendored library's -- is left out, since nothing here edits
or analyzes it.
"""

from __future__ import annotations

import argparse
import json
import posixpath
import re
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from tools.cpp import roots as cpp_roots


# The output tree Bazel keeps a second copy of every include directory in.
_OUTPUT_TREE = re.compile(r"^bazel-out/[^/]+/bin/")


def _vendored(directory: str, roots: Sequence[str]) -> bool:
    """Whether a relative include directory is under no root, as is a vendored
    library's or a fetched dependency's."""
    inside = posixpath.normpath(_OUTPUT_TREE.sub("", directory))
    if posixpath.isabs(inside) or inside == ".":
        return False
    return cpp_roots.root_of(f"{inside}/header", roots) is None


def vendored_as_system(arguments: Sequence[str], roots: Sequence[str]) -> list[str]:
    """The arguments, a vendored library's `-I<directory>` as `-isystem`.

    Bazel searches a fetched dependency's headers with `-isystem`, and those of
    a library vendored into this repository with `-I`, like its own.
    """
    found: list[str] = []
    for argument in arguments:
        directory = argument[2:] if argument.startswith("-I") else ""
        if directory and _vendored(directory, roots):
            found += ["-isystem", directory]
        else:
            found.append(argument)
    return found


def entries(
    aquery: dict[str, Any], execroot: str, workspace: str, roots: Sequence[str]
) -> list[dict[str, Any]]:
    """One compile_commands.json entry per C++ source under a root."""
    found: dict[str, dict[str, Any]] = {}
    for action in aquery.get("actions", []):
        if action.get("mnemonic") != "CppCompile":
            continue
        arguments = list(action["arguments"])
        try:
            at = arguments.index("-c") + 1
        except ValueError:
            continue
        source = arguments[at]
        if cpp_roots.root_of(source, roots) is None:
            continue
        absolute = f"{workspace.rstrip('/')}/{source}"
        arguments[at] = absolute
        found[absolute] = {
            "directory": execroot,
            "arguments": vendored_as_system(arguments, roots),
            "file": absolute,
        }
    return [found[path] for path in sorted(found)]


DOWNLOAD_ALL = "--remote_download_outputs=all"


def _bazel(*args: str) -> str:
    result = subprocess.run(
        ["bazel", *args], capture_output=True, text=True, check=False
    )
    if result.returncode != 0:
        sys.stderr.write(result.stderr)
        raise SystemExit(f"bazel {args[0]} failed")
    return result.stdout


def generate(output: Path, flags: Sequence[str] = ()) -> list[dict[str, Any]]:
    """Build the packages, query their compile actions and write the database."""
    flags = ["--config=clang", *flags]
    roots = cpp_roots.read()
    # Every output on disk, not only the top-level ones: a header a rule
    # generates, such as OpenCV's opencv2/opencv_modules.hpp, is read by clang
    # from the execution root, and a build served from a disk or remote cache
    # would otherwise leave it there unwritten.
    _bazel("build", *flags, DOWNLOAD_ALL, *cpp_roots.patterns(roots))
    query = f'mnemonic("CppCompile", {cpp_roots.universe(roots)})'
    aquery = json.loads(_bazel("aquery", *flags, query, "--output=jsonproto"))
    execroot = _bazel("info", *flags, "execution_root").strip()
    workspace = _bazel("info", *flags, "workspace").strip()
    database = entries(aquery, execroot, workspace, roots)
    output.write_text(json.dumps(database, indent=2) + "\n", encoding="utf-8")
    return database


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("compile_commands.json"),
        help="where to write it",
    )
    args, flags = parser.parse_known_args(argv)
    database = generate(args.output, flags)
    print(f"wrote {args.output}: {len(database)} translation units")
    return 0


if __name__ == "__main__":
    sys.exit(main())
