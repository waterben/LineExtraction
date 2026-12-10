"""The C++ and Bazel files the formatters and the analysis read.

`files(kind, candidates, exclusions)` keeps the candidates of one kind and
drops every path under tools/quality/format-exclusions.txt, the one list of
paths this repository never reformats. It is pure, so each rule is a plain
unit test; the command line gathers the candidates with Git -- tracked files
and new ones Git does not ignore, so a file is formatted before it is staged
-- and prints one per line:

    python3 -m tools.cpp.sources cpp|bazel [--under DIR]
"""

from __future__ import annotations

import argparse
import posixpath
import subprocess
import sys
from collections.abc import Iterable
from pathlib import Path

CPP_SUFFIXES = (".c", ".cc", ".cpp", ".h", ".hpp")
BAZEL_NAMES = ("BUILD", "BUILD.bazel", "MODULE.bazel", "REPO.bazel", "WORKSPACE")
EXCLUSIONS = Path("tools/quality/format-exclusions.txt")


def read_exclusions(text: str) -> list[str]:
    """The paths of an exclusions file: one per line, comments dropped."""
    lines = (line.strip() for line in text.splitlines())
    return [line for line in lines if line and not line.startswith("#")]


def is_kind(path: str, kind: str) -> bool:
    name = posixpath.basename(path)
    if kind == "cpp":
        return name.endswith(CPP_SUFFIXES)
    if kind == "bazel":
        return name in BAZEL_NAMES or name.endswith(".bzl")
    raise ValueError(f"unknown kind {kind!r}")


def is_excluded(path: str, exclusions: Iterable[str]) -> bool:
    for excluded in exclusions:
        prefix = excluded.rstrip("/") + "/"
        if path == excluded.rstrip("/") or path.startswith(prefix):
            return True
    return False


def files(
    kind: str, candidates: Iterable[str], exclusions: Iterable[str], under: str = ""
) -> list[str]:
    """The candidates of `kind` under `under`, without the excluded paths."""
    excluded = list(exclusions)
    base = under.rstrip("/") + "/" if under else ""
    return sorted(
        path
        for path in set(candidates)
        if path.startswith(base)
        and is_kind(path, kind)
        and not is_excluded(path, excluded)
    )


def candidates() -> list[str]:
    """Git's tracked files, and its new ones it does not ignore."""
    listed = subprocess.run(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"],
        capture_output=True,
        check=True,
    ).stdout.decode()
    return [path for path in listed.split("\0") if path and Path(path).is_file()]


def exclusions() -> list[str]:
    """The paths in tools/quality/format-exclusions.txt."""
    return read_exclusions(EXCLUSIONS.read_text(encoding="utf-8"))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("kind", choices=["cpp", "bazel"])
    parser.add_argument("--under", default="", help="only files under this path")
    args = parser.parse_args(argv)
    for path in files(args.kind, candidates(), exclusions(), args.under):
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
