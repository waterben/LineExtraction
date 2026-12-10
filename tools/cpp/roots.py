"""The directories this repository's own C++ packages live under.

tools/cpp/roots.txt lists them, one per line; `native` is the template's.
Nothing else names them: the C++ tools ask `read()`, the Makefile and the
release script ask the command line, and the few files that cannot ask --
the pull-request labeler, the scoped-CI areas -- carry a generated list
between two marker lines:

    paths = [
      # cpp-roots:begin
      "native/**",
      # cpp-roots:end
    ]

`blocks()` rewrites each such list from the roots, keeping the first line's
indentation, quoting and trailing text, and is pure, so it is a plain unit
test. The command line:

    python3 -m tools.cpp.roots              # one root per line
    python3 -m tools.cpp.roots --patterns   # //native/... for each root
    python3 -m tools.cpp.roots --universe   # //native/... + //libs/..., for a query
    python3 -m tools.cpp.roots --write      # rewrite the marked lists
    python3 -m tools.cpp.roots --check      # fail if one is stale
"""

from __future__ import annotations

import argparse
import posixpath
import re
import sys
from collections.abc import Iterable, Sequence
from pathlib import Path

from tools.cpp import sources

ROOTS = Path("tools/cpp/roots.txt")
BEGIN = re.compile(r"^\s*#\s*cpp-roots:begin\s*$")
END = re.compile(r"^\s*#\s*cpp-roots:end\s*$")
LISTED = re.compile(
    r"^(?P<pre>.*?)(?P<q>[\"'])(?P<root>[^\"']+)/\*\*(?P=q)(?P<post>.*)$"
)
GENERATED_SUFFIXES = (".yml", ".yaml", ".toml")
SAFE = re.compile(r"^[A-Za-z0-9_.-]+(?:/[A-Za-z0-9_.-]+)*$")


class RootsError(ValueError):
    """A roots file, or a marked list, that cannot be used as it is."""


def parse(text: str) -> list[str]:
    """The roots of a roots file: one per line, comments and blanks dropped.

    A root is a plain relative directory: no `.` or `..` part, no glob, no
    trailing slash, and none inside another, since a file would then belong
    to two of them."""
    roots: list[str] = []
    for number, raw in enumerate(text.splitlines(), start=1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split("/")
        if not SAFE.match(line) or any(part in (".", "..") for part in parts):
            raise RootsError(
                f"{ROOTS}:{number}: {line!r} is not a plain relative directory"
            )
        if line in roots:
            raise RootsError(f"{ROOTS}:{number}: {line} is listed twice")
        roots.append(line)
    if not roots:
        raise RootsError(f"{ROOTS} lists no directory")
    for root in roots:
        for other in roots:
            if root != other and root.startswith(other + "/"):
                raise RootsError(f"{ROOTS}: {root} is inside {other}")
    return roots


def read(path: Path = ROOTS) -> list[str]:
    """The roots tools/cpp/roots.txt lists."""
    return parse(path.read_text(encoding="utf-8"))


def patterns(roots: Iterable[str]) -> list[str]:
    """Each root as a Bazel target pattern."""
    return [f"//{root}/..." for root in roots]


def universe(roots: Iterable[str]) -> str:
    """The roots as one Bazel query expression."""
    return " + ".join(patterns(roots))


def root_of(path: str, roots: Iterable[str]) -> str | None:
    """The root a repository-relative path is under, None if it is under none."""
    normalized = posixpath.normpath(path)
    for root in roots:
        if normalized.startswith(root + "/"):
            return root
    return None


def header_filter(roots: Iterable[str]) -> str:
    """clang-tidy's --header-filter: a header under a root, wherever the
    build put it -- Bazel includes a package's public headers through a
    `_virtual_includes` copy under bazel-out that keeps the package path."""
    # A root is letters, digits, `_`, `-`, `.` and `/`; only `.` means
    # anything to clang-tidy's POSIX regular expressions.
    alternatives = "|".join(root.replace(".", r"\.") for root in roots)
    return f"(^|/)({alternatives})/"


def blocks(text: str, roots: Sequence[str], name: str = "<text>") -> str:
    """The text with every marked list rewritten to one line per root."""
    lines = text.splitlines(keepends=True)
    out: list[str] = []
    index = 0
    while index < len(lines):
        line = lines[index]
        out.append(line)
        index += 1
        if not BEGIN.match(line):
            continue
        body: list[str] = []
        while index < len(lines) and not END.match(lines[index]):
            body.append(lines[index])
            index += 1
        if index == len(lines):
            raise RootsError(f"{name}: a cpp-roots:begin has no cpp-roots:end")
        template = next((LISTED.match(b.rstrip("\n")) for b in body), None)
        if template is None:
            raise RootsError(
                f'{name}: a cpp-roots list needs a line like `- "<root>/**"` to copy'
            )
        ending = "\n" if body[0].endswith("\n") else ""
        pre, quote, post = template["pre"], template["q"], template["post"]
        out.extend(f"{pre}{quote}{root}/**{quote}{post}{ending}" for root in roots)
    return "".join(out)


def marked_files(candidates: Iterable[str]) -> list[str]:
    """The candidates that carry a marked list."""
    found = []
    for path in sorted(set(candidates)):
        if not path.endswith(GENERATED_SUFFIXES):
            continue
        text = Path(path).read_text(encoding="utf-8")
        if any(BEGIN.match(line) for line in text.splitlines()):
            found.append(path)
    return found


def regenerate(write: bool) -> list[str]:
    """The marked files whose lists are stale, rewritten when `write` is set."""
    roots = read()
    stale = []
    for path in marked_files(sources.candidates()):
        file = Path(path)
        text = file.read_text(encoding="utf-8")
        wanted = blocks(text, roots, path)
        if wanted != text:
            stale.append(path)
            if write:
                file.write_text(wanted, encoding="utf-8")
    return stale


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--patterns", action="store_true", help="as target patterns")
    mode.add_argument("--universe", action="store_true", help="as a query expression")
    mode.add_argument("--write", action="store_true", help="rewrite the marked lists")
    mode.add_argument("--check", action="store_true", help="fail on a stale list")
    args = parser.parse_args(argv)
    try:
        if args.write or args.check:
            stale = regenerate(write=args.write)
        else:
            roots = read()
    except (RootsError, OSError) as error:
        print(f"roots: {error}", file=sys.stderr)
        return 2
    if args.write:
        for path in stale:
            print(f"rewrote {path}")
        return 0
    if args.check:
        for path in stale:
            print(f"FAIL: {path} does not list {ROOTS}'s roots; run `make cpp-roots`")
        return 1 if stale else 0
    if args.patterns:
        print(" ".join(patterns(roots)))
    elif args.universe:
        print(universe(roots))
    else:
        print("\n".join(roots))
    return 0


if __name__ == "__main__":
    sys.exit(main())
