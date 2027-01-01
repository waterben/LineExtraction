"""The Doxygen comment check: every declaration in a C++ header is documented.

Each header under a package's `include/` or `src/` directory, under a C++
root (tools/cpp/roots.txt), is parsed by clang on its own, and every
declaration it makes is held to the comment form `cpp-governance` states:

- a public declaration has a `///` comment, and that comment opens with
  `@brief`;
- the comment has an `@param` for every named parameter of a function and
  an `@tparam` for every named parameter of a template;
- a function that returns a value says what with `@return`.

A declaration needs no comment of its own when it is private or protected,
in a `detail` or unnamed namespace, a destructor, defaulted or deleted, an
override (it inherits its base's), an enumerator, a friend, or inside a
function body; nor does a member of a group, `/// @{` to `/// @}`, which
the group's comment documents. Any comment a declaration does carry is held
to the form all the same. A namespace is not checked: one namespace has many
declarations, and the comment on it is held in review, or by `make docs-cpp`
where the `doxygen` module is on. Only what a C++ header declares inside a
namespace is read: the global namespace holds none of this repository's
declarations (`google-global-names-in-headers`).

Each header is also compiled with clang's `-Wdocumentation`, which rejects
an `@param` naming no parameter and an `@return` on a `void` function; the
root `.clang-tidy` turns the same warning on for every source. This check
adds what clang leaves out, a declaration or a parameter with no comment at
all.

A header may include the dependencies Bazel fetches, so each is parsed with
the include paths and definitions Bazel's own compile actions pass, read from
a compile database that `tools.cpp.compile_commands` builds first. A header
clang cannot parse on its own is a finding too.

Where headers predate the check, `doc-comments-baseline.txt`, beside this
file, lists the findings it accepts, without line numbers. The check fails on
a finding the list does not name and on a listed one that is gone, so the
list only shrinks; `--write-baseline` rewrites it from the current headers.
Without the file, every finding fails.

    python3 -m tools.cpp.doc_comments [--write-baseline] [HEADER...] [BAZEL_FLAG...]

With no header, every header under the roots is checked. clang++ comes with
the C++ toolchain (containers/packages/ubuntu-cpp.txt).
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from collections import Counter
from collections.abc import Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from tools.cpp import compile_commands, roots, sources

HEADER_SUFFIXES = (".h", ".hpp")
# The package directories whose headers are checked: a test's helpers are not.
CHECKED_DIRS = ("include", "src")

Node = dict[str, Any]

# The declarations that need a comment of their own when public.
DOCUMENTED = frozenset(
    {
        "CXXRecordDecl",
        "RecordDecl",
        "EnumDecl",
        "FieldDecl",
        "FunctionDecl",
        "CXXMethodDecl",
        "CXXConstructorDecl",
        "CXXConversionDecl",
        "VarDecl",
        "TypedefDecl",
        "TypeAliasDecl",
        "ConceptDecl",
    }
)
# The declarations whose comment, if any, is held to the form, but which need
# none: an enumerator is named by its enumeration's comment.
FORM_ONLY = frozenset({"EnumConstantDecl", "CXXDestructorDecl"})
FUNCTIONS = frozenset(
    {"FunctionDecl", "CXXMethodDecl", "CXXConstructorDecl", "CXXConversionDecl"}
)
TEMPLATES = frozenset(
    {
        "ClassTemplateDecl",
        "FunctionTemplateDecl",
        "TypeAliasTemplateDecl",
        "VarTemplateDecl",
    }
)
TEMPLATE_PARAMS = frozenset(
    {"TemplateTypeParmDecl", "NonTypeTemplateParmDecl", "TemplateTemplateParmDecl"}
)
# Children never walked: a function's body, and what a template instantiates.
SKIPPED = frozenset(
    {"CompoundStmt", "ClassTemplateSpecializationDecl", "FriendDecl", "LinkageSpecDecl"}
)


@dataclass(frozen=True)
class Problem:
    """One finding: where it is, and what is missing."""

    path: str
    line: int
    message: str

    def __str__(self) -> str:
        return f"{self.path}:{self.line}: {self.message}"


def headers(candidates: Iterable[str], cpp_roots: Iterable[str]) -> list[str]:
    """The headers under a package's include/ or src/ directory, under a root."""
    found = []
    for root in cpp_roots:
        base = root.rstrip("/") + "/"
        for path in candidates:
            if not path.startswith(base) or not path.endswith(HEADER_SUFFIXES):
                continue
            parts = path[len(base) :].split("/")
            if len(parts) >= 3 and parts[1] in CHECKED_DIRS:
                found.append(path)
    return sorted(set(found))


def _comment(
    node: Node, closing: frozenset[int] | set[int] = frozenset()
) -> Node | None:
    """The declaration's `///` comment, unless it is only a group's `/// @}`."""
    for child in node.get("inner", []):
        if child.get("kind") == "FullComment":
            begin = child.get("range", {}).get("begin", {})
            if begin.get("line", child.get("loc", {}).get("line")) in closing:
                return None
            found: Node = child
            return found
    return None


def _commands(comment: Node) -> tuple[list[str], set[str], set[str]]:
    """The block commands of a comment in order, and the names it documents."""
    blocks: list[str] = []
    params: set[str] = set()
    tparams: set[str] = set()
    for child in comment.get("inner", []):
        kind = child.get("kind")
        if kind == "BlockCommandComment":
            blocks.append(str(child.get("name", "")))
        elif kind == "ParamCommandComment" and "param" in child:
            params.add(str(child["param"]))
        elif kind == "TParamCommandComment" and "param" in child:
            tparams.add(str(child["param"]))
    return blocks, params, tparams


def _opens_with_brief(comment: Node) -> bool:
    """Whether `@brief` comes before any text of the comment's own."""
    for child in comment.get("inner", []):
        kind = child.get("kind")
        if kind == "ParagraphComment":
            text = "".join(str(t.get("text", "")) for t in child.get("inner", []))
            if text.strip():
                return False
            continue
        return bool(kind == "BlockCommandComment" and child.get("name") == "brief")
    return False


def _returns_value(node: Node) -> bool:
    if node.get("kind") == "CXXConstructorDecl":
        return False
    if node.get("kind") == "CXXConversionDecl":
        return True
    signature = str(node.get("type", {}).get("qualType", ""))
    return not signature.startswith("void (")


def _exempt(node: Node) -> bool:
    """Whether a declaration needs no comment of its own."""
    if any(
        node.get(flag)
        for flag in ("isImplicit", "explicitlyDefaulted", "explicitlyDeleted")
    ):
        return True
    return any(c.get("kind") == "OverrideAttr" for c in node.get("inner", []))


def _name(node: Node) -> str:
    return str(node.get("name") or "an unnamed " + str(node.get("kind")))


def _check(
    node: Node,
    where: tuple[str, int],
    tparams: Sequence[str],
    required: bool,
    closing: set[int],
) -> Iterator[Problem]:
    path, line = where
    name = _name(node)
    comment = _comment(node, closing)
    if comment is None:
        if required:
            yield Problem(path, line, f"{name} has no /// comment")
        return
    blocks, documented, documented_t = _commands(comment)
    if not _opens_with_brief(comment):
        yield Problem(path, line, f"the comment on {name} does not open with @brief")
    if node.get("kind") in FUNCTIONS:
        for child in node.get("inner", []):
            if child.get("kind") == "ParmVarDecl" and child.get("name"):
                if child["name"] not in documented:
                    yield Problem(path, line, f"{name}: no @param for {child['name']}")
        if _returns_value(node) and not {"return", "returns"} & set(blocks):
            yield Problem(path, line, f"{name} returns a value but has no @return")
    for tparam in tparams:
        if tparam not in documented_t:
            yield Problem(path, line, f"{name}: no @tparam for {tparam}")


GROUP_OPEN = re.compile(r"^\s*///\s*@\{\s*$")
GROUP_CLOSE = re.compile(r"^\s*///\s*@\}\s*$")


def grouped_lines(text: str) -> tuple[set[int], set[int]]:
    """The 1-based lines inside a `/// @{` ... `/// @}` member group, and the
    lines that close one.

    The group's comment, the one that ends with `/// @{`, documents every
    declaration in it, and clang attaches it to the first one only. clang
    also attaches a closing `/// @}` to the next declaration, which that
    declaration's own comment is not.
    """
    inside: set[int] = set()
    closing: set[int] = set()
    depth = 0
    for number, line in enumerate(text.splitlines(), start=1):
        if GROUP_OPEN.match(line):
            depth += 1
        elif GROUP_CLOSE.match(line):
            depth = max(depth - 1, 0)
            closing.add(number)
        elif depth:
            inside.add(number)
    return inside, closing


def resolve_locations(node: object, last: dict[str, Any] | None = None) -> None:
    """Fill in the file and line clang's JSON dump leaves out of its locations.

    clang writes a location's `file` and `line` only where they differ from
    the location it wrote before, whichever node or key that one belongs to.
    A location in a macro is two, the spelling one and then the expansion one,
    so both take part, as do those of every node that is not checked. `node`
    is changed in place; `last` carries the state from one dump object to the
    next. Every location has an `offset`; `includedFrom` has none.
    """
    last = {} if last is None else last
    if isinstance(node, list):
        for item in node:
            resolve_locations(item, last)
    elif isinstance(node, dict):
        if "offset" in node:
            for key in ("file", "line"):
                if key in node:
                    last[key] = node[key]
                elif key in last:
                    node[key] = last[key]
        for value in node.values():
            if isinstance(value, dict | list):
                resolve_locations(value, last)


def _place(node: Node) -> tuple[str, int]:
    """The file and line a declaration stands at: for one a macro makes, or
    whose name a macro spells, where the macro is used."""
    spot = node.get("loc") or node.get("range", {}).get("begin", {})
    spot = spot.get("expansionLoc", spot)
    return str(spot.get("file", "")), int(spot.get("line", 0))


class _Walker:
    """Walks one resolved dump in document order."""

    def __init__(self, header: Path, source: str = "") -> None:
        self.header = header.resolve()
        self.shown = str(header)
        self.grouped, self.closing = grouped_lines(source)

    def walk(
        self, node: Node, public: bool = True, tparams: Sequence[str] = ()
    ) -> Iterator[Problem]:
        kind = str(node.get("kind", ""))
        here, line = _place(node)
        mine = Path(here).resolve() == self.header if here else False
        where = (self.shown, line)

        if kind in TEMPLATES:
            names = [
                str(c["name"])
                for c in node.get("inner", [])
                if c.get("kind") in TEMPLATE_PARAMS and c.get("name")
            ]
            for child in node.get("inner", []):
                # An instantiation, one of the skipped kinds, repeats the
                # template's members without their comments or access.
                if child.get("kind") in TEMPLATE_PARAMS | SKIPPED | {"FullComment"}:
                    continue
                # A function template's instantiation is an ordinary function
                # node, told apart by the arguments it was made with.
                if any(
                    c.get("kind") == "TemplateArgument" for c in child.get("inner", [])
                ):
                    continue
                yield from self.walk(child, public, names)
            return

        if mine and (kind in DOCUMENTED or kind in FORM_ONLY):
            if not (kind == "CXXRecordDecl" and node.get("isImplicit")):
                required = bool(
                    public
                    and line not in self.grouped
                    and kind in DOCUMENTED
                    and not _exempt(node)
                    and (
                        kind not in ("CXXRecordDecl", "RecordDecl", "EnumDecl")
                        or (node.get("completeDefinition") and node.get("name"))
                    )
                )
                if not _exempt(node) or _comment(node, self.closing) is not None:
                    yield from _check(node, where, tparams, required, self.closing)

        if kind in ("CXXRecordDecl", "RecordDecl"):
            access = node.get("tagUsed") != "class"
            for child in node.get("inner", []):
                child_kind = child.get("kind")
                if child_kind == "AccessSpecDecl":
                    access = child.get("access") == "public"
                    continue
                if child_kind in SKIPPED:
                    continue
                yield from self.walk(child, public and access)
            return

        for child in node.get("inner", []):
            child_kind = child.get("kind")
            if child_kind in SKIPPED or kind in FUNCTIONS:
                continue
            if kind == "NamespaceDecl" and (
                not node.get("name") or node.get("name") == "detail"
            ):
                yield from self.walk(child, False)
                continue
            yield from self.walk(child, public)


def dumps(text: str) -> Iterator[Node]:
    """The JSON objects of an `-ast-dump=json` run, which prints several."""
    decoder = json.JSONDecoder()
    index = 0
    while True:
        while index < len(text) and text[index] in " \t\r\n":
            index += 1
        if index >= len(text):
            return
        node, index = decoder.raw_decode(text, index)
        yield node


def check_dump(text: str, header: Path, source: str = "") -> list[Problem]:
    """The findings for one header in clang's JSON dump of it.

    `source` is the header's own text, read for its member groups.
    """
    walker = _Walker(header, source)
    found: list[Problem] = []
    last: dict[str, Any] = {}
    for node in dumps(text):
        resolve_locations(node, last)
        for problem in walker.walk(node):
            # A filter matches every name holding it, so two namespaces'
            # dumps can overlap.
            if problem not in found:
                found.append(problem)
    return found


def include_dirs(cpp_roots: Iterable[str]) -> list[str]:
    """Every package's include/ directory under the roots."""
    found = []
    for root in cpp_roots:
        found.extend(sorted(str(p) for p in Path(root).glob("*/include") if p.is_dir()))
    return found


# The compile flags a header's dependencies need, taken from Bazel's compile
# actions: an include path, a system include path or a definition. Each
# include path is relative to the action's directory, Bazel's execution root.
_INCLUDE_FLAGS = ("-I", "-isystem", "-iquote")


def dependency_flags(database: Iterable[Mapping[str, Any]]) -> list[str]:
    """The include paths and definitions Bazel's compile actions use, once each.

    A header may include the dependencies Bazel fetches, and headers Bazel
    generates for them, so a header parses
    only with the paths Bazel's own compile actions pass. A relative path is
    resolved against the action's directory, Bazel's execution root.
    """
    found: list[str] = []
    for entry in database:
        directory = Path(str(entry["directory"]))
        arguments = [str(a) for a in entry["arguments"]]
        at = 0
        while at < len(arguments):
            argument = arguments[at]
            flag = next((f for f in _INCLUDE_FLAGS if argument.startswith(f)), None)
            if flag is not None:
                value = argument[len(flag) :]
                if not value and at + 1 < len(arguments):
                    at += 1
                    value = arguments[at]
                path = value if Path(value).is_absolute() else str(directory / value)
                option = "-isystem" if flag == "-isystem" else "-I"
                if f"{option}{path}" not in found:
                    found.append(f"{option}{path}")
            elif argument.startswith("-D") and argument not in found:
                found.append(argument)
            at += 1
    return found


def _command(
    compiler: str, header: Path, includes: Sequence[str], extra: Sequence[str] = ()
) -> list[str]:
    # The header's own directory comes last: a wrapper and the library header it
    # wraps can share a name, and `#include <name>` means the library's.
    flags = [f"-I{d}" for d in includes] + [*extra, "-idirafter", str(header.parent)]
    if header.suffix == ".h":
        # A C header is read as C, where every declaration is its own.
        return [compiler, "-x", "c", "-std=c17", *flags, "-fsyntax-only"]
    return [compiler, "-x", "c++", "-std=c++20", *flags, "-fsyntax-only"]


def _run(command: list[str], header: Path) -> subprocess.CompletedProcess[str]:
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode != 0:
        raise RuntimeError(f"clang could not parse {header}:\n{result.stderr.strip()}")
    return result


# What `outer_namespaces` strips before it counts braces: comments, and
# string and character literals, whose braces are not the code's.
_NOT_CODE = re.compile(
    r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.DOTALL
)
_TOKENS = re.compile(r"\bnamespace\s+([A-Za-z_]\w*)|[{}]")


def outer_namespaces(text: str) -> list[str]:
    """The named namespaces a header opens at file scope, in order, once each.

    `namespace a::b` counts as `a`. A namespace nested in another is part of
    the outer one's dump, so it is not listed.
    """
    code = _NOT_CODE.sub(" ", text)
    names: list[str] = []
    depth = 0
    for match in _TOKENS.finditer(code):
        token = match.group(0)
        if token == "{":
            depth += 1
        elif token == "}":
            depth = max(depth - 1, 0)
        elif depth == 0 and match.group(1) not in names:
            names.append(match.group(1))
    return names


def dump(
    compiler: str, header: Path, includes: Sequence[str], extra: Sequence[str] = ()
) -> str:
    """clang's JSON dump of the declarations `header` makes.

    A C++ header is dumped once per namespace it opens at file scope, each
    run filtered to that namespace, so a header's standard library includes
    stay out of the dump: unfiltered, one `#include <string>` alone is over
    a hundred megabytes of JSON. A C header's names carry no namespace to
    pick out, and it includes little, so it is dumped whole.
    """
    command = _command(compiler, header, includes, extra)
    if header.suffix == ".h":
        command += ["-Xclang", "-ast-dump=json", str(header)]
        return _run(command, header).stdout
    namespaces = outer_namespaces(header.read_text(encoding="utf-8"))
    return "".join(
        _run(
            [
                *command,
                "-Xclang",
                f"-ast-dump-filter={namespace}",
                "-Xclang",
                "-ast-dump=json",
                str(header),
            ],
            header,
        ).stdout
        for namespace in namespaces
    )


def warnings(
    compiler: str, header: Path, includes: Sequence[str], extra: Sequence[str] = ()
) -> list[str]:
    """clang's -Wdocumentation warnings in `header` itself, one line each.

    A separate run from the dump's: dumping the AST reparses a template's
    comment for its pattern too, which warns about an `@tparam` there.
    """
    command = _command(compiler, header, includes, extra)
    command += ["-Wdocumentation", "-Wno-pragma-once-outside-header", str(header)]
    stderr = _run(command, header).stderr
    own = str(header) + ":"
    return [
        line
        for line in stderr.splitlines()
        if "[-Wdocumentation" in line and line.startswith(own)
    ]


# The findings the headers had when this check arrived, if any, one
# `path: message` line each, without a line number so an edit above one does
# not move it. The check fails on a finding not listed and on a listed one
# that is gone, so the list only shrinks.
BASELINE = Path(__file__).with_name("doc-comments-baseline.txt")


def finding_key(line: str) -> str:
    """A finding without its line and column numbers: `path: message`."""
    match = re.match(r"^(?P<path>[^:]+):\d+(?::\d+)?:\s*(?P<message>.*)$", line)
    if match is None:
        return line
    path = match.group("path")
    root = str(Path.cwd()) + "/"
    if path.startswith(root):
        path = path[len(root) :]
    return f"{path}: {match.group('message')}"


def read_baseline(path: Path = BASELINE) -> list[str]:
    """The accepted findings, one per line; `#` starts a comment line."""
    if not path.is_file():
        return []
    lines = path.read_text(encoding="utf-8").splitlines()
    return [line for line in lines if line.strip() and not line.startswith("#")]


def against_baseline(
    keys: Sequence[str], accepted: Sequence[str]
) -> tuple[list[str], list[str]]:
    """The findings the baseline does not accept, and the entries now gone.

    Both are counted, so a header that gains a second finding of the same
    kind fails even though the baseline lists one.
    """
    remaining = Counter(accepted)
    new: list[str] = []
    for key in keys:
        if remaining[key] > 0:
            remaining[key] -= 1
        else:
            new.append(key)
    gone = sorted(remaining.elements())
    return new, gone


def baseline_text(keys: Sequence[str]) -> str:
    """The baseline file for these findings, sorted, with its header."""
    header = (
        "# The C++ headers' doc-comment findings `make doc-check-cpp` accepts:\n"
        "# the headers predate the check. Remove a line when its comment is\n"
        "# fixed; never add one (docs/development/api-docs.md).\n"
    )
    return header + "".join(f"{key}\n" for key in sorted(keys))


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("headers", nargs="*", help="the headers (default: every one)")
    parser.add_argument(
        "--write-baseline",
        action="store_true",
        help=f"write every finding to {BASELINE.name} instead of failing",
    )
    args, flags = parser.parse_known_args(list(sys.argv[1:] if argv is None else argv))
    compiler = shutil.which("clang++") or shutil.which("clang")
    if compiler is None:
        print(
            "doc_comments: clang is not installed (containers/packages/ubuntu-cpp.txt)"
        )
        return 1
    cpp_roots = roots.read()
    paths = args.headers or headers(
        sources.files("cpp", sources.candidates(), sources.exclusions()), cpp_roots
    )
    includes = include_dirs(cpp_roots)
    with tempfile.TemporaryDirectory() as scratch:
        database = compile_commands.generate(
            Path(scratch) / "compile_commands.json", flags
        )
    extra = dependency_flags(database)
    lines: list[str] = []
    for path in paths:
        header = Path(path)
        text = header.read_text(encoding="utf-8")
        try:
            problems = check_dump(dump(compiler, header, includes, extra), header, text)
            lines.extend(str(problem) for problem in problems)
            lines.extend(warnings(compiler, header, includes, extra))
        except RuntimeError as error:
            # A header nothing includes can rot without a build noticing; one
            # that clang cannot parse on its own is a finding, not a crash.
            print(error, file=sys.stderr)
            lines.append(f"{path}:1: clang could not parse this header")
    keys = [finding_key(line) for line in lines]
    if args.write_baseline:
        BASELINE.write_text(baseline_text(keys), encoding="utf-8")
        print(f"doc_comments: wrote {len(keys)} finding(s) to {BASELINE}")
        return 0
    accepted = read_baseline()
    new, gone = against_baseline(keys, accepted)
    if args.headers:
        # Checking some headers only, an entry for another one is not gone.
        listed = {os.path.relpath(h) for h in args.headers}
        gone = [key for key in gone if key.split(": ")[0] in listed]
    new_set = set(new)
    for line, key in zip(lines, keys, strict=True):
        if key in new_set:
            print(line)
    for key in gone:
        print(f"{key} -- fixed: remove it from {BASELINE.name}")
    if new or gone:
        print(
            f"doc_comments: {len(new)} new finding(s), {len(gone)} stale baseline "
            f"entr{'y' if len(gone) == 1 else 'ies'} in {len(paths)} header(s); "
            "see .agents/skills/cpp-governance/SKILL.md"
        )
        return 1
    print(
        f"doc_comments: {len(paths)} header(s) documented, "
        f"{len(accepted)} baseline finding(s) accepted"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
