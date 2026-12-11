"""The C++ API reference, and the check that every public declaration has a
comment.

Doxygen writes the reference from the Doxyfile at the repository root, HTML
for people and XML for this check. Doxygen's own undocumented-member warning
is not enough: it says nothing about a member of a namespace that carries no
comment itself, so a header of free functions would pass undocumented. The
XML lists every declaration either way, and `undocumented(xml_dir)` reports
each public or protected one with neither a brief nor a detailed
description -- the namespace included, since without its comment Doxygen
leaves everything in it out of the HTML. It is pure over the XML, so each
rule is a plain unit test; the command line runs Doxygen first and fails on
either.

Doxygen reads the headers under the C++ roots: the Doxyfile names them as
`$(CPP_ROOTS)`, and the command line sets that from tools/cpp/roots.txt
beside the Doxyfile, so run Doxygen through it rather than on its own:

    python3 -m tools.cpp.api_docs [--doxyfile Doxyfile]

A repository whose headers predate the check lists the declarations it
accepts without a comment in tools/cpp/api-docs-baseline.txt, beside the
roots, one `<file>: <kind> <name>` per line and no line numbers, so an edit
above one does not move it. A declaration missing from the list fails, and
so does a listed one that now has its comment, so the list only shrinks.
`--write-baseline` rewrites it from the current headers.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

from tools.cpp import roots as cpp_roots

DOXYFILE = Path("Doxyfile")
BASELINE = Path("tools/cpp/api-docs-baseline.txt")
BASELINE_HEADER = """\
# The public C++ declarations accepted without a comment, because the headers
# predate `make docs-cpp`. Document one and remove its line; the check fails
# on a line whose declaration has its comment. Never add a line by hand:
# `uv run python -m tools.cpp.api_docs --write-baseline` rewrites the list.
"""
# The compounds whose members are API, and the ones that must be documented
# themselves. A header file needs no comment of its own; what it declares
# does.
MEMBER_HOLDERS = ("namespace", "file", "class", "struct", "union")
DOCUMENTED_COMPOUNDS = ("namespace", "class", "struct", "union")
# A friend declaration is documented where the function it names is.
SKIPPED_MEMBERS = ("friend",)
VISIBLE = ("public", "protected")
# Doxygen's kinds, in the words a C++ reader uses.
KIND_NAMES = {"define": "macro", "typedef": "type alias"}


@dataclass(frozen=True, order=True)
class Undocumented:
    file: str
    line: int
    kind: str
    name: str

    def __str__(self) -> str:
        return f"{self.file}:{self.line}: {self.kind} {self.name} has no comment"

    @property
    def key(self) -> str:
        """The baseline's line for it: no line number, which an edit moves."""
        return f"{self.file}: {self.kind} {self.name}"


def read_baseline(path: Path) -> set[str]:
    """The baseline's entries; an absent file accepts nothing."""
    if not path.is_file():
        return set()
    lines = path.read_text(encoding="utf-8").splitlines()
    return {line.strip() for line in lines if line.strip() and not line.startswith("#")}


def against_baseline(
    missing: list[Undocumented], baseline: set[str]
) -> tuple[list[Undocumented], list[str]]:
    """The undocumented declarations the baseline does not accept, and the
    baseline's entries that are no longer undocumented."""
    keys = {entry.key for entry in missing}
    new = [entry for entry in missing if entry.key not in baseline]
    return new, sorted(baseline - keys)


def baseline_text(missing: list[Undocumented]) -> str:
    return BASELINE_HEADER + "".join(
        f"{key}\n" for key in sorted({m.key for m in missing})
    )


def has_description(element: ET.Element) -> bool:
    for tag in ("briefdescription", "detaileddescription"):
        node = element.find(tag)
        if node is not None and "".join(node.itertext()).strip():
            return True
    return False


def location(element: ET.Element, root: Path) -> tuple[str, int] | None:
    """The declaration's file, relative to `root`, and line; None for one
    outside it, such as the standard library Doxygen knows built in."""
    node = element.find("location")
    if node is None or not node.get("file"):
        return None
    path = Path(node.get("file", ""))
    if path.is_absolute():
        try:
            path = path.relative_to(root)
        except ValueError:
            return None
    return path.as_posix(), int(node.get("line", "0"))


def undocumented(xml_dir: Path, root: Path) -> list[Undocumented]:
    """Every public or protected declaration under `root` that the XML in
    `xml_dir` shows without a comment."""
    found: dict[str, Undocumented] = {}
    for path in sorted(xml_dir.glob("*.xml")):
        if path.name in ("index.xml", "Doxyfile.xml"):
            continue
        for compound in ET.parse(path).getroot().iter("compounddef"):
            kind = compound.get("kind", "")
            if kind not in MEMBER_HOLDERS:
                continue
            name = compound.findtext("compoundname", "")
            where = location(compound, root)
            if (
                kind in DOCUMENTED_COMPOUNDS
                and "@" not in name
                and compound.get("prot", "public") in VISIBLE
                and where is not None
                and not has_description(compound)
            ):
                found[compound.get("id", name)] = Undocumented(*where, kind, name)
            for member in compound.iter("memberdef"):
                if member.get("prot") not in VISIBLE:
                    continue
                if member.get("kind") in SKIPPED_MEMBERS or has_description(member):
                    continue
                where = location(member, root)
                if where is None:
                    continue
                member_name = member.findtext("name", "")
                qualified = member_name if kind == "file" else f"{name}::{member_name}"
                member_kind = member.get("kind", "member")
                found[member.get("id", qualified)] = Undocumented(
                    *where, KIND_NAMES.get(member_kind, member_kind), qualified
                )
    return sorted(found.values())


def output_directory(doxyfile_text: str) -> Path:
    found = re.search(r"^OUTPUT_DIRECTORY\s*=\s*(\S+)", doxyfile_text, re.MULTILINE)
    if not found:
        raise ValueError("the Doxyfile names no OUTPUT_DIRECTORY")
    return Path(found.group(1))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--doxyfile", type=Path, default=DOXYFILE)
    parser.add_argument(
        "--write-baseline",
        action="store_true",
        help=f"rewrite {BASELINE} from the current headers instead of checking",
    )
    args = parser.parse_args(argv)

    doxygen = shutil.which("doxygen")
    if doxygen is None:
        print(
            "doxygen is not installed; it is in containers/packages/ubuntu-cpp.txt",
            file=sys.stderr,
        )
        return 1
    root = args.doxyfile.resolve().parent
    output = root / output_directory(args.doxyfile.read_text(encoding="utf-8"))
    # Doxygen creates only the last level, and leaves files of declarations
    # that no longer exist.
    shutil.rmtree(output, ignore_errors=True)
    output.mkdir(parents=True)

    try:
        roots = cpp_roots.read(root / cpp_roots.ROOTS)
    except (cpp_roots.RootsError, OSError) as error:
        print(f"api_docs: {error}", file=sys.stderr)
        return 2
    env = {**os.environ, "CPP_ROOTS": " ".join(roots)}
    status = subprocess.run([doxygen, args.doxyfile.name], cwd=root, env=env).returncode
    missing = undocumented(output / "xml", root)
    baseline_path = root / BASELINE
    if args.write_baseline:
        baseline_path.write_text(baseline_text(missing), encoding="utf-8")
        print(f"api_docs: {BASELINE} lists {len(missing)} declaration(s)")
        return 0 if status == 0 else 1
    missing, stale = against_baseline(missing, read_baseline(baseline_path))
    for entry in missing:
        print(entry, file=sys.stderr)
    for key in stale:
        print(
            f"{BASELINE}: '{key}' is documented now; remove its line", file=sys.stderr
        )
    problems = [f"{len(missing)} declaration(s) without a comment"] if missing else []
    if stale:
        problems.append(f"{len(stale)} stale baseline line(s)")
    if status != 0:
        problems.append("Doxygen warnings, above")
    if problems:
        print(f"the C++ API reference has {' and '.join(problems)}", file=sys.stderr)
        return 1
    print(f"the C++ API reference is in {output.relative_to(root) / 'html'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
