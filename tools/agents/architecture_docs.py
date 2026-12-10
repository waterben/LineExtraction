"""A component's ARCHITECTURE.md contract.

`ARCHITECTURE.md`, beside a component's short README, is its map for agents:
where things are and what must stay true. `check_architecture` holds it to a
first-level title as its first non-blank line, then the sections in `ARCHITECTURE_SECTIONS`, in that
order. A section that does not apply says `None.`; other second-level
sections may sit between them. Headings inside a fenced block are not
sections. See docs/development/agent-tooling.md.

    uv run python -m tools.agents.architecture_docs [--root <repository>]

It checks every tracked `ARCHITECTURE.md`, and a new one Git does not
ignore before it is staged; a tracked one deleted from the working tree is
skipped. It prints each finding as `<file>:<line>: <message>`, and exits 1
on any, 2 when Git cannot list the files.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

from tools.agents.adr_index import Finding, check_sections

ARCHITECTURE = "ARCHITECTURE.md"
ARCHITECTURE_SECTIONS = (
    "Purpose",
    "Structure",
    "Data flow",
    "Public surface",
    "Invariants",
    "Extension points",
    "Dependencies",
    "Related specs and ADRs",
)

_TITLE_RE = re.compile(r"^# \S")


def check_architecture(text: str, file: str) -> list[Finding]:
    """The title and the fixed sections of one ARCHITECTURE.md."""
    findings: list[Finding] = []
    first = next((line for line in text.splitlines() if line.strip()), "")
    if not _TITLE_RE.match(first):
        findings.append(Finding(file, 1, "has no first-level title"))
    findings.extend(check_sections(text, file, ARCHITECTURE_SECTIONS))
    return findings


def tracked_architecture_docs(root: Path) -> list[str]:
    """Every ARCHITECTURE.md under `root` that is tracked or new and not
    ignored, present in the working tree, as a relative path, sorted.
    Raises RuntimeError with Git's own message when Git fails."""
    command = ["git", "-C", str(root), "ls-files", "-z", "--cached", "--others"]
    command += ["--exclude-standard", "--", f"*{ARCHITECTURE}"]
    try:
        done = subprocess.run(command, capture_output=True, text=True, check=False)
    except OSError as error:
        raise RuntimeError(f"git ls-files: {error}") from error
    if done.returncode != 0:
        detail = done.stderr.strip() or f"exit status {done.returncode}"
        raise RuntimeError(f"git ls-files: {detail}")
    return sorted(
        {
            path
            for path in done.stdout.split("\0")
            if path and Path(path).name == ARCHITECTURE and (root / path).is_file()
        }
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="architecture_docs",
        description="Check every ARCHITECTURE.md for its title and sections.",
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="the repository whose ARCHITECTURE.md files are checked",
    )
    args = parser.parse_args(argv)
    try:
        paths = tracked_architecture_docs(args.root)
    except RuntimeError as error:
        print(f"architecture_docs: {error}", file=sys.stderr)
        return 2
    findings: list[Finding] = []
    for path in paths:
        text = (args.root / path).read_text(encoding="utf-8")
        findings.extend(check_architecture(text, path))
    for finding in findings:
        print(finding, file=sys.stderr)
    if findings:
        return 1
    print(f"ARCHITECTURE.md contract passed ({len(paths)} file(s)).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
