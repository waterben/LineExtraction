"""Planning proposals stay off a ready pull request and off main.

A planning proposal, `docs/planning/<slug>.md`, is written by the
`write-proposal` skill and lives on the branch that will execute it, where
a person reviews and refines it. Before that branch's pull request is
ready for review it leaves the directory: into the planned work that
executes it, or to the gitignored `docs/untracked/`. So this check fails
on any file under `docs/planning/`. It runs in `make test`, which a
draft pull request does not run, so a draft can carry a proposal for
review. See docs/development/agent-tooling.md.

    uv run python -m tools.agents.planning_proposals [--root <repository>]

It prints each file as `<path>: <message>` and exits 1 on any.
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

PLANNING = Path("docs/planning")
MESSAGE = (
    "a planning proposal left in docs/planning/; move it into the planned "
    "work that executes it, or to the gitignored docs/untracked/"
)


def loose_proposals(root: Path) -> list[str]:
    """Every file under `root`'s docs/planning/, as a repository-relative
    POSIX path, sorted."""
    planning = root / PLANNING
    if not planning.is_dir():
        return []
    return sorted(
        path.relative_to(root).as_posix()
        for path in planning.rglob("*")
        if path.is_file()
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="planning_proposals",
        description="Fail while a planning proposal is left under docs/planning/.",
    )
    parser.add_argument("--root", type=Path, default=Path.cwd())
    args = parser.parse_args(argv)
    found = loose_proposals(args.root)
    for path in found:
        print(f"{path}: {MESSAGE}", file=sys.stderr)
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
