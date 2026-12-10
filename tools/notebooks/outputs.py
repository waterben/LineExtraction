"""Keep what running a notebook leaves behind out of the repository.

A notebook is committed as its source alone: no cell outputs, no execution
counts, and none of the metadata that changes each time it runs, such as the
interpreter's version or a cell's timings. Outputs are large, binary when
they are images, can carry whatever data the notebook read, and turn every
run into a diff nobody reviews.

`strip(notebook)` returns the notebook without them and whether anything
changed. It works on the parsed JSON, so each rule is a plain unit test; the
command line finds the notebooks with Git -- tracked files and new ones Git
does not ignore, outside tools/quality/format-exclusions.txt -- and rewrites
them, or with --check only names the ones that need it:

    python3 -m tools.notebooks.outputs [--check]
"""

from __future__ import annotations

import argparse
import copy
import json
import subprocess
import sys
from pathlib import Path
from typing import Any

EXCLUSIONS = Path("tools/quality/format-exclusions.txt")
# A cell's metadata that records a run rather than the notebook.
RUN_CELL_METADATA = ("execution", "ExecuteTime", "collapsed", "scrolled")
# The notebook metadata kept: which kernel runs it, and its language by name.
KEPT_NOTEBOOK_METADATA = ("kernelspec", "language_info")

Notebook = dict[str, Any]


def strip(notebook: Notebook) -> tuple[Notebook, bool]:
    """The notebook without outputs, execution counts and run metadata, and
    whether that differs from what was given."""
    stripped = copy.deepcopy(notebook)
    for cell in stripped.get("cells", []):
        if cell.get("cell_type") == "code":
            cell["outputs"] = []
            cell["execution_count"] = None
        metadata = cell.get("metadata", {})
        for key in RUN_CELL_METADATA:
            metadata.pop(key, None)
    metadata = stripped.get("metadata", {})
    for key in list(metadata):
        if key not in KEPT_NOTEBOOK_METADATA:
            del metadata[key]
    language = metadata.get("language_info")
    if isinstance(language, dict) and "name" in language:
        metadata["language_info"] = {"name": language["name"]}
    return stripped, stripped != notebook


def dumps(notebook: Notebook) -> str:
    """The notebook as Jupyter writes it: one-space indents, keys in order,
    and a final newline."""
    return json.dumps(notebook, indent=1, ensure_ascii=False) + "\n"


def is_excluded(path: str, exclusions: list[str]) -> bool:
    return any(
        path == excluded.rstrip("/") or path.startswith(excluded.rstrip("/") + "/")
        for excluded in exclusions
    )


def notebooks() -> list[Path]:
    """The notebooks Git tracks or would, outside the excluded paths."""
    listed = subprocess.run(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"],
        capture_output=True,
        check=True,
    ).stdout.decode()
    lines = EXCLUSIONS.read_text(encoding="utf-8").splitlines()
    exclusions = [x.strip() for x in lines if x.strip() and not x.startswith("#")]
    return sorted(
        Path(path)
        for path in listed.split("\0")
        if path.endswith(".ipynb")
        and Path(path).is_file()
        and not is_excluded(path, exclusions)
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument(
        "--check", action="store_true", help="name what needs stripping; change nothing"
    )
    args = parser.parse_args(argv)
    dirty = []
    for path in notebooks():
        stripped, changed = strip(json.loads(path.read_text(encoding="utf-8")))
        if not changed:
            continue
        dirty.append(path)
        if not args.check:
            path.write_text(dumps(stripped), encoding="utf-8")
    for path in dirty:
        verb = "carries outputs or run metadata" if args.check else "stripped"
        print(f"{path}: {verb}", file=sys.stderr if args.check else sys.stdout)
    if args.check and dirty:
        print("run `make format` to strip them", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
