"""Run every notebook top to bottom, so one that no longer runs fails the
tests rather than its next reader.

Each notebook runs in a fresh kernel from the project's environment, in its
own directory, with a time limit per cell. Nothing is written back: the
committed notebook stays as `tools.notebooks.outputs` leaves it.

    python3 -m tools.notebooks.execute [--timeout SECONDS] [NOTEBOOK ...]

A notebook listed in tools/notebooks/not-run.txt, one path per line with the
reason after a `#`, is left out of the default run: one that needs a
download or an API it predates. Naming it on the command line runs it
anyway, which is how to check a fix before removing its line. A listed path
that no longer exists fails the run, so the list cannot outlive its entries.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import nbformat
from nbclient import NotebookClient
from nbclient.exceptions import CellExecutionError, CellTimeoutError

from tools.notebooks.outputs import notebooks

TIMEOUT = 120
NOT_RUN = Path("tools/notebooks/not-run.txt")


def not_run(path: Path = NOT_RUN) -> set[Path]:
    """The notebooks the default run leaves out; none without the file."""
    if not path.is_file():
        return set()
    listed = set()
    for line in path.read_text(encoding="utf-8").splitlines():
        entry = line.split("#", 1)[0].strip()
        if entry:
            listed.add(Path(entry))
    return listed


def run(path: Path, timeout: int = TIMEOUT) -> str | None:
    """Run the notebook at `path`; None when every cell ran, else why not."""
    # nbformat ships py.typed but leaves its functions unannotated.
    notebook = nbformat.read(path, as_version=4)  # type: ignore[no-untyped-call]
    client = NotebookClient(
        notebook,
        timeout=timeout,
        kernel_name="python3",
        resources={"metadata": {"path": str(path.parent.resolve())}},
    )
    try:
        client.execute()
    except (CellExecutionError, CellTimeoutError) as error:
        return str(error)
    return None


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("--timeout", type=int, default=TIMEOUT, help="per cell")
    parser.add_argument("paths", nargs="*", type=Path, help="default: every one")
    args = parser.parse_args(argv)
    listed = not_run()
    missing = sorted(str(path) for path in listed if not path.is_file())
    if missing:
        print(
            f"{NOT_RUN} lists missing notebooks: {', '.join(missing)}", file=sys.stderr
        )
        return 1
    paths = args.paths or [path for path in notebooks() if path not in listed]
    for path in sorted(listed):
        if path not in paths:
            print(f"{path}: not run, listed in {NOT_RUN}")
    failed = 0
    for path in paths:
        problem = run(path, args.timeout)
        print(f"{path}: {'ok' if problem is None else 'FAILED'}")
        if problem is not None:
            print(problem, file=sys.stderr)
            failed += 1
    if failed:
        print(f"{failed} of {len(paths)} notebook(s) did not run", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
