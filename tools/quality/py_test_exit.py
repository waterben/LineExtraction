"""Check that every Bazel `py_test` passes pytest's exit status on.

A `py_test` runs its main file as a script. A main that calls
`pytest.main(...)` and drops the result exits 0 whatever the tests did, so
a failing suite passes. Every main file must hand the status to the
interpreter: `sys.exit(pytest.main(...))` or `raise SystemExit(pytest.main(...))`.

    python3 -m tools.quality.py_test_exit [--root DIR]

The check reads every tracked BUILD.bazel file, finds each `py_test` and its
main (`main = ...`, else its one `srcs` entry), prints one line per main that
drops the status, and exits 1 if there is any. It uses the standard library
alone.
"""

from __future__ import annotations

import argparse
import ast
import re
import subprocess
import sys
from pathlib import Path

_PY_TEST = re.compile(r"^py_test\(\n(?P<body>.*?)^\)", re.MULTILINE | re.DOTALL)
_MAIN = re.compile(r'^\s*main\s*=\s*"(?P<path>[^"]+)"', re.MULTILINE)
_SRCS = re.compile(r'^\s*srcs\s*=\s*\[\s*"(?P<path>[^"]+)"\s*,?\s*\]', re.MULTILINE)


def _is_pytest_main(node: ast.expr) -> bool:
    """Whether `node` is a call of `pytest.main(...)`."""
    return (
        isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "main"
        and isinstance(node.func.value, ast.Name)
        and node.func.value.id == "pytest"
    )


def passes_status_on(source: str) -> bool:
    """Whether the code, not a comment or a string, exits with pytest's status.

    It looks for `sys.exit(pytest.main(...))` or
    `raise SystemExit(pytest.main(...))` in the parsed module, so a commented-out
    or quoted wrapper does not count.
    """
    try:
        tree = ast.parse(source)
    except SyntaxError:
        return False
    for node in ast.walk(tree):
        call: ast.expr | None = None
        if isinstance(node, ast.Raise) and isinstance(node.exc, ast.Call):
            func = node.exc.func
            if isinstance(func, ast.Name) and func.id == "SystemExit":
                call = node.exc
        elif isinstance(node, ast.Call):
            func = node.func
            if (
                isinstance(func, ast.Attribute)
                and func.attr == "exit"
                and isinstance(func.value, ast.Name)
                and func.value.id == "sys"
            ):
                call = node
        if isinstance(call, ast.Call) and call.args and _is_pytest_main(call.args[0]):
            return True
    return False


def mains(build: Path) -> list[Path]:
    """The main file of each `py_test` in `build`, relative to the repository."""
    found: list[Path] = []
    for match in _PY_TEST.finditer(build.read_text(encoding="utf-8")):
        body = match.group("body")
        main = _MAIN.search(body) or _SRCS.search(body)
        if main:
            found.append(build.parent / main.group("path"))
    return found


def findings(root: Path, builds: list[str]) -> list[str]:
    """One message per `py_test` main that does not pass the status on."""
    problems: list[str] = []
    for name in builds:
        for main in mains(root / name):
            if not main.is_file():
                problems.append(
                    f"{main.relative_to(root)}: the py_test main is missing"
                )
            elif not passes_status_on(main.read_text(encoding="utf-8")):
                problems.append(
                    f"{main.relative_to(root)}: does not exit with pytest.main()'s "
                    "status; end it with sys.exit(pytest.main([...]))"
                )
    return problems


def tracked_builds(root: Path) -> list[str]:
    """The tracked BUILD.bazel files under `root`."""
    listed = subprocess.run(
        ["git", "ls-files", "--", "BUILD.bazel", "**/BUILD.bazel"],
        cwd=root,
        capture_output=True,
        text=True,
        check=True,
    )
    return listed.stdout.split()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path.cwd())
    args = parser.parse_args(argv)
    root = args.root.resolve()
    try:
        builds = tracked_builds(root)
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"py_test_exit: cannot list the BUILD files: {error}", file=sys.stderr)
        return 2
    problems = findings(root, builds)
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
