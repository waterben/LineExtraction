"""Report the tests that cannot fail, and hold them to a baseline that only shrinks.

A test with no assertion passes whatever the code does, is counted in the
suite and is read as coverage. This module finds three kinds of them in the
tracked test files:

- pytest: a `test_*` function in a `test_*.py` or `*_test.py` file that holds
  no assertion, `raise`, `pytest.raises`, `warns`, `fail`, `skip`, `xfail` or
  `approx`, no assertion-style call (`assert*`, `check*`, `verify*`,
  `expect*`, `require*`) and no call to a function of its own module that
  asserts, or whose only assertions are constants or existence checks
  (`assert True`, `is not None`, `hasattr`, `callable`); a check that a file
  exists is not one, because a test of what a command leaves on disk or
  keeps there asserts exactly that;
- GoogleTest: a `TEST`, `TEST_F`, `TEST_P` or `TYPED_TEST` body in a
  `*_test.cc`, `*_test.cpp` or `*_test.cxx` file with no `EXPECT_*`,
  `ASSERT_*`, `FAIL`, `ADD_FAILURE`, `GTEST_FAIL` or `static_assert` (which
  fails the build) and no call to a helper named like an assertion, template
  arguments or not, or with only constant-true and `!= nullptr` assertions;
- shell: a `*_test.sh` script with no way to fail: no `set -e` (`-e`,
  `-o errexit`), no `exit` with a nonzero or variable status, no `ERR` trap,
  and a last command that is an inert `exit 0`, `true`, `echo` or `printf`
  (a script exits with its last command's status, so any other can fail).

The scan reads one file at a time, so a call to a function defined elsewhere
counts only by its name: a missed hollow test costs less than a wrong report.

`tools/quality/hollow_tests_baseline.txt` lists the hollow tests that exist,
one `<path>::<test>` per line (a shell script is its own path, a method is
`Class.method`, a GoogleTest is `Suite.Name`); blank lines and `#` lines are
ignored. A hollow test the baseline does not list fails the check, and so
does an entry that is no longer hollow, so the file only shrinks as tests are
fixed and every addition is an edit a reviewer sees:

    python3 -m tools.quality.hollow_tests [--root DIR] [--baseline FILE]

The command prints one line per finding and exits 1 if there are any, or 2
when Git cannot list the files. It uses the standard library alone.
"""

from __future__ import annotations

import argparse
import ast
import re
import sys
from pathlib import Path

from tools.quality.determinism import FileListError, tracked_files

BASELINE = "tools/quality/hollow_tests_baseline.txt"
# What names a call as an assertion, whatever module it comes from.
HELPER_PREFIXES = ("assert", "check", "verify", "expect", "require")
# Calls that make a pytest test able to fail or to stop on purpose.
PYTEST_EVIDENCE = frozenset(
    {
        "fail",
        "raises",
        "warns",
        "skip",
        "xfail",
        "importorskip",
        "approx",
        "deprecated_call",
    }
)
EXISTENCE_CALLS = frozenset({"hasattr", "callable"})
CPP_FAILURES = re.compile(r"^(FAIL|ADD_FAILURE\w*|GTEST_\w*FAIL\w*)$")
CPP_TEST = re.compile(
    r"\b(TEST|TEST_F|TEST_P|TYPED_TEST)\s*\(\s*(\w+)\s*,\s*(\w+)\s*\)\s*\{"
)
CALL = re.compile(r"\b([A-Za-z_]\w*)\s*\(")
# A call that names its template arguments, `expect_refused<Error>(...)`.
TEMPLATE_CALL = re.compile(r"\b([A-Za-z_]\w*)\s*<[^;{}()]*>\s*\(")
SHELL_SET = re.compile(r"(?:^|[;&|(]\s*)set\s+([^;&|)]*)")
SHELL_EXIT = re.compile(r"(?:^|[;&|(]|\s)exit(?:\s+(?!0\b)\S|\s*(?:$|[;&|)]))")
# A last command that cannot fail the script, so a script ending in one
# has no way to fail unless something earlier does.
SHELL_INERT_LAST = re.compile(r"^\s*(?:exit\s+0|true|:|echo\b.*|printf\b.*)\s*$")
SHELL_OR_EXIT = re.compile(r"\|\|\s*exit\b")
SHELL_ERR_TRAP = re.compile(r"\btrap\b.*\bERR\b")


def _call_name(call: ast.Call) -> str:
    function = call.func
    if isinstance(function, ast.Attribute):
        return function.attr
    if isinstance(function, ast.Name):
        return function.id
    return ""


def _trivial(test: ast.expr) -> bool:
    """Whether an assertion's condition only states that something exists."""
    if isinstance(test, ast.Constant):
        return True
    if isinstance(test, ast.BoolOp):
        return all(_trivial(value) for value in test.values)
    if isinstance(test, ast.Compare):
        return all(isinstance(op, ast.IsNot) for op in test.ops) and all(
            isinstance(c, ast.Constant) and c.value is None for c in test.comparators
        )
    if isinstance(test, ast.Call):
        return _call_name(test) in EXISTENCE_CALLS
    return False


def _python_facts(function: ast.AST) -> tuple[bool, set[str]]:
    """Whether a function can fail on its own, and the names it calls."""
    strong = False
    calls: set[str] = set()
    for node in ast.walk(function):
        if isinstance(node, ast.Raise):
            strong = True
        elif isinstance(node, ast.Assert):
            strong = strong or not _trivial(node.test)
        elif isinstance(node, ast.Call):
            name = _call_name(node)
            if any(
                key.arg == "check"
                and isinstance(key.value, ast.Constant)
                and key.value.value is True
                for key in node.keywords
            ):
                strong = True
            if name in PYTEST_EVIDENCE or name.lower().startswith(HELPER_PREFIXES):
                strong = True
            elif name:
                calls.add(name)
    return strong, calls


def _is_fixture(function: ast.FunctionDef | ast.AsyncFunctionDef) -> bool:
    for decorator in function.decorator_list:
        target = decorator.func if isinstance(decorator, ast.Call) else decorator
        if _name_of(target) == "fixture":
            return True
    return False


def _name_of(node: ast.expr) -> str:
    if isinstance(node, ast.Attribute):
        return node.attr
    return node.id if isinstance(node, ast.Name) else ""


def _imported_helpers(tree: ast.Module) -> set[str]:
    """Names a module imports from outside the standard library: calls to them
    are taken as delegation, since this scan reads one file at a time."""
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            if node.module.split(".")[0] not in sys.stdlib_module_names | {"pytest"}:
                names.update(alias.asname or alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level > 0:
            names.update(alias.asname or alias.name for alias in node.names)
    return names


def _python_tests(body: list[ast.stmt], prefix: str = "") -> list[tuple[str, ast.AST]]:
    found: list[tuple[str, ast.AST]] = []
    for node in body:
        if isinstance(node, ast.FunctionDef | ast.AsyncFunctionDef):
            if node.name.startswith("test_") and not _is_fixture(node):
                found.append((prefix + node.name, node))
        elif isinstance(node, ast.ClassDef):
            found.extend(_python_tests(node.body, f"{prefix}{node.name}."))
    return found


def python_hollow(text: str) -> list[str]:
    """The names of the pytest tests in `text` that cannot fail.

    A source that does not parse has none: the linters report it.
    """
    try:
        tree = ast.parse(text)
    except (SyntaxError, RecursionError):
        return []
    imported = _imported_helpers(tree)
    facts: dict[str, tuple[bool, set[str]]] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef | ast.AsyncFunctionDef):
            strong, calls = _python_facts(node)
            known = facts.get(node.name, (False, set()))
            facts[node.name] = (known[0] or strong, known[1] | calls)
    asserting = {name for name, (strong, _) in facts.items() if strong}
    grown = True
    while grown:
        grown = False
        for name, (_, calls) in facts.items():
            if name not in asserting and calls & asserting:
                asserting.add(name)
                grown = True
    hollow = []
    for name, function in _python_tests(tree.body):
        strong, calls = _python_facts(function)
        if not strong and not calls & (asserting | imported):
            hollow.append(name)
    return hollow


def _digit_separator(text: str, i: int) -> bool:
    """Whether the `'` at `i` sits inside a number, as in `1'000`, and so is
    not the start of a character literal such as `L'{'`."""
    j = i - 1
    while j >= 0 and (text[j].isalnum() or text[j] in "_'"):
        j -= 1
    token = text[j + 1 : i]
    return bool(token) and token[0].isdigit()


def _blank(text: str) -> str:
    """`text` with each comment and string or character literal emptied.

    Delimiters and newlines stay, so offsets and braces still line up.
    """
    out: list[str] = []
    i, size = 0, len(text)

    def hide(chunk: str) -> str:
        return re.sub(r"[^\n]", " ", chunk)

    while i < size:
        two = text[i : i + 2]
        if two == "//":
            end = text.find("\n", i)
            end = size if end == -1 else end
            out.append(hide(text[i:end]))
            i = end
        elif two == "/*":
            end = text.find("*/", i + 2)
            end = size if end == -1 else end + 2
            out.append(hide(text[i:end]))
            i = end
        elif (
            text[i] == "R"
            and text[i + 1 : i + 2] == '"'
            and (raw := re.match(r'R"([^(\s]*)\(', text[i:]))
        ):
            closing = f'){raw.group(1)}"'
            end = text.find(closing, i + raw.end())
            end = size if end == -1 else end + len(closing)
            out.append('R"' + hide(text[i + 2 : end - 1]) + '"')
            i = end
        elif text[i] == '"' or (text[i] == "'" and not _digit_separator(text, i)):
            quote, j = text[i], i + 1
            while j < size and text[j] != quote and text[j] != "\n":
                j += 2 if text[j] == "\\" else 1
            j = min(j, size - 1)
            out.append(quote + hide(text[i + 1 : j]) + quote)
            i = j + 1
        else:
            out.append(text[i])
            i += 1
    return "".join(out)


def _balanced(text: str, start: int, opening: str, closing: str) -> int:
    """The index after the bracket that closes the one at `start - 1`."""
    depth = 1
    i = start
    while i < len(text) and depth:
        depth += (text[i] == opening) - (text[i] == closing)
        i += 1
    return i


def _cpp_trivial(name: str, arguments: str) -> bool:
    given = arguments.strip()
    if name.endswith("_TRUE"):
        return given == "true" or bool(re.fullmatch(r"\w+\s*!=\s*nullptr", given))
    if name.endswith("_FALSE"):
        return given == "false"
    if name.endswith("_NE"):
        parts = [part.strip() for part in given.split(",")]
        return "nullptr" in parts
    return False


def _cpp_can_fail(body: str) -> bool:
    for found in CALL.finditer(body):
        name = found.group(1)
        if re.match(r"(EXPECT|ASSERT)_\w+$", name):
            end = _balanced(body, found.end(), "(", ")")
            if not _cpp_trivial(name, body[found.end() : end - 1]):
                return True
        elif (
            name == "static_assert"
            or CPP_FAILURES.match(name)
            or name.lower().startswith(HELPER_PREFIXES)
        ):
            return True
    return any(
        found.group(1).lower().startswith(HELPER_PREFIXES)
        for found in TEMPLATE_CALL.finditer(body)
    )


def cpp_hollow(text: str) -> list[str]:
    """The `Suite.Name` of each GoogleTest test in `text` that cannot fail."""
    blank = _blank(text)
    hollow = []
    for found in CPP_TEST.finditer(blank):
        body = blank[found.end() : _balanced(blank, found.end(), "{", "}") - 1]
        if not _cpp_can_fail(body):
            hollow.append(f"{found.group(2)}.{found.group(3)}")
    return hollow


def _sets_errexit(line: str) -> bool:
    for found in SHELL_SET.finditer(line):
        words = found.group(1).split()
        for index, word in enumerate(words):
            if re.fullmatch(r"-[A-Za-z]*e[A-Za-z]*", word) or (
                word == "-o" and words[index + 1 : index + 2] == ["errexit"]
            ):
                return True
    return False


def shell_hollow(text: str) -> bool:
    """Whether a shell script has no way to exit nonzero.

    A script exits with its last command's status, so one whose last command is
    anything but an inert `exit 0`, `true`, `echo` or `printf` can fail.
    """
    code = [
        line
        for line in text.splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    shebang = text.splitlines()[0] if text.startswith("#!") else ""
    if re.search(r"\s-\w*e\w*(\s|$)", shebang):
        return False
    if any(
        _sets_errexit(line)
        or SHELL_EXIT.search(line)
        or SHELL_OR_EXIT.search(line)
        or SHELL_ERR_TRAP.search(line)
        for line in code
    ):
        return False
    return not code or bool(SHELL_INERT_LAST.match(code[-1]))


def hollow_tests(path: str, text: str) -> list[str]:
    """The `<path>::<test>` keys of the hollow tests in one file."""
    name = path.rsplit("/", 1)[-1]
    if name.endswith(".py") and (name.startswith("test_") or name.endswith("_test.py")):
        return [f"{path}::{test}" for test in python_hollow(text)]
    if name.endswith(("_test.cc", "_test.cpp", "_test.cxx")):
        return [f"{path}::{test}" for test in cpp_hollow(text)]
    if name.endswith("_test.sh"):
        return [path] if shell_hollow(text) else []
    return []


def read_baseline(text: str) -> list[str]:
    return [
        line.strip()
        for line in text.splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]


def compare(root: Path, baseline: list[str]) -> tuple[list[str], list[str]]:
    """The hollow tests the baseline lacks, and its entries that are no longer hollow."""
    found: list[str] = []
    for path in tracked_files(root):
        found.extend(
            hollow_tests(
                path, (root / path).read_text(encoding="utf-8", errors="replace")
            )
        )
    listed = set(baseline)
    return (
        [key for key in found if key not in listed],
        [entry for entry in baseline if entry not in set(found)],
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--baseline", default=BASELINE, help="relative to the root")
    arguments = parser.parse_args(argv)
    root: Path = arguments.root
    listing = root / arguments.baseline
    baseline = (
        read_baseline(listing.read_text(encoding="utf-8", errors="replace"))
        if listing.is_file()
        else []
    )
    try:
        new, stale = compare(root, baseline)
    except FileListError as error:
        print(error, file=sys.stderr)
        return 2
    for key in new:
        print(f"{key}: hollow test, it cannot fail; give it an assertion")
    for entry in stale:
        print(
            f"{entry}: stale baseline entry, the test is no longer hollow or gone; remove it"
        )
    return 1 if new or stale else 0


if __name__ == "__main__":
    sys.exit(main())
