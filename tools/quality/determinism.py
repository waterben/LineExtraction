"""Report what makes a check give a different answer from one run to the next.

A check should fail for a reason in what it checks. This module scans the
tracked files for the patterns that break that, and names each with its file
and line:

- a relative import in `python/<pkg>/` that climbs out of its package;
- a pipe into `grep -q` or `grep --quiet` in a tracked `*.sh`, whose writer can
  die of SIGPIPE when `grep` exits at its first match;
- a setting that makes a test runner retry a failed test, so that a check
  recorded as passed passed on its first attempt: Bazel's
  `--flaky_test_attempts` or `flaky = True`, pytest's `--reruns` or a retry
  plugin, a Vitest `retry` or a Playwright `retries`;
- a test configuration that lets a focused test (`test.only`, `it.only`) pass
  a run: a Playwright config without `forbidOnly: true`, and a Vitest config
  under `apps/` or `packages/` without `allowOnly: false`, so a run that
  skipped every other test cannot be recorded as a pass, locally or in CI.

Each scan is a pure function over a path relative to the root and the file's
text, so the rules are plain unit tests; `scan` runs them over a tree and the
command line prints the findings, one `path:line: message` each, and exits 1
if there are any:

    python3 -m tools.quality.determinism [--root DIR] [--scan NAME ...]

`--scan` names the scans to run (default: all of them), so each lint-contract
check runs its own. If the root has a `.git` and `git ls-files` fails, the
command exits 2 with Git's message rather than guessing at the file list.

It uses the standard library alone and runs with the system `python3` from the
repository root, so the lint contract can call it before any environment is
synced. The files are those Git tracks, or new ones it does not ignore; a root
without a `.git` is walked instead.
"""

from __future__ import annotations

import argparse
import ast
import re
import subprocess
import sys
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import NamedTuple

PYTHON_ROOT = "python"
# Directories a walk of a tree that is not a Git work tree never enters.
SKIPPED_DIRECTORIES = frozenset({".git", ".venv", "node_modules", "__pycache__"})
# The interpreter that parses the files: the system `python3`, not the project's.
PYTHON_VERSION = f"Python {sys.version_info.major}.{sys.version_info.minor}"


class Finding(NamedTuple):
    path: str
    line: int
    message: str


def relative_imports(path: str, text: str) -> list[Finding]:
    """The relative imports in `python/<pkg>/...` that climb out of `<pkg>`.

    A file `d` directories below `python/<pkg>/` may use at most `d + 1`
    leading dots: one dot is its own directory, and each further dot is the
    next one up, until `<pkg>` itself. One more dot leaves the package.
    """
    parts = Path(path).parts
    if len(parts) < 3 or parts[0] != PYTHON_ROOT or not path.endswith(".py"):
        return []
    allowed = len(parts) - 3 + 1
    try:
        tree = ast.parse(text)
    except SyntaxError as error:
        return [
            Finding(
                path,
                error.lineno or 1,
                f"cannot be parsed with {PYTHON_VERSION}: {error.msg}",
            )
        ]
    climbing = sorted(
        (
            node
            for node in ast.walk(tree)
            if isinstance(node, ast.ImportFrom) and node.level > allowed
        ),
        key=lambda node: node.lineno,
    )
    return [
        Finding(
            path,
            node.lineno,
            f"imports with {node.level} leading dots, but at most {allowed} stay "
            f"inside python/{parts[1]}/",
        )
        for node in climbing
    ]


# `<<WORD`, `<<-WORD`, `<<'WORD'`; not the here-string `<<<`.
HEREDOC = re.compile(r"""<<-?\s*(["']?)([A-Za-z_]\w*)\1""")
# A pipe (not `||`) whose next command is `grep`, with the rest of that command.
PIPE_INTO_GREP = re.compile(
    r"(?<!\|)\|(?!\|)&?\s*(?:command\s+)?grep(?=\s)(?P<rest>[^|;&<>)]*)"
)
# `grep` opening a line that continues a pipe left open by the line before.
LINE_STARTING_WITH_GREP = re.compile(
    r"^\s*(?:command\s+)?grep(?=\s)(?P<rest>[^|;&<>)]*)"
)
OPEN_PIPE = re.compile(r"(?<!\|)\|&?$")
# The short options that take an argument: the rest of a cluster is theirs.
GREP_OPTIONS_WITH_ARGUMENT = "efmABCd"


def is_quiet_grep(arguments: str) -> bool:
    """Whether `grep`'s arguments hold `-q`, in a cluster or alone, or
    `--quiet` or `--silent`, before a `--` or a pattern that starts with one."""
    tokens = arguments.split()
    skip_next = False
    for token in tokens:
        if skip_next:
            skip_next = False
        elif token == "--":
            return False
        elif token in ("--quiet", "--silent"):
            return True
        elif token.startswith("-") and not token.startswith("--"):
            for position, letter in enumerate(token[1:], start=1):
                if letter == "q":
                    return True
                if letter in GREP_OPTIONS_WITH_ARGUMENT:
                    skip_next = position == len(token) - 1
                    break
    return False


def unquoted_code(line: str) -> tuple[str, str | None]:
    """The code of one shell line, and the word a heredoc on it ends at.

    The code is the line without its comment and with each quoted string
    replaced by `""`, so a `#`, a `|` or a `<<` inside quotes is text, not
    shell. A `#` starts a comment only at the start of a word. A quote that
    is not closed on the line, and an escaped character, are kept as they are.
    """
    code: list[str] = []
    heredoc_end: str | None = None
    position = 0
    word_start = True
    while position < len(line):
        character = line[position]
        starts_word = word_start
        word_start = character.isspace()
        if character == "\\":
            code.append(line[position : position + 2])
            position += 2
        elif character in "'\"":
            closing = position + 1
            while closing < len(line) and line[closing] != character:
                closing += 2 if character == '"' and line[closing] == "\\" else 1
            if closing >= len(line):
                code.append(character)
                position += 1
            else:
                code.append('""')
                position = closing + 1
        elif character == "#" and starts_word:
            break
        elif line.startswith("<<", position) and not line.startswith("<<<", position):
            started = HEREDOC.match(line, position)
            if started and heredoc_end is None:
                heredoc_end = started.group(2)
            code.append("<<")
            position += 2
        else:
            code.append(character)
            position += 1
    return "".join(code), heredoc_end


def quiet_grep_pipes(path: str, text: str) -> list[Finding]:
    """The pipes into a quiet `grep` in a `*.sh` file.

    `grep -q` exits at its first match, so the command writing into the pipe
    can die of SIGPIPE, and under `set -o pipefail` the pipeline then fails
    although the match was found. The line reported is the one holding the
    `grep`, also when its pipe ends the line before.

    It reads line by line, without a shell parser: text in quotes, a comment
    and the body of a heredoc are skipped, and a pipe left open at the end of a
    line, with or without a backslash, continues onto the next. It does not
    follow a quote that spans lines, nor a `grep` reached through `xargs`,
    `exec` or a variable.
    """
    if not path.endswith(".sh"):
        return []
    findings: list[Finding] = []
    heredoc_end: str | None = None
    pipe_open = False
    for number, raw in enumerate(text.splitlines(), start=1):
        if heredoc_end is not None:
            if raw.strip() == heredoc_end:
                heredoc_end = None
            continue
        code, heredoc_end = unquoted_code(raw)
        code = code.rstrip()
        if code.endswith("\\"):
            code = code[:-1].rstrip()
        if not code:
            continue
        quiet = False
        for found in PIPE_INTO_GREP.finditer(code):
            quiet = quiet or is_quiet_grep(found.group("rest"))
        if pipe_open:
            leading = LINE_STARTING_WITH_GREP.match(code)
            quiet = quiet or (leading is not None and is_quiet_grep(leading["rest"]))
        pipe_open = OPEN_PIPE.search(code) is not None
        if quiet:
            findings.append(
                Finding(
                    path,
                    number,
                    "pipes into grep -q, which exits at its first match: the "
                    "writer can die of SIGPIPE and fail the pipeline under "
                    'pipefail; read a here-string (grep -q ... <<<"$text") or '
                    "a file instead",
                )
            )
    return findings


# Why a retry setting is reported: it hides a failure behind a second attempt.
RETRY_REASON = (
    "makes a test runner retry a failed test; a check recorded as passed must "
    "have passed on its first attempt, so fix or remove the flaky test instead"
)
# A Bazel option: `--flaky_test_attempts=N` or `--flaky_test_attempts N`; only
# a single attempt, `1`, is no retry (`default` retries a target marked flaky).
FLAKY_ATTEMPTS = re.compile(r"--flaky_test_attempts(?:[=\s]+(?P<value>[^\s#]+))?")
# Starlark: `flaky = True` (or `1`, which Bazel accepts for a boolean) on a
# target, wherever a rule or macro is called.
FLAKY_TARGET = re.compile(r"\bflaky\s*=\s*(?:True|1)\b")
# pytest-rerunfailures' `--reruns N` and pytest-retry's `--retries N`, as a
# command-line string or as the items of a list; `--reruns-delay` is no retry.
PYTEST_RETRY_OPTION = re.compile(
    r"""--(?:reruns|retries)(?![-\w])(?:[=\s"',]*(?P<count>\d+))?"""
)
# The ini key `reruns = N`, with N bare or quoted (`reruns = "2"` in TOML).
PYTEST_RERUNS_KEY = re.compile(r"""(?<![\w-])reruns\s*=\s*["']?[1-9]""")
# A line that runs pip: its `--retries` is pip's own network retry count.
PIP_COMMAND = re.compile(r"\bpip3?\b")
# A command line that runs pytest, as a tox `commands` entry or a variable.
PYTEST_COMMAND = re.compile(r"\b(?:pytest|py\.test|PYTEST_ADDOPTS)\b")
# A table or section header: TOML `[tool.pytest.ini_options]`, ini `[pytest]`.
SECTION_HEADER = re.compile(r"^\s*\[\[?\s*(?P<name>[\w.:\-]+)\s*\]\]?\s*$")
TOML_KEY = re.compile(r"^\s*(?P<key>[A-Za-z_][\w.\-]*)\s*=(?!=)\s*(?P<value>.*)$")
INI_KEY = re.compile(r"^(?P<key>[A-Za-z_][\w.\-]*)\s*[=:]\s*(?P<value>.*)$")
# The sections pytest reads its options from, and the keys that hold them.
PYTEST_SECTIONS = frozenset(
    {"tool.pytest.ini_options", "tool.pytest", "tool:pytest", "pytest"}
)
PYTEST_OPTION_KEYS = frozenset({"addopts"})
# Where a requirement can stand: a section whose name ends in one of these
# suffixes (TOML `project.optional-dependencies`, `tool.poetry.dependencies`;
# ini `options.extras_require`) holds nothing but requirements, and so do the
# keys below in any section.
DEPENDENCY_SECTION_SUFFIXES = ("dependencies", "extras_require")
DEPENDENCY_SECTIONS = frozenset({"dependency-groups"})
DEPENDENCY_KEYS = frozenset(
    {
        "dependencies",
        "dev-dependencies",
        "requires",
        "required_plugins",
        "install_requires",
        "setup_requires",
        "tests_require",
        "deps",
    }
)
# A retry plugin as a requirement or a dependency string: the name starts the
# string or line (`flaky` only then, as the word occurs in prose) and is
# followed by a version, an extra, a marker or the end of the requirement.
RETRY_PLUGIN = re.compile(
    r"""(?:^|["'])\s*(?:pytest[-_.]rerunfailures|pytest[-_.]retry|pytest[-_.]flaky"""
    r"""|flaky)\s*(?:[<>=!~;\[,"'\\]|$)""",
    re.IGNORECASE,
)
# Vitest's `retry` and Playwright's `retries`, as an object key; the value runs
# to the next comma or brace on the line.
JS_RETRY_KEY = re.compile(
    r"""(?<![\w.])["']?(?:retry|retries)["']?\s*:(?P<value>[^,}]*)"""
)
JS_BLOCK_COMMENT = re.compile(r"/\*.*?\*/")
JS_LINE_COMMENT = re.compile(r"(?:^|(?<=\s))//.*")
JS_NO_RETRY_VALUES = frozenset({"0", "false"})
PYTEST_FILES = frozenset(
    {
        "pyproject.toml",
        "pytest.ini",
        ".pytest.ini",
        "setup.cfg",
        "tox.ini",
        "conftest.py",
    }
)
DEPENDENCY_FILES = frozenset({"pyproject.toml", "setup.cfg", "tox.ini"})
# A Vitest, Vite or Playwright configuration, with any further name parts
# before the extension: `vitest.config.e2e.ts`, `playwright.config.ci.ts`.
JS_CONFIG = re.compile(
    r"(?:vitest\.config|vite\.config|vitest\.workspace|playwright\.config)"
    r"(?:\.[\w-]+)*\.(?:[cm]?[jt]s|json)"
)


def code_lines(text: str, comment: str = "#") -> list[tuple[int, str]]:
    """The numbered lines of `text` that hold code, each without its comment:
    from `comment` at the start of a word to the end of the line."""
    lines: list[tuple[int, str]] = []
    for number, raw in enumerate(text.splitlines(), start=1):
        position = 0
        while True:
            position = raw.find(comment, position)
            if position <= 0 or raw[position - 1].isspace():
                break
            position += len(comment)
        code = raw if position < 0 else raw[:position]
        if code.strip():
            lines.append((number, code))
    return lines


def javascript_code_lines(text: str) -> list[tuple[int, str]]:
    """The numbered lines of a JavaScript or TypeScript file without its
    `//` and `/* */` comments; a `//` counts only at the start of a word, so
    a URL in a string stays."""
    lines: list[tuple[int, str]] = []
    in_block = False
    for number, raw in enumerate(text.splitlines(), start=1):
        line = raw
        if in_block:
            end = line.find("*/")
            if end < 0:
                continue
            line = line[end + 2 :]
            in_block = False
        line = JS_BLOCK_COMMENT.sub("", line)
        start = line.find("/*")
        if start >= 0:
            line = line[:start]
            in_block = True
        line = JS_LINE_COMMENT.sub("", line)
        if line.strip():
            lines.append((number, line))
    return lines


def is_bazelrc(name: str) -> bool:
    return (
        name == ".bazelrc" or name.endswith(".bazelrc") or name.startswith(".bazelrc.")
    )


class ConfigLine(NamedTuple):
    """A code line of a TOML or ini file with the table it sits in (None before
    the first header), the key it belongs to (a multi-line value belongs to the
    key that opened it) and the part of the line after that key."""

    number: int
    code: str
    section: str | None
    key: str
    value: str


def config_lines(name: str, text: str) -> list[ConfigLine]:
    """The code lines of the TOML or ini file `name`, each with its position.

    A TOML key may be indented; an ini key starts in column 0, so an indented
    line is a continuation of the key above it (`flaky==3` below `deps =` is a
    requirement, not a key `flaky`)."""
    toml = name.endswith(".toml")
    lines: list[ConfigLine] = []
    section: str | None = None
    key = ""
    for number, code in code_lines(text):
        if not toml and code.lstrip().startswith(";"):
            continue
        header = SECTION_HEADER.match(code)
        if header:
            section, key = header["name"], ""
            continue
        value = code
        keyed = (TOML_KEY if toml else INI_KEY).match(code)
        if keyed:
            key = keyed["key"].rsplit(".", 1)[-1]
            if not toml:
                value = keyed["value"]
        lines.append(ConfigLine(number, code, section, key, value))
    return lines


def pytest_option_lines(name: str, text: str) -> list[tuple[int, str]]:
    """The lines on which pytest options can be given: all of a `conftest.py`
    and a `pytest.ini`; in a `pyproject.toml`, `setup.cfg` or `tox.ini`, the
    pytest tables and the lines of an `addopts` value, and in a `tox.ini` also
    a line that runs `pytest`. A line that runs pip is never one, as `--retries`
    is pip's option there."""
    if name not in PYTEST_FILES:
        return []
    if name in ("conftest.py", "pytest.ini", ".pytest.ini"):
        lines = code_lines(text)
    else:
        lines = [
            (line.number, line.code)
            for line in config_lines(name, text)
            if line.section in PYTEST_SECTIONS
            or line.key in PYTEST_OPTION_KEYS
            or (name == "tox.ini" and PYTEST_COMMAND.search(line.code))
        ]
    return [(number, code) for number, code in lines if not PIP_COMMAND.search(code)]


def dependency_lines(name: str, text: str) -> list[tuple[int, str]]:
    """The lines on which a dependency can be named: every line of a
    `*requirements*.txt` or `*requirements*.in`; in a `pyproject.toml`,
    `setup.cfg` or `tox.ini`, the lines of a dependency table or key
    (`DEPENDENCY_SECTION_SUFFIXES`, `DEPENDENCY_KEYS`), and a line before the
    first table header, where only a dotted key can stand."""
    if "requirements" in name and name.endswith((".txt", ".in")):
        return code_lines(text)
    if name not in DEPENDENCY_FILES:
        return []
    return [
        (line.number, line.value)
        for line in config_lines(name, text)
        if line.section is None
        or line.section in DEPENDENCY_SECTIONS
        or line.section.endswith(DEPENDENCY_SECTION_SUFFIXES)
        or line.key in DEPENDENCY_KEYS
    ]


def retry_settings(path: str, text: str) -> list[Finding]:
    """The settings that make a test runner retry a failed test.

    The files it reads, by name:

    - a `.bazelrc`, `*.bazelrc` or `.bazelrc.*`: `--flaky_test_attempts` with
      any value but `1`;
    - a `BUILD`, `BUILD.bazel` or `*.bzl`: `flaky = True` or `flaky = 1` and any
      mention of
      `flaky_test_attempts`;
    - `pyproject.toml`, `pytest.ini`, `.pytest.ini`, `setup.cfg`, `tox.ini` and
      `conftest.py`: `--reruns` or `--retries` with any count but `0`, where
      pytest is given options: anywhere in `conftest.py` and `pytest.ini`; in
      the others, in a pytest table (`[tool.pytest.ini_options]`,
      `[tool:pytest]`, `[pytest]`), in an `addopts` value, and, in `tox.ini`,
      on a line that runs `pytest` or sets `PYTEST_ADDOPTS`. A line that runs
      pip is skipped, as `--retries` is pip's own option there. Also
      `reruns = N` for an `N` above 0, bare or quoted, anywhere in those files;
    - `pyproject.toml`, `setup.cfg`, `tox.ini`, `*requirements*.txt` and
      `*requirements*.in`: a `pytest-rerunfailures`, `pytest-retry`,
      `pytest-flaky` or `flaky` requirement, read only where a requirement
      stands: every line of a requirements file; in the others, a dependency
      table (`[project.optional-dependencies]`, `[dependency-groups]`,
      `[tool.poetry.dependencies]`, `[options.extras_require]`) or a
      dependency key (`dependencies`, `dev-dependencies`, `requires`,
      `required_plugins`, `install_requires`, `setup_requires`,
      `tests_require`, `deps`). The name must start the requirement, so the
      word in a description or in `keywords` is no plugin. Any other `*.in`
      (a template such as `pyproject.toml.in`) and any lock file but
      `requirements_lock.txt` are not read: `requirements_lock.txt` is, as the
      Bazel Python targets' lock, where a plugin that a package brings in
      transitively is still a retry; `uv.lock` is not, as it lists every
      package as `name = "..."` in a `[[package]]` table, which is no
      requirement line this scan reads, so a plugin only another package
      depends on goes unreported there, while one the manifest names is
      reported at the manifest;
    - `vitest.config.*`, `vite.config.*`, `vitest.workspace.*` and
      `playwright.config.*`, with further name parts before the extension
      (`vitest.config.e2e.ts`): a `retry` or `retries` key with any value but
      `0` or `false`, so `retries: process.env.CI ? 2 : 0` is reported.

    It reads line by line and skips comments. Known limits: it does not
    follow a value through a name (`retries: RETRIES` is reported whatever the
    constant holds, `flaky = FLAKY` is not), and it does not read a `--retries`
    or `--retry` on a command line in a script or `package.json`,
    `test.describe.configure({ retries: 2 })` or `@pytest.mark.flaky` in a
    test file, nor a Bazel `--config` that another file defines. It prefers
    precision to recall where a line cannot say what it is: a `--reruns` or
    `--retries` in a `pyproject.toml`, `setup.cfg` or `tox.ini` outside a pytest
    table, an `addopts` value or a `tox.ini` line that runs pytest (a
    `Makefile`, a workflow, a TOML string that holds a whole other file) goes
    unreported; so does a plugin requirement under a key not listed above, a
    requirements file whose name lacks `requirements`, and a plugin loaded
    with `-p` or `pytest_plugins`. A key is found at the start of a line, so a
    line inside a multi-line TOML string that looks like `deps = ...` counts
    as a key.
    """
    name = Path(path).name
    findings: list[Finding] = []

    def report(number: int, what: str) -> None:
        findings.append(Finding(path, number, f"{what} {RETRY_REASON}"))

    if is_bazelrc(name):
        for number, code in code_lines(text):
            for found in FLAKY_ATTEMPTS.finditer(code):
                if found.group("value") != "1":
                    report(number, f"`{found.group(0).strip()}`")
    elif name in ("BUILD", "BUILD.bazel") or name.endswith(".bzl"):
        for number, code in code_lines(text):
            flaky = FLAKY_TARGET.search(code)
            if flaky:
                report(number, f"`{flaky.group(0)}`")
            elif "flaky_test_attempts" in code:
                report(number, "`flaky_test_attempts`")
    elif JS_CONFIG.fullmatch(name):
        for number, code in javascript_code_lines(text):
            for found in JS_RETRY_KEY.finditer(code):
                if found.group("value").strip() not in JS_NO_RETRY_VALUES:
                    report(number, f"`{found.group(0).strip()}`")
    elif name in PYTEST_FILES or name in DEPENDENCY_FILES or "requirements" in name:
        for number, code in pytest_option_lines(name, text):
            for found in PYTEST_RETRY_OPTION.finditer(code):
                count = found.group("count")
                if count is None or int(count) > 0:
                    report(number, f"`{found.group(0).strip()}`")
        for number, code in code_lines(text) if name in PYTEST_FILES else []:
            found_key = PYTEST_RERUNS_KEY.search(code)
            if found_key and (
                name == "conftest.py" or not code.lstrip().startswith(";")
            ):
                report(number, f"`{found_key.group(0)}`")
        for number, code in dependency_lines(name, text):
            if RETRY_PLUGIN.search(code):
                report(number, "a retry plugin dependency")
        findings.sort(key=lambda finding: finding.line)
    return findings


FOCUSED_REASON = "so a focused test (`.only`) would pass a run that skipped the others"
PLAYWRIGHT_CONFIG = re.compile(r"playwright\.config(?:\.[\w-]+)*\.[cm]?[jt]s")
VITEST_CONFIG = re.compile(r"vitest\.config(?:\.[\w-]+)*\.[cm]?[jt]s")
WEB_ROOTS = frozenset({"apps", "packages"})
FORBID_ONLY_KEY = re.compile(r"""(?<![\w.])["']?forbidOnly["']?\s*:(?P<value>[^,}]*)""")
ALLOW_ONLY_KEY = re.compile(r"""(?<![\w.])["']?allowOnly["']?\s*:(?P<value>[^,}]*)""")


def focused_test_settings(path: str, text: str) -> list[Finding]:
    """A web test configuration that lets a focused test pass a run.

    Two files are read, by name, with any further name parts before the
    extension (`playwright.config.ci.ts`):

    - `playwright.config.*`, anywhere: `forbidOnly` must be `true`, so
      `forbidOnly: !!process.env["CI"]` is reported;
    - `vitest.config.*` under `apps/` or `packages/`: `allowOnly` must be
      `false`.

    A wrong value is reported at its line; a config that never sets the
    option is reported at line 1. It skips comments, and does not follow a
    value through a name.
    """
    parts = Path(path).parts
    name = parts[-1] if parts else ""
    if PLAYWRIGHT_CONFIG.fullmatch(name):
        option, key, wanted = "forbidOnly", FORBID_ONLY_KEY, "true"
    elif VITEST_CONFIG.fullmatch(name) and parts[0] in WEB_ROOTS:
        option, key, wanted = "allowOnly", ALLOW_ONLY_KEY, "false"
    else:
        return []
    findings: list[Finding] = []
    accepted = False
    for number, code in javascript_code_lines(text):
        for found in key.finditer(code):
            if found.group("value").strip() == wanted:
                accepted = True
            else:
                findings.append(
                    Finding(
                        path,
                        number,
                        f"`{found.group(0).strip()}` must be `{option}: {wanted}`, "
                        f"{FOCUSED_REASON}",
                    )
                )
    if not accepted and not findings:
        findings.append(
            Finding(path, 1, f"does not set `{option}: {wanted}`, {FOCUSED_REASON}")
        )
    return findings


# Every scan by name, as `--scan` selects it; each runs over every file.
SCANS: dict[str, Callable[[str, str], list[Finding]]] = {
    "relative-imports": relative_imports,
    "quiet-grep-pipes": quiet_grep_pipes,
    "test-retries": retry_settings,
    "focused-tests": focused_test_settings,
}


class FileListError(Exception):
    """Git could not list the files of a tree that has a `.git`."""


def tracked_files(root: Path) -> list[str]:
    """The files under `root`, as paths relative to it: the ones Git tracks or
    would if the tree has a `.git`, else every file of a tree Git does not know.

    A `.git` whose listing fails raises `FileListError` instead of falling back
    to a walk, which would read the paths Git ignores.
    """
    if root.joinpath(".git").exists():
        listed = subprocess.run(
            [
                "git",
                "-C",
                str(root),
                "ls-files",
                "-z",
                "--cached",
                "--others",
                "--exclude-standard",
            ],
            capture_output=True,
            check=False,
        )
        if listed.returncode != 0:
            message = listed.stderr.decode(errors="replace").strip()
            raise FileListError(f"git ls-files failed in {root}: {message}")
        names = listed.stdout.decode().split("\0")
    else:
        names = [
            found.relative_to(root).as_posix()
            for found in root.rglob("*")
            if found.is_file()
            and not SKIPPED_DIRECTORIES & set(found.relative_to(root).parts)
        ]
    return sorted(name for name in names if name and root.joinpath(name).is_file())


def scan(root: Path, names: Sequence[str] | None = None) -> list[Finding]:
    """The findings of the named scans (all by default) over the tree under
    `root`."""
    scanners = [SCANS[name] for name in (SCANS if names is None else names)]
    findings: list[Finding] = []
    for name in tracked_files(root):
        text = root.joinpath(name).read_text(encoding="utf-8", errors="replace")
        for scanner in scanners:
            findings.extend(scanner(name, text))
    return findings


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument(
        "--root",
        type=Path,
        default=Path("."),
        help="the tree to scan (default: the current directory)",
    )
    parser.add_argument(
        "--scan",
        action="append",
        choices=sorted(SCANS),
        metavar="NAME",
        help=f"a scan to run, repeatable (default: all of {', '.join(sorted(SCANS))})",
    )
    arguments = parser.parse_args(argv)
    try:
        findings = scan(arguments.root, arguments.scan)
    except FileListError as error:
        print(error, file=sys.stderr)
        return 2
    for finding in findings:
        print(f"{finding.path}:{finding.line}: {finding.message}")
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
