---
name: formatting
description: "Format source files in place with the repository's language formatters, yamllint and codespell, without altering logic, comments or structure -- and never inside the paths tools/quality/format-exclusions.txt names. Use when asked to format, fix code style, or apply formatting to source, .yml or .md files, or when the format or lint gate fails."
metadata:
  module: agents
---

# Formatting

Use this skill when asked to format, fix code style, or run the format and
lint gate, or when that gate fails.

## The exclusion list comes first

**Before formatting anything, read `tools/quality/format-exclusions.txt`.** It
is the single source of truth for the paths this repository never reformats,
lints or spell-checks: recorded fixtures, byte-exact golden output, generated
files. Every tool's own exclude list mirrors it -- the top-level `exclude` in
`.pre-commit-config.yaml`, the `--skip` list in the Makefile's `lint-spell`,
and each formatter's configuration -- and
`tools/quality/lint_contract_test.sh` fails when they disagree. Read the file
itself for the authoritative list; do not work from memory.

Never reformat a file under an excluded path, even when asked to clean it up.
That covers normalizing line endings, stripping trailing whitespace, adding a
final newline, rewriting a delimiter, and "fixing" a header by hand: a fixture
that looks untidy may be untidy on purpose, and a test comparing it
byte-exactly fails silently rather than loudly. The exclusions bind the
tools, and an agent editing the file directly bypasses every one of them.

## The canonical entry point

```bash
make format        # rewrite in place, every formatter
make format-check  # check only, changes nothing -- what the gate runs
make lint          # every linter: the language linters, shellcheck, yamllint, actionlint, codespell
```

`make check` runs `format-check` and `lint` alongside the types and the tests.
`pre-commit run --all-files` mirrors the same tools with the same exclusions
for commit time, but it is never the source of truth; if the two disagree,
trust the Makefile.

## Per-tool commands, for a single file

```bash
uv run yamllint -c .yamllint.yml path/to/file.yml
uv run codespell --ignore-words=.codespellignore path/to/file.md
```

### Python

```bash
uv run ruff format --force-exclude path/to/file.py
uv run ruff check --fix --force-exclude path/to/file.py
```

**`--force-exclude` is not optional.** Ruff applies its exclude lists to the
files it discovers, not to a path you hand it on the command line, so without
that flag `uv run ruff format tests/fixtures/thing.py` reformats an excluded
file without complaint. Every ruff invocation in the Makefile and in
`.pre-commit-config.yaml` carries it for exactly this reason.

Ruff formats and lints a notebook's code cells with the Python files. What a
run leaves in a notebook -- outputs, execution counts, timings, the
interpreter's version -- is stripped by `make format-notebooks`, part of
`make format`, and `make format-check` fails on a notebook that still
carries it. Never commit a notebook's outputs to show a result: put the
result in a test, or in a document.


### C++ and Bazel

```bash
clang-format -i native/lineextraction/src/greet.cpp
buildifier -mode=fix native/lineextraction/BUILD.bazel
```

`make format-cpp` and `make format-check-cpp` take their file lists from
`tools/cpp/sources.py`, which drops every path `format-exclusions.txt` names;
a file handed to `clang-format` or `buildifier` by hand gets no such check,
so look at the list first. The style is `.clang-format`'s, and its
`ColumnLimit` equals `.editorconfig`'s C++ line length --
`tools/quality/lint_contract_test.sh` holds the two equal. **Only the
clang-format `uv.lock` pins counts**, LLVM 18.1.3, which both targets run
through uv: another version, such as a newer distribution's or one an editor
bundles, formats the same file differently. To format one file by hand, run
`uv run clang-format -i <file>`, not the machine's own.

## Constraints

- Do not alter logic, comments, or any non-whitespace content.
- Do not reformat unrelated files -- only files the current task touched, and
  never a file under an excluded path regardless of the task.
- When the gate fails, fix only the reported files.

## Cross-references

- **A format or lint failure you cannot place:** see
  `.agents/skills/troubleshooting/SKILL.md`
- **Full validation command list:** see `AGENTS.md`'s "Validation" section
