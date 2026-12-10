---
name: python-governance
description: "Python coding governance rules for this repository. Use when: writing Python code, reviewing Python code, checking banned APIs, enforcing Python standards, import rules, print vs logging, eval exec pickle, subprocess, sys.path, wildcard imports, parsing untrusted or recorded input, type hints, docstrings."
paths: ["**/*.py"]
metadata:
  module: python
---

# Python governance rules

Banned APIs, required patterns, and coding standards for Python code in
this repository, targeting Python 3.12, `.ruff.toml` and `pyproject.toml`.
See
[rationale and alternatives](../../../.agents/skills/python-governance/references/rationale.md) for the reasoning
behind each rule.

## When to use

- Writing new Python code
- Reviewing Python code for standards compliance
- Deciding which API to use for a given task

## Banned practices

### Security

| Banned | Context | Use instead | Severity |
|--------|---------|-------------|----------|
| `eval()` | Any | Parse/validate input, use `ast.literal_eval()` for literals | Hard ban |
| `exec()` | Any | Structured dispatch, plugin system | Hard ban |
| `pickle.load()` on untrusted data | Network/file input | `json`, `msgpack`, or protobuf | Hard ban |
| `os.system()` | Any | `subprocess.run(cmd, check=True)` with list args | Hard ban |
| `shell=True` in `subprocess` | Untrusted input | `subprocess.run(["cmd", "arg1"])` (list form) | Hard ban |

### Import rules

| Banned | Context | Use instead | Severity |
|--------|---------|-------------|----------|
| `from X import *` | Library code | Explicit imports: `from X import a, b, c` | Hard ban |
| `sys.path.append()` / `sys.path.insert()` | Any | Import by package name -- nothing else is needed | Hard ban |
| A relative import that climbs out of its own package (`from ..lineextraction import greet`) | Any | Import the other package by its own name: `from lineextraction import greet` | Hard ban |

`sys.path` manipulation has no excuse here: `pyproject.toml` sets
`pythonpath` for pytest and a `mypy_path` naming `python` for the type
checker, so every package under `python/` imports by its own name with no
editable install and no `conftest.py` path surgery. A `sys.path` line is
never a fix for a broken path; it is a hidden dependency the tooling cannot
see. The cross-package rule is the other half: each package imports on its
own, with no implicit cross-imports, and
`tools/quality/lint_contract_test.sh` fails on a relative import that leaves
its package, and on a module under `python/` that imports `tools/`: a library
never imports a command.

### Package management

| Banned | Context | Use instead | Severity |
|--------|---------|-------------|----------|
| `setup.py` | Any | The root `pyproject.toml`; a new package is added to `[tool.hatch.build.targets.wheel]` | Hard ban |
| `pip install` as a dependency source of truth | Any | `uv add <pkg>` (or edit `pyproject.toml`), then commit the regenerated `uv.lock` | Hard ban |
| `requirements.txt` / `requirements.in` | Any | `pyproject.toml` `dependencies` and `[dependency-groups]`, locked into the committed `uv.lock` | Hard ban |
| A manually managed `venv`/`conda`/`poetry` environment as the dependency source | Any | The `uv`-managed environment: `make setup-py` | Hard ban |

`uv sync` creates and owns `.venv/`, which is gitignored. It is not an
exception to the rule above: it is generated *from* the locked dependency
set, and nothing installs into it by hand.

### Code quality

| Banned | Context | Use instead | Severity |
|--------|---------|-------------|----------|
| `print()` | Library / module code | `logging` module | Soft ban |
| Bare `except:` | Any | `except SpecificException:` | Hard ban |
| `global` keyword | Library code | Pass state explicitly, use classes | Soft ban |
| Mutable default arguments `def f(x=[])` | Any | `def f(x=None): x = x or []` | Hard ban |
| `assert` in production code | Non-test code | Raise exceptions with descriptive messages | Soft ban |
| Silently coercing or repairing malformed input | Parsers, readers, adapters | Raise, naming the offending value -- see below | Hard ban |

## Required patterns

### Every Python file

```python
"""One-line module description."""
```

A short module docstring, not a multi-paragraph one.

### Parse strictly, fail with the offending value

Input from outside the program -- a file, a request, a command-line
argument, another tool's output -- is a contract, and a quirky one is still
a contract. So a parser never guesses. Do not strip a stray delimiter, pad a short row,
fall back to a default when a field is missing, coerce an unparsable number
to `0.0` or `NaN`, or `try: ... except ValueError: continue` over a row.
Raise, and put the offending value, the field and the row or position in the
message:

```python
# WRONG -- a repaired row is indistinguishable from a correct one
try:
    value = float(cell)
except ValueError:
    value = 0.0

# RIGHT -- the caller learns what the file actually contained
try:
    value = float(cell)
except ValueError as exc:
    raise ValueError(
        f"row {row_number}, column {column!r}: expected a number, got {cell!r}"
    ) from exc
```

A silent repair is indistinguishable from the data being correct: the
value it invents looks exactly like a real one, travels through every later
step unchallenged, and lands in output that claims it was read from the
input. This is also why a known defect in recorded input is asserted rather
than papered over: a test that encodes it is correct.

### Type hints on public APIs, Sphinx docstrings

`mypy` runs in `strict` mode over `python/` and `tools/`
(`make typecheck`), with `warn_unreachable` and the
`redundant-expr`, `truthy-bool` and
`ignore-without-code` error codes on, so a public API is annotated anyway --
and an untyped `dict` crossing a module boundary is the defect that setting
exists to catch. The `lsfm` package is not yet held to strict mode.

A public function, class or method carries a Sphinx-style docstring: a
summary line, then `:param:` for each parameter and `:return:` for the result,
and `:raises:` where it raises. The type hints carry the types, so no
`:type:` or `:rtype:` lines:

```python
def process_data(
    data: list[int],
    config: dict[str, object] | None = None,
) -> dict[str, object]:
    """Process input data with an optional configuration.

    :param data: The values to process.
    :param config: Overrides for the default settings, or None.
    :return: The processed result, keyed by field name.
    """
```

A private helper may keep a one-line docstring.

## Allowed with context

| Pattern | When acceptable | Notes |
|---------|----------------|-------|
| `print()` | Tools, scripts, CLI programs, examples | Not in library code |
| `from X import *` | `__init__.py` re-exports | Add `# noqa: F401` |
| `subprocess.run()` | External commands | Use list form, validate inputs |
| `# type: ignore` | Genuine type checker limitation | Needs a code (`ignore-without-code` is on) and an explanatory comment |
| `# noqa: EXXX` | Legitimate false positive | Document why |
| `lambda` | Sorting, filtering, callbacks | Prefer named functions for complex logic |
| `assert` | Test code | Plain `assert` is the idiom; `pytest` is the runner (`make test-py`) |

## Formatting rules

Enforced by `.ruff.toml` via `make format-check`; `make format` rewrites in
place.

| Rule | Value |
|------|-------|
| Line length | 88 chars |
| Indent | 4 spaces |
| Quote style | Double quotes `"` |
| Trailing whitespace | Forbidden |

Import sorting (`isort`-style, Ruff's `I` rule set) **is** enabled, along
with bugbear (`B`), comprehensions (`C4`) and pyupgrade (`UP`).
`make lint-py` enforces all of them.

The paths `tools/quality/format-exclusions.txt` names are excluded from the
linter and the formatter, because tests compare them byte-exactly. Editing
one by hand bypasses every exclusion at once; don't.

## References

- [Rationale and migration guidance for each rule](../../../.agents/skills/python-governance/references/rationale.md)
