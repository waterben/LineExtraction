# Python governance rationale

Detailed reasoning and migration guidance for each governance rule.

## Security

### `eval()` / `exec()` -- hard ban

**Why:** Arbitrary code execution. Any user-controlled string passed to
`eval()` can execute arbitrary Python code, including importing `os` and
running shell commands.

```python
# BEFORE -- dangerous
value = eval(user_input)

# AFTER -- safe for literals only
import ast

value = ast.literal_eval(user_input)  # only parses Python literals

# AFTER -- structured dispatch
handlers = {"add": handle_add, "remove": handle_remove}
handlers[action](args)
```

### `pickle` on untrusted data -- hard ban

**Why:** `pickle.load()` can execute arbitrary code during deserialization.
Any pickle file from an untrusted source is a potential code execution
vector.

```python
# BEFORE -- unsafe
data = pickle.load(open("data.pkl", "rb"))

# AFTER -- safe serialization
import json

data = json.loads(path.read_text())
```

**Exception:** `pickle` is acceptable for internal caching where the data
source is fully trusted and the cache is not user-accessible.

### `os.system()` / `shell=True` -- hard ban

**Why:** Shell injection. If any part of the command includes user input,
an attacker can inject arbitrary shell commands.

```python
# BEFORE -- shell injection risk
os.system(f"ls {user_path}")

# AFTER -- safe, no shell interpretation
import subprocess

subprocess.run(["ls", user_path], check=True)
```

## Import rules

### Wildcard imports -- hard ban in libraries

**Why:** `from X import *` imports all public names, causing:

- Name collisions silently overwriting local symbols
- Unclear dependency on what `X` exports
- Broken when `X` adds new exports that collide

**Exception:** `__init__.py` files that intentionally re-export a public
API:

```python
# mypackage/__init__.py -- acceptable re-export
from mypackage.core import MyClass, helper_function  # noqa: F401
```

### `sys.path` manipulation -- hard ban, with no excuse

**Why:** nothing here needs it. `pyproject.toml` sets
`pythonpath` for pytest and a `mypy_path` naming `python` for mypy, so
every package under `python/` is importable by its own name in a test run, a
type-check run and an editor alike. A `sys.path` line therefore never fixes
a path problem -- it hides a dependency from the tooling, works only on the
machine whose layout it hard-codes, and silently shadows a real package when
the inserted directory happens to contain a module of the same name.

```python
# BEFORE -- a hard-coded path and a dependency nothing can see
import sys

sys.path.insert(0, "../../python")
import lineextraction

# AFTER -- pythonpath already covers it
import lineextraction
```

### Relative imports that leave their package -- hard ban

**Why:** each package under `python/` imports on its own, with no implicit
cross-imports. That is what makes the layout portable to a build system that
declares dependencies per target, and `tools/quality/lint_contract_test.sh`
fails on a relative import that climbs out of its package.

```python
# BEFORE -- a package reaching into a sibling by position
from ..lineextraction import greet

# AFTER -- by name, like any other dependency
from lineextraction import greet
```

## Code quality

### `print()` in library code -- soft ban

**Why:** `print()` goes to stdout with no way to control log level,
redirect to files, filter by category, or disable in production.

```python
# BEFORE
print(f"Processing {len(items)} items")

# AFTER
import logging

logger = logging.getLogger(__name__)
logger.info("Processing %d items", len(items))
```

**Allowed in:** CLI tools, scripts, examples, debugging.

### Mutable default arguments -- hard ban

**Why:** Default mutable objects are shared across all calls, causing
surprising state leakage:

```python
# BUG -- list shared across calls
def append_to(item, target=[]):
    target.append(item)
    return target


append_to(1)  # [1]
append_to(2)  # [1, 2] -- surprise!


# FIX -- None sentinel
def append_to(item, target=None):
    if target is None:
        target = []
    target.append(item)
    return target
```

### Bare `except:` -- hard ban

**Why:** Catches `KeyboardInterrupt`, `SystemExit`, and `GeneratorExit`,
making it impossible to Ctrl+C out of a program or exit cleanly.

```python
# WRONG
try:
    risky()
except:
    pass  # swallows everything including Ctrl+C

# CORRECT
try:
    risky()
except (ValueError, RuntimeError) as e:
    logger.error("Operation failed: %s", e)
```

## Package management

### Why uv-only (no manual pip/venv/conda)

Dependencies are declared in the root `pyproject.toml` -- runtime ones under
`dependencies`, tooling under `[dependency-groups]` -- and resolved into the
committed `uv.lock`, which is the only resolution input CI reads. There is no
second `requirements.in`.

1. Add the dependency with `uv add <pkg>`, or edit `pyproject.toml`
2. Commit the regenerated `uv.lock` in the same change
3. `make setup-py` (`uv sync --all-groups`) is how an environment is built

The principle is one locked, committed dependency set -- never a
hand-edited `requirements.txt`, never an ad hoc `pip install`, never a
`.venv/` someone installed into by hand.

This ensures:

- Reproducible environments across machines
- No "works on my machine" issues
- CI and developer environments are identical
- Dependency conflicts are caught at lock time, not runtime

## Parsing untrusted or recorded input

### Silent coercion and repair -- hard ban

**Why:** a repaired value is indistinguishable from a correct one. A parser
that defaults, pads or skips surfaces later as a result that is merely
*slightly* off, which is far harder to trace than an exception at the
offending row.

```python
# BEFORE -- the file's real contents are lost
for row in rows:
    fields = row.split("|")
    name = fields[3] if len(fields) > 3 else "unknown"

# AFTER -- the file's real contents are the error message
for row_number, row in enumerate(rows, start=1):
    fields = row.split("|")
    if len(fields) != EXPECTED_FIELDS:
        raise ValueError(
            f"row {row_number}: expected {EXPECTED_FIELDS} fields, "
            f"got {len(fields)}: {row!r}"
        )
```

The corollary: quirks are not defects. A trailing delimiter, a label with a
trailing space, a missing final newline -- the parser handles each one
deliberately and a golden test pins it. Never "clean" a recorded fixture to
make a parser simpler.
