---
name: python-design
description: "Python design patterns and architecture guidance for this repository. Use when: Python API design, refactoring Python code, Python code smells, module organization."
paths: ["**/*.py"]
metadata:
  module: python
---

# Python design patterns & architecture

Design guidance for the Python packages under `python/` and `tools/`. The
banned-API and formatting rules live in `python-governance`; this skill is
about shape.

## When to use

- Reviewing or refactoring a Python API
- Architecture review of a Python module

## Python smell catalog

| Smell | Symptom | Fix |
|-------|---------|-----|
| **Mutable default argument** | `def f(x=[])` | Use a `None` sentinel: `def f(x=None)` |
| **God module** | 500+ line module with unrelated functions | Split into focused modules |
| **Missing type hints** | No annotations on public API | Add type hints |
| **Bare except** | `except:` catches everything | Catch specific exceptions |
| **String-typed API** | Passing behavior as strings | Use enums or callables |
| **Import side effects** | Module-level code that runs on import | Move to functions/classes |
| **Inline threshold or configuration constant** | A cutoff, limit or list of names written as a literal at its use site | One named module constant, cited by everything that needs it |

## Design principles

1. **Explicit is better than implicit** -- avoid magic; make behavior
   visible.
2. **Composition over inheritance** -- use mixins or delegation; avoid deep
   class hierarchies.
3. **Type hints on all public APIs** -- enables IDE support and static
   analysis.
4. **Sphinx-style docstrings on public APIs** -- see `python-governance`: a
   short summary line, then `:param:`, `:return:` and, where it applies,
   `:raises:` fields; the type hints `mypy --strict` requires carry the
   types, so no `:type:` or `:rtype:` field repeats them.
5. **No global mutable state** -- pass dependencies explicitly (see
   `python-governance`'s ban on the `global` keyword in library code).
6. **Keep adapters thin** -- an adapter over an external tool, service or
   file format returns what that dependency produced, in a typed structure;
   the repository's own logic lives outside it. That asymmetry is what lets
   one adapter be replaced by another without touching the logic.
