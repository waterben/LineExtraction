---
name: building
description: "Explain what building means in this repository: which stacks have a build step behind make build, which have none, and the commands that stand in for one. Use when asked to build or compile something here, to diagnose a build failure, or before reaching for a build command that does not exist."
metadata:
  module: agents
---

# Building

**`make build` builds every deliverable the repository's stacks produce, and
nothing else.** A stack with no build step adds nothing to it, so with none of
those selected it does nothing at all. Do not invent another build command:
the `make` targets are the only command surface, and what "build it" means
depends on what is being asked:

| Asked for | Run |
| --- | --- |
| whether the code still holds together | `make lint`, then `make typecheck` |
| every deliverable, built | `make build` |
| everything checked, as CI does | `make check` |
| a clean slate | `make clean` -- removes the local tool caches and build output |
| the environment itself, from its lockfiles | `make setup` |

`make check` is the gate: it runs `lint`, `format-check`, `typecheck`, `test`
and `build`, and a change is not built until it passes. CI's `gate` job runs
the same targets.

## Python

**There is no build step for Python here.** `python/` holds plain packages
that pytest discovers at their source paths (`pythonpath` in
`pyproject.toml`), so nothing is compiled, generated or staged before a test
runs, and there is no editable install to refresh. "Does the Python build"
means `make lint-py`, `make typecheck-py` and `make test-py`, in that order.

A dependency change is the one Python step that resembles a build: edit
`pyproject.toml`, re-resolve `uv.lock`, and `make setup-py` syncs the
environment from the lock. See
`.agents/skills/troubleshooting/SKILL.md` when the two disagree.


## C++

`make build-cpp`, part of `make build`, is `bazel build //...`: every
library, program, test and benchmark, so a benchmark that no longer
compiles fails the build although nothing runs it. One target builds
or runs on its own, with no `make` target in between:

```bash
bazel build //native/lineextraction:greet
bazel run //native/lineextraction:greet -- Ada
```

The compiler is the host's, found by rules_cc's auto-configured toolchain:
GCC 13 by default, clang 18 with `BAZEL_FLAGS=--config=clang`, both from
`containers/packages/ubuntu-cpp.txt`. `-Wall -Wextra -Wpedantic` are on for
every `project_cc_*` target in every build, and CI's `--config=ci` adds
`--config=werror`;
`make build-cpp BAZEL_FLAGS=--config=werror` shows locally what CI will
refuse. `--config=debug` builds unoptimized with full symbols, which is what
the VS Code configuration "C++: debug a Bazel target (gdb)" starts from.

A package's targets come from the macros in `tools/bazel/cc.bzl`; see
`.agents/skills/bazel-patterns/SKILL.md`. A dependency change is a
`bazel_dep` in `MODULE.bazel` and a refreshed lock,
`bazel mod deps --lockfile_mode=update`; CI runs with
`--lockfile_mode=error` and refuses a `MODULE.bazel.lock` that disagrees.
`make clean` runs `bazel clean` and removes `compile_commands.json`.

`make docs-cpp`, also part of `make build`, writes the API reference to
`build/doxygen/html` from the headers' `///` comments, and fails on a
malformed comment or on a namespace or public declaration without one. It
names the file and line of each; the fix is the comment, written as
`cpp-governance` says.

## Easy to get wrong

- `make help` lists the targets carrying a `##` comment. If a target you
  expect is missing from it, read the Makefile rather than concluding it
  does not exist.
- Parts of the layout may not exist yet, so inspect the tree before naming
  a path.

## Cross-references

- **Running tests, and choosing a suite:** see
  `.agents/skills/execute-tests/SKILL.md`
- **A build or toolchain failure you cannot place:** see
  `.agents/skills/troubleshooting/SKILL.md`
- **Full validation command list:** see `AGENTS.md`'s "Validation" section
