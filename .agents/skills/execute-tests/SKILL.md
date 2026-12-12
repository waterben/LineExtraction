---
name: execute-tests
description: "Choose and run the right test command here -- make test, one language's suite, a narrowed single-test run, or make check -- and rerun a single failing test. Use when asked to run tests, run unit tests, test this file, rerun a failing test, or work out how tests are executed in this repository."
metadata:
  module: agents
---

# Execute tests

Use this skill for requests such as run tests, run unit tests, test this file,
rerun a failing test, or inspect how tests should be executed.

## Repository guidance

- Follow `AGENTS.md`. The Makefile is the canonical command surface; nothing
  else is.
- Run the smallest relevant command first, and widen only for a cause
  `AGENTS.md`'s "Validation" section names.

## Choosing a command

| You want | Run |
| --- | --- |
| every suite and every repository check | `make test` |
| the full gate, as CI runs it | `make check` |
| the agent-tooling contracts only | `make agents-check` |
| the OpenSpec changes and specs only | `make openspec-validate`, `make task-format-check` |

| You want, in Python | Run |
| --- | --- |
| the Python suite | `make test-py` (`uv run pytest`) |
| one Python file | `uv run pytest python/lineextraction/tests/test_greet.py` |
| one test by name | `uv run pytest -k test_greet` |

`make test-py` and `make typecheck-py` first run `make bindings-env`, a
Bazel build of every C++ extension copied where the `.venv` imports it, so
they always see the current C++. A bare `uv run pytest` imports whatever the
last `make bindings-env` copied, and nothing at all in a recreated `.venv`,
where the native test fails to collect and stops the session: after
changing C++ that Python calls, or recreating the `.venv`, run the target,
not pytest alone.

| You want, for the notebooks | Run |
| --- | --- |
| every notebook, top to bottom in a fresh kernel | `make test-notebooks` |
| one notebook | `uv run python -m tools.notebooks.execute notebooks/getting-started.ipynb` |


| You want, in C++ | Run |
| --- | --- |
| every Bazel test | `make test-cpp` (`bazel test //...`) |
| one test file | `bazel test //native/lineextraction:test/greet_test` |
| one test case by name | `bazel test //native/lineextraction:test/greet_test --test_filter='Greet.TrimsSurroundingWhitespace'` |
| the suites under a sanitizer | `make sanitize-cpp SANITIZER=asan` (or `ubsan`, `tsan`) |
| line coverage against the floors | `make coverage-cpp` |
| the benchmarks, optimized | `make bench-cpp` |

`make test` runs every language suite plus the repository's own checks --
`agents-check`, `openspec-validate`, `task-format-check` and the other
`*-check` targets. `make check` adds `lint`, `format-check` and `typecheck` on
top of it.

Two things that mislead agents here:

- `make help` lists the targets carrying a `##` comment. If one you expect is
  missing from it, read the Makefile rather than concluding it does not exist.
- Parts of the layout may not exist yet. Inspect the tree before naming a
  path or reaching for a target, because a suite whose tree is absent fails
  rather than passing empty.

## Narrowing to a single Python test

pytest is configured in `pyproject.toml`: `pythonpath` and `testpaths` name
`python/` (and `tools/`), with `--strict-markers --strict-config` and
`xfail_strict = true`. A test therefore lives beside the package it exercises,
under `python/<pkg>/tests/test_*.py`, and imports it by its own name -- no
editable install, and no `sys.path` handling in a `conftest.py`.

```bash
uv run pytest python/lineextraction/tests/test_greet.py             # one file
uv run pytest python/lineextraction/tests/test_greet.py::test_name  # one test
uv run pytest -k "greet and not slow"                                # by name
```

## Rerunning a Python failure

```bash
uv run pytest --lf             # only what failed on the last run
uv run pytest -k name -x -vv   # stop at the first failure, full assertion diff
uv run pytest -k name -s       # let the test's own output through
```


## Narrowing and rerunning a C++ test

`project_cc_tests` in `tools/bazel/cc.bzl` makes one GoogleTest target per
`test/**/*_test.cpp`, named after the file, so a failure names the file and
that file runs on its own. `--test_filter` is handed to GoogleTest as its
filter:

```bash
bazel test //native/lineextraction:test/greet_test                        # one file
bazel test //native/lineextraction:test/greet_test --test_filter='Greet.*'  # by name
bazel test //native/lineextraction:test/greet_test --test_output=all \
  --cache_test_results=no                                                  # its output, rerun
```

Bazel caches a passing result and reports `(cached) PASSED` until an input
changes; `--cache_test_results=no` is how a flaky test is run again for real.
A test's log is under `bazel-testlogs/<package>/<target>/test.log`.

Take one failure at a time, then widen. The narrowed run proves the fix, the
language suite proves the fix did not break its neighbors, and `make check` is
what CI will actually run. A narrowed run is never on its own the evidence
that the work is finished -- see
`.agents/skills/verification-before-completion/SKILL.md`.

## Never skip and never weaken a test

A failing test is a finding, not an obstacle.

- Do not skip a test, mark it as an expected failure, delete or comment out an
  assertion, or present a narrowed run as the suite passing.
- In Python that means no `@pytest.mark.skip` and no `@pytest.mark.xfail`.
  `xfail_strict = true` means an `xfail` that passes is itself a failure, so
  the marker cannot be used to park something either.
- In GoogleTest that means no `DISABLED_` prefix and no `GTEST_SKIP()`, no
  `manual` tag on a test target, and no coverage floor lowered in
  `tools/cpp/coverage-floors.txt` to get a run green.
- Do not loosen a tolerance, round an expected value, or relax an assertion
  to match whatever the code currently produces.
- A golden comparison or a recorded fixture is the authority. If one stops
  matching, report the computed value beside the expected one -- that is the
  result -- and never edit the fixture or the expectation to make it pass.
- A test that encodes a known, documented defect in its input is correct, not
  broken. A failure there says the input or your computation changed.
- Never report work as finished on the strength of a command you did not run.
  If a check was skipped, say which and why.

## After an end-to-end run, and after editing a skill

- A suite that starts real containers or services leaves them behind. **Free
  what you took:** remove the containers and volumes the run created once it
  has reported, and remove a worktree once its work is merged. Remove only
  what you created.
- `make agents-check` runs inside `make test` and asserts the committed
  `.claude` adapters reproduce byte-for-byte. If you edited a skill, run
  `make agents` first or the check fails on a stale tree.

## Cross-references

- **Recurring failure modes:** see `.agents/skills/troubleshooting/SKILL.md`
- **A failure with no known pattern:** switch to
  `.agents/skills/systematic-debugging/SKILL.md` rather than guessing
- **Full validation command list:** see `AGENTS.md`'s "Validation" section
