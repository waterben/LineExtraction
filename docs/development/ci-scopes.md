# Scoped CI

A pull request that changes one part of the repository need not wait for
every other part's checks. Labeling it with an area, `ci:<area>`, narrows
its gate to the checks that area needs, and to those of every other area
its changed files fall under.
Nothing else changes: an unlabeled pull
request, a push to `main` and `ci:full` still run the full gate, a draft
still runs lint and formatting only, and `ci:skip` still skips it. A valid
local proof can remove steps from a ready pull request, a push to `main` and
a narrowed run, but `ci:full` ignores it
([Proving a local run](ci.md#proving-a-local-run)).

```bash
make ci-labels      # creates every CI label, ci:<area> for every area included
make ci-areas       # prints the ci:<area> labels the branch's changes fall under
```

A label only ever asks for less, and the changed files decide what that may
leave out. So a label cannot skip
a check the change needs: a pull request labeled `ci:docs` that also edits a
Python file runs the Python checks too.

## The areas

`.github/ci-scopes.toml` names each area's paths and, for each step of the
gate, the make targets that check them:

| Area | Paths | Checks beyond what every narrowed run keeps |
| --- | --- | --- |
| `python` | `tools/`, `conftest.py`, `.ruff.toml`, and `python/` when the Python stack is on | `lint-py`, `format-check-py`, `typecheck-py`, `web-check`, `test-browser` |
| `docs` | `docs/`, every `.md` file, `.agents/`, `.claude/`, the editor and ignore files | none |
| `openspec` | `openspec/`, `tools/openspec/`, `tools/planning/`, `.agents/preferences.toml`, `.agents/workflow.toml` | `task-format-check`, `workflow-check`, `preferences-check`, `openspec-validate` |
| `cpp` | the C++ roots (`native/` unless `tools/cpp/roots.txt` lists others), `tools/bazel/`, `tools/cpp/`, the Bazel module and settings, the clang settings, `Doxyfile` | `lint-cpp`, `format-check-cpp`, `typecheck-cpp`, `doc-check-cpp`, `test-cpp`, `cpp-roots-check`, `build-cpp`, `docs-cpp` with the API reference |
| `notebooks` | `examples/notebooks/`, `tools/notebooks/` | `format-check-notebooks`, `test-notebooks` |

An area is listed only when its module is selected. Every narrowed run
keeps the adapter check, the linters with no stack -- `lint-shell`,
`lint-yaml`, `lint-actions`, `lint-spell` -- the quick contract checks,
`models-check`, `project-check`, `adr-check`, `docs-pages-check`, `architecture-check`,
`proposals-check` and `skill-refs-check`, `hollow-tests-check`, `consent-check`,
and the Python suites, `test-py`. Those suites test the repository's own
tooling, and the tooling reads the tree: the skills, the registries, the
schemas and the documents, and in the template the scaffold's tests render
every file. No path is safe to leave them out for, so what narrowing saves
is the other stacks' suites and builds, and the Python linters and type
check where no Python changed.

With the bindings and the Python stack both on, `test-py` runs
`bindings-env` first, so every narrowed run also builds the C++ extensions
with Bazel -- incrementally, from the Bazel cache CI's setup action restores
whenever `cpp` is on.

## How a run is narrowed

The run's first job, `plan`, runs `tools/ci/scope.py plan` before the gate
starts. It reads the files the pull request changes from its merge commit
against the base, both names of a renamed file included, and decides what
each of the gate's steps runs:

1. Without an area label, or with `ci:full`, it runs the full gate.
2. A changed file under a path in `[widen]` makes it the full gate: the
   `Makefile`, everything under `.github/`, the dev container and the
   toolchain, `tools/dev/`, `tools/quality/`, `tools/ci/`, `pyproject.toml`
   and `uv.lock`, the version pins and the pre-commit configuration. Each of
   them changes what every check runs on.
3. So does a changed file under no area's paths, and a changed-file list
   that cannot be read.
4. Otherwise each step runs what every narrowed run keeps, then the targets
   of each area that is labeled or that a changed file falls under, in the
   scope file's order. A step left with no target is skipped.

Whichever of these decided, a valid proof for the tree under test then removes
the leaves it names, so a narrowed run is narrowed further and never widened;
`ci:full` ignores the proof ([What runs when](ci.md#what-runs-when)).

On a pull request, the gate's `make test-cpp` is also narrowed by the changed
files, whatever the labels: it runs only the C++ tests that reach them
([Narrowed lint](ci.md#narrowed-lint)).

A label narrows only the gate. The slow jobs of `ci.yml` run by their own
paths in `.github/ci.toml`, whatever the areas
([The slow jobs](ci.md#the-slow-jobs)).

The decision, and why, is the first line of the run's summary. A `ci:`
label that names no area is reported there and otherwise ignored.

Labels are read when a run starts, as every CI label is: an area label
takes effect on the next push.
The push to `main` after the merge runs the
full gate, less what a proof for exactly the merged tree covers, so a
narrowed pull request is checked in full once it lands unless it carries such
a proof and `.github/ci.toml` trusts it (`main = "trust"`, the default).

## Seeing which labels a branch needs

`make ci-areas` reads the scope file the way `plan` does and prints, one per
line, the `ci:<area>` label of every area the branch's changed files fall
under, in the scope file's order. Apply them to the pull request, or add
others to ask for more. When a changed file is under `[widen]` or under no
area, no label would narrow the run, so it prints instead one line naming the
file, such as `full gate: Makefile is under [widen]`; a branch that changed
nothing says so. It exits 0 in all of those cases.

```bash
make ci-areas                 # against origin/main
make ci-areas BASE=upstream/main
```

It lists what the branch has committed against the merge base of `BASE` and
`HEAD`, both names of a renamed file included, as CI sees the pull request;
uncommitted changes are not listed. Run `git fetch origin main` first so that
`origin/main` is current. A ref git cannot resolve is an error, and the target
fails.

## Adding an area

Add an `[areas.<name>]` table to `.github/ci-scopes.toml` with a
`description`, which becomes the label's, its `paths`, and the targets for
each step it needs -- `lint`, `format`, `typecheck`, `test`, `build` -- then
run `make ci-labels`. The name is lowercase and hyphenated, and may not be
`full` or `skip`. `tools/ci/tests/test_scope_file.py` fails on a target the
`Makefile` does not have.

A path that every check depends on belongs in `[widen]` instead. When in
doubt, leave a path out of every area: a file under none runs the full gate,
which is never wrong, only slower.
