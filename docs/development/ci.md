# Continuous integration

The workflows below run on GitHub Actions. Each provisions through one setup
action, which reads every tool version from
`containers/packages/toolchain.env`, and everything it runs is a named
target -- a Makefile target, or in a repository that runs its gate as mapped
commands, a command `.agents/project.toml` maps
([A repository without a Makefile](#a-repository-without-a-makefile)) -- so
nothing depends on CI to be verifiable locally.
This guide explains what each run must do.

| Workflow | Job | What it runs |
| --- | --- | --- |
| `.github/workflows/ci.yml` | `plan` | decides what every other job of the run checks, before anything is installed: `tools/ci/scope.py plan` prints the targets of each gate step and of each slow job ([What runs when](#what-runs-when)) |
| `.github/workflows/ci.yml` | `gate` | `make agents-check`, `make lint`, `make format-check`, `make typecheck`, `make test`, `make build` -- the steps of `make check`, named one by one so a failure names itself, each running the targets `plan` named for it |
| `.github/workflows/ci.yml` | `dev-image` | `make dev-image-check`: builds `containers/dev.Dockerfile`, then runs `make setup-deps`, `make doctor` and the smoke run `make agents-check lint format-check` inside the image, not the full gate again -- when `containers/dev.Dockerfile`, `containers/packages/`, the files directly under `tools/dev/` (not its tests), `.devcontainer/` or `.dockerignore` change, less what a valid proof covers, and in every full run ([The slow jobs](#the-slow-jobs), [The dev image](#the-dev-image)) |
| `.github/workflows/coverage.yml` | `cpp` | `make coverage-cpp`: each package's line coverage against its floor in `tools/cpp/coverage-floors.txt` -- only in a full run: monthly, by hand, and on a pull request labeled `ci:full` ([The slow jobs](#the-slow-jobs)) |
| `.github/workflows/sanitizers.yml` | `cpp` | `make sanitize-cpp-asan` and `make sanitize-cpp-ubsan`, and `make sanitize-cpp-tsan` only when dispatched by hand with `sanitizer=tsan` -- only in a full run: monthly, by hand, and on a pull request labeled `ci:full` ([The slow jobs](#the-slow-jobs)) |
| `.github/workflows/release.yml` | `version`, `cuda-wheel`, `release` | run by hand on the default branch: the next free `YYYY.MM.DD.N` version and the CUDA wheel, each in a job of its own, then, in the `release` environment, `make check`, the release's files, and a tag and GitHub release with generated notes ([Releases](release.md)) |
| `.github/workflows/security.yml` | `secrets`, `dependency-review` | gitleaks over the history, on every pull request and on `main`, and weekly where the `schedule` answer is `weekly`; and, on a public repository, GitHub's dependency review of a pull request's changed dependencies (a private one needs GitHub Advanced Security for it) |
| `.github/workflows/pr-labeler.yml` | `label` | applies path and branch labels to a pull request |
| `.github/workflows/windows.yml` | `cpp` | the C++ libraries' tests, built natively with MSVC on GitHub's hosted Windows runner, less the contrib targets, the Python bindings and the Qt app -- on a pull request or a push to `main` that changes `libs/`, `tools/bazel/`, `MODULE.bazel`, its lock or `.bazelrc`, and by hand; `ci:skip` does not skip it, since no local proof covers Windows |
| `.github/workflows/cuda.yml` | `build` | The C++ libraries, the performance benchmark and the CUDA wheel built with `--//tools/bazel/features:cuda=true` against the CUDA release `CUDA_VERSION` in `containers/packages/toolchain.env` names, on GitHub's hosted Linux runner, which has no GPU, so nothing runs on one; the wheel is installed and run on the CPU -- on a pull request, whatever its base branch, or a push to `main` or `cuda` that changes `libs/`, `evaluation/performance/`, `tools/bazel/`, `tools/release/`, `tools/dev/install-cuda.sh`, `containers/packages/toolchain.env`, `python/BUILD.bazel`, `MODULE.bazel`, its lock, `.bazelrc` or `.bazelversion`, and by hand; `ci:skip` does not skip it, since no local proof covers a CUDA build, and `ci:self-hosted` does ([Runners](#runners)) |
| `.github/workflows/cuda-gpu.yml` | `gpu` | `test_cuda` and the `//libs/gpu` tests on the project's own GPU runners, one run per entry of the repository variable `CUDA_RUNNERS` ([GPU runners](#gpu-runners)) -- only by hand or for a pull request from this repository labeled `ci:gpu`, whatever the files it changes |

## What runs when

| Event | `gate` |
| --- | --- |
| Push to a ready pull request | every step, less what a valid proof covers |
| Push to a draft | adapter check, lint and formatting only, less what a valid proof covers |
| Push to a pull request labeled `ci:full`, draft or ready | every step, whatever any proof says |
| Push to a ready pull request labeled `ci:<area>` | the adapter check, the checks every narrowed run keeps, and those of the labeled areas and of every area a changed file falls under; every step if a changed file is in no area or changes what every check runs on, less what a valid proof covers ([Scoped CI](ci-scopes.md)) |
| Any push to a pull request labeled `ci:skip` | skipped |
| A draft marked ready for review | every step, less what a valid proof covers |
| Push to `main` | every step, whatever labels the merged pull request carried, less what a valid proof for exactly the merged tree covers, when `.github/ci.toml` trusts it ([Trusting a proof on `main`](#trusting-a-proof-on-main)); what runs is narrowed to what the push changes against `main` before it ([Narrowed lint](#narrowed-lint)) |
| Push to `main` of a merge commit whose merged head carries a proof, under `main = "skip-proven"` | nothing: no gate step, no slow job ([Trusting a proof on `main`](#trusting-a-proof-on-main)) |
| A manual run, or, where a repository turns them on, the monthly schedule or a weekly schedule in a week in which `main` moved | every step, whatever any proof says; a weekly schedule runs every slow job but the monthly ones ([The scheduled runs](#the-scheduled-runs)) |
| Weekly schedule, where turned on, in a quiet week | no gate step, nothing installed ([The scheduled runs](#the-scheduled-runs)) |
| Adding or removing a label | nothing starts |

A valid proof is applied last, after the draft rule decided what runs.
`ci:full`, a scheduled run and a manual run ignore it, and so does a
push to `main` when `.github/ci.toml` says `"full"`.
What an area label narrowed is decided before it, too.
It is a `CI-Verified:` line for exactly the tree under test, read
from the checked-out commit's message or its second parent's, and never from a
fork's pull request ([Proving a local run](#proving-a-local-run)). It removes
the leaves it names from every step: a step with none left is skipped, and a
step it covers in part runs only the leaves it does not name. The adapter
check is skipped when the proof names `agents-check`, and when nothing is left
at all, the gate also skips installing the toolchain. A proof never adds a
step: a draft stays a draft.
A narrowed run stays narrowed.
The run's summary names the proof's tree and the steps it skipped, and names
up to ten of the lines it ignored, each with the reason, and then how many
more.

The table is the gate's, and a project's `[gate.conditions]` can narrow any
step further ([Narrowing a gate step](#narrowing-a-gate-step)). The slow jobs,
and the checks that run only in a full run, follow rules of their own
([The slow jobs](#the-slow-jobs)). Which files the linters read is a separate
decision, `plan`'s `changed` output: a pull request's lint reads only the
files it changes ([Narrowed lint](#narrowed-lint)).

A label is read when a run starts. It takes effect on the next push, on
marking the pull request ready, or on closing and reopening it; applying it
starts nothing. Re-running a run does not pick it up either: a re-run
replays the event it started from, with the labels and draft state the pull
request had then. A label applied while opening a pull request can arrive
after its first run has started; if that run did not see it, push again or
close and reopen the pull request. A run started by a label event that then
skipped its job would cancel the run in flight and leave a skipped check
behind it, which reads as passing.
An area label narrows a run, and the changed files bound what it leaves
out.

Every decision is made by the run's first job, `plan`, before anything is
installed.
It writes `make ci-steps` and runs `tools/ci/scope.py plan`, which
reads the event, the labels, the changed files and the checked-out commit's
proof, and prints the targets of each gate step and of each slow job; the
decision and its reason are the first line of the run's summary.
The gate and every slow job need `plan` and run only what it named for them.
`ci:skip` skips `plan` and every job with it. On any other run the gate starts
whatever `plan`'s result, and fails first when `plan` failed or was cancelled:
a gate skipped after a failed plan would read as a passing check. A run whose
proof covers everything costs `plan` and a gate that skips every step.

`ci:skip` lets a pull request merge without a gate run. The push to `main`
after the merge is then where it is checked, less what a valid proof for
exactly the merged tree covers ([Trusting a proof on
`main`](#trusting-a-proof-on-main)), and a failure there is found after the
merge rather than before.

A second push to the same pull request cancels the run still in flight.
`ci.yml` never cancels a run on `main` that is running. GitHub keeps one
running and one pending run per concurrency group, and a newer run replaces
the pending one: a pending push to `main` is replaced, and shown as
cancelled, by a newer run in its group, and the newer run covers the later
tree. The scheduled runs share a group of their own, and a manual run has one per
branch: a push cannot replace either while it waits, and a manual run on
another branch cannot cancel a manual run on `main`.

## The front end's checks

The front end of `lsfm_analyzer` is TypeScript under
`python/lsfm_analyzer/web/`, entered at `viewer.ts`, and the one module esbuild
makes of it is committed under `python/lsfm_analyzer/static/`. `make web` builds it through
Bazel (`//python/lsfm_analyzer:viewer_bundle`), with the esbuild `MODULE.bazel`
pins for Linux and macOS, and copies it there.

`make web-check`, in the gate's types step, checks the types with the `tsc`
`tools/typescript/package.json` pins, which `make setup-deps` installs, builds
the module, and fails, naming the file, where a script under `static/` differs
from the build's output, is missing there or has no source.

`make test-browser`, in the gate's tests step, drives the page in Chromium,
Firefox and WebKit, one after the other, against the real server
(`python/lsfm_analyzer/tests/test_browser.py`), and the notebook widget in a
JupyterLab of its own (`python/lsfm_analyzer/tests/test_jupyterlab.py`). It
builds the bindings and runs the tests with `LSFM_BROWSER_TESTS=1`, the browser
named by `LSFM_BROWSER`. Before a browser's tests it launches Playwright's
build of it once, and only where that fails, as on a fresh CI runner, installs
it with the system packages it needs
(`playwright install --with-deps <browser>`, which runs `apt` and uses `sudo`
where the user is not root). Where a browser is usable already, nothing is
installed. `make test-browser INSTALL_FLAGS=` downloads a missing browser
without the system packages, and `make test-browser BROWSERS=chromium` runs one
browser alone. A headless Firefox draws WebGL only with a display, so without
one its tests run under `xvfb-run`, which the system packages include. The
tests of a page from a public address run in Chromium alone, which has the
switches to stand for one. In a plain `pytest` run, such as `make test-py`,
the browser tests skip; with `LSFM_BROWSER_TESTS=1` a missing browser or
binding fails them.

## The slow jobs

A slow job is a job of `ci.yml` beside the gate, named by a `[jobs.<name>]`
table in `.github/ci.toml` with two keys: `paths`, globs over the
repository-relative path (`**` matches across directories, `*` and `?`
within one, and a glob must match the whole path), and `targets`, the make
targets the job runs. A key, a table
or a path the loader does not know is an error, and a target the `Makefile`
lacks fails `make check`. Each module's jobs sit in that module's block, so a
generated repository lists only the jobs its modules bring.
`dev-image` sits outside any block, so every repository has it; it runs
`make dev-image-check` ([The dev image](#the-dev-image)). The image
targets scan each production image as CI does and run the gate inside the dev
image.

`plan` names a slow job's targets when a changed file falls under its paths,
or when the changed files cannot be listed, and names all of them in a full
run: the monthly run, a manual run, and a pull request labeled `ci:full`; the
weekly run names all but the ones `[schedule]` lists as monthly in a week in
which `main` moved, and only the weekly ones in a quiet week. A
pull request's changed files are its merge commit's against the base; a
push's are the pushed commit's against the commit `main` pointed at before
the push: its first parent for a merge commit, a squash merge or a push of one
commit, and that commit itself, further down the first-parent chain, for a
native stack's merge (one merge commit per layer), a rebase merge or another
push of several commits. They count as unknown when that commit is not on the
chain.
An edit to `.github/ci.toml` that leaves its tables as they were -- a
comment or the layout alone -- is no change for a slow job: both sides are
parsed, and only a side that differs, is missing or does not parse counts.
`make ci-verify` decides the same way.
A draft without `ci:full` runs no slow job, and `ci:skip` runs none.
An area label narrows only the gate: a slow job runs by its own paths.
A valid proof then drops the targets it names, under the gate's rules: only
for exactly the tree under test, never from a fork's pull request, never in
a full run or a scheduled run, and on `main` only as `.github/ci.toml`'s `[proof]` setting
allows. A job left with no target is skipped, and starts no runner.

A slow job `plan` named nothing for shows as skipped, which branch
protection counts as a pass. It also needs `plan`, so a failed plan skips
it too, and only the gate fails then: a repository whose branch protection
requires a slow job's check should require `CI / gate` beside it.
The dev image's check is `CI / dev-image`; it was `Dev image / build` while
`image.yml` ran it, and branch protection that requires the old name must be
updated.
A draft without `ci:full` now runs no dev-image check: `image.yml` honored
only `ci:skip`, so it ran on a draft, and `dev-image` runs on none, like
every slow job.

A C++ change is not run under the sanitizers before it is pushed: neither a
pull request's proof nor `make ci-verify` runs them, because each sanitizer is
a full rebuild of every package and costs a large share of a proof. A full run
checks under AddressSanitizer, with every feature flag in
`tools/bazel/features` on, and under UndefinedBehaviorSanitizer. Run them
before a push only for a cause: a change to memory ownership, lifetimes, raw
buffers or threads that the tests reach, a crash a test cannot explain, or a
red full run to fix: `make sanitize-cpp-asan` and `make sanitize-cpp-ubsan`.
The `sanitizers` skill (`.agents/skills/sanitizers/SKILL.md`) says how to read
a finding. `make check` does not include them.

A large C++ pull request, one that changes more than 500 lines under `libs/`,
is a reason to run them by hand before the merge. An agent that opens or grows
one says so and gives the command:
`gh workflow run sanitizers.yml --ref <branch> -f sanitizer=all`.

CI runs them only in a full run, in `sanitizers.yml`: monthly, on the 1st at
03:17 UTC, by hand, and on a pull request labeled `ci:full`, draft or ready. A
person who wants one run dispatches it, naming the choice:
`gh workflow run sanitizers.yml --ref <branch> -f sanitizer=asan`. The choices
are `all`, the default, which runs AddressSanitizer and UndefinedBehaviorSanitizer,
`asan`, `ubsan` and `tsan`; ThreadSanitizer runs only when it is chosen. The
workflow has no push trigger and no path filter. It is the one scheduled
workflow that is turned on here; GitHub disables it after 60 days without
activity in the repository. An agent does not start such a
run itself: it proposes the exact command to the person and says what the run
costs, and the rule is in [AGENTS.md](../../AGENTS.md#commits-pushes-and-pull-requests).
A pull request labeled `ci:skip` skips it even when it is labeled `ci:full`.
On any other pull request its check, `Sanitizers / cpp`, is skipped, which
starts no runner. Branch protection should not require it: a skipped run
counts as a pass there, as it does for `Coverage / cpp`.

Coverage runs only in a full run, in a workflow of its own: `coverage.yml`
runs `make coverage-cpp` on `ci.yml`'s monthly cron, by hand, and on a pull
request labeled `ci:full`, draft or ready, and not `ci:skip`. It has no push
trigger and no path filter, and since a full run ignores every proof, no
table entry.
On any other pull request its check, `Coverage / cpp`, is
skipped, which starts no runner and which branch protection counts as a
pass. A slipped floor is found by the monthly run, or before a merge by
labeling the pull request `ci:full`.

The plan job decides what every job runs.

## Narrowed lint

A pull request lints only the files it changes, and so does a push to `main`
against the commit `main` pointed at before it, wherever that commit sits on
the pushed commit's first-parent chain -- a merge commit, a squash merge, a
push of one commit, a native stack's merge or a rebase merge; a scheduled
run, a manual run, and a push whose `before` is not on that chain lint the
whole tree. `plan` decides which, as its `changed` output. A miss
that narrowing allows is acceptable: a narrowed run can miss a finding only
in a file the change did not touch, which the run that changed it checked. The same list narrows
`test-cpp` and `typecheck-cpp`, below.
The output does not
depend on a proof: a proof removes the leaves it names, and the leaves that
remain run narrowed.
`plan` outputs a pull request's or a push's changed files, or nothing for the whole
tree, and the linters that read one file at a time lint only the changed
files.

**The `[narrow]` table.** `.github/ci.toml`'s `[narrow]` table has two keys:
`max_files`, a positive integer (200 here), the most files a narrowed run
lists, and `widen`, globs, as in the job tables, over the files whose change
can alter what a linter says about a file it did not change, which tests a
narrowed `test-cpp` runs, or what clang-tidy says: each linter's configuration, the lockfiles and pins
that decide a tool's version (the C++ compiler's pin,
`containers/packages/ubuntu-cpp.txt`, among them), the Makefile that runs
them, the workflow files, and the code that does the narrowing. A repository
that adds a linter, a configuration one reads, or an input every C++ test
depends on lists the file there. A configuration with no `[narrow]` table never narrows, and an empty
`widen` narrows with no widening path. The loader rejects any other key.

**The `changed` output.** For a pull request, draft or ready, `plan` prints
`changed` as a one-line JSON list of the repository-relative paths the pull
request changes, both names of a renamed file included; for a push to `main`,
the paths the pushed commit changes against the commit `main` pointed at
before it. It prints it empty, and every linter reads the whole tree, when:

- the event is the schedule or a manual run;
- the event is a push whose `before` is not on the pushed commit's
  first-parent chain in the checkout, so its changed files cannot be listed;
- the pull request is labeled `ci:full`;
- its changed files cannot be listed;
- it changes more than `max_files` files;
- it changes a file under a `widen` path;
- a changed file's name holds a control character, a newline above all, a
  line or paragraph separator (U+2028, U+2029) or a backslash, which the
  linters' reader refuses, or bytes that are not UTF-8 (listed as U+FFFD,
  which no linter could read back as the one path);
- the list would take more than 64 KiB (`MAX_CHANGED_BYTES` in
  `tools/ci/scope.py`).

**`CHANGED_FILES`.** The Lint step writes a non-empty `changed` to
`$RUNNER_TEMP/changed.json` and runs `make` with `CHANGED_FILES` naming that
file; empty, it sets nothing. The Tests step hands the same file to
`test-cpp` alone, and the Types step to `typecheck-cpp` alone, each in a
`make` of its own, and runs every other target without it: make exports a command-line variable into every recipe and nested
make, and the Python suites test the narrowing itself. `make lint-py`, `lint-yaml`, `lint-spell` and
`lint-shell` then lint only the listed files they own, through
`tools/ci/changed.py`. Locally, run them the same way with a file holding the
list:

```bash
f="$(mktemp)"
git diff -z --name-only origin/main... | python3 -c 'import json,sys; print(json.dumps([p for p in sys.stdin.read().split("\0") if p]))' > "$f"
make lint-py lint-yaml lint-spell CHANGED_FILES="$f"
```

This narrows unconditionally. Unlike `plan`, it does not widen for a `widen`
path, count against `max_files` or check the names, so use it to look at the
files you changed, and run the whole-tree lint before relying on it.

`make lint-cpp` honors it too, over the Bazel files among the listed ones.
`make test-cpp` honors it too (`tools/cpp/affected.py`). It asks Bazel one
`cquery` for the test targets among the reverse dependencies of the changed
files under a C++ root, and runs only those. It runs `//...` instead, and
prints on standard error which path or query widened it and why, when:

- a changed file is a Bazel file: `BUILD`, `BUILD.bazel`, a `.bzl` file,
  `MODULE.bazel`, its lock, `.bazelrc`, `.bazelversion`, `.bazelignore`,
  `REPO.bazel`, a `WORKSPACE*` file, or anything under `tools/bazel/`;
- a changed file under a C++ root is one Bazel does not know as a target
  (deleted, declared by no rule, `glob` or `exports_files`, or in no package),
  or its name is not a plain one that is safe to put in a query;
- no rule other than one tagged `manual` depends on any of the changed files
  under a C++ root; a target Bazel knows that no rule depends on, beside a file a rule does depend on, cannot
  affect a test and is left out;
- a changed file lies in a Bazel package outside every C++ root, one whose
  nearest ancestor directory holds a `BUILD` or `BUILD.bazel`;
- the query fails for any reason, including a flag in `BAZEL_FLAGS` that
  `bazel cquery` rejects.

It runs no Bazel, and exits 0, when no changed file is any of these, or when
rules reach the changed files but no test does. A test the `//...` wildcard skips is skipped
by the narrowed run too: one tagged `manual` is left out of the named set, and
`--skip_incompatible_explicit_targets` skips one the host cannot run.

`make typecheck-cpp` honors it too (`tools/cpp/clang_tidy.py`), and analyzes
only the translation units the changed files reach, which is what keeps a
change to one file from costing a clang-tidy pass over every source:

- a changed source under a C++ root is analyzed itself;
- a changed header, or any other changed file a compile reads, analyzes every
  translation unit that includes it. Which ones do is read from the
  dependency file (`-MD -MF`) Bazel writes for each compile action while it
  builds the packages for the compile database, so a header reached through a
  `_virtual_includes` link is found under its own path;
- a changed `BUILD` or `BUILD.bazel` analyzes the units under its directory
  and every unit that includes a file under it, since a package's `defines`
  and `includes` reach its dependents;
- any other changed file is ignored, and when no changed file can reach a
  unit, no Bazel runs and the target passes.

It analyzes every unit instead, and says why on standard error, when a global
input of the analysis changed -- a `.clang-tidy`, the Bazel module, its lock
or settings (`.bazelrc`, `.bazelversion`, `.bazelignore`, `REPO.bazel`, a
`WORKSPACE*` file), a `.bzl` file, anything under `tools/cpp/` or
`tools/bazel/`, `containers/packages/ubuntu-cpp.txt`,
`containers/packages/toolchain.env` or the Makefile -- and when a changed
header or package must be mapped but a unit's dependency file is missing or
unreadable. Most of those files are under `[narrow]`'s `widen` too, so CI
hands the target no list for them at all. The check that every source is in
the compile database is narrowed with it, to the changed sources. Locally,
`--files` names the list directly:

```bash
uv run python -m tools.cpp.clang_tidy --files native/lineextraction/include/lineextraction/greet.hpp
```
`lint-actions` reads the whole tree whatever `CHANGED_FILES` says:
actionlint checks the workflows against each other.
With `CHANGED_FILES` unset or empty, every linter reads the whole tree.

What the linters do with the list:

- A listed path that no longer exists is dropped before any linter runs, and
  a list holding anything but plain relative paths -- a path that is
  absolute, holds `..` or a control character, or is not a string -- fails
  the run instead.
- Each linter's own exclusions still apply to a listed path. ruff gets
  `--force-exclude`, yamllint applies its ignore list on its own, codespell's
  `--skip` globs (`SPELL_SKIP` in the Makefile) are matched against the path
  and each directory above it, and buildifier is given only the files
  `tools/cpp/sources.py` lists.
- codespell's whole-tree walk skips hidden files and directories, but it skips
  a file named on its command line only for a hidden name of its own, so a
  listed path with a hidden segment is dropped unless the flags carry
  `--check-hidden`.
- `lint-shell` widens: `shellcheck -x` reads the files a script sources, so
  when a listed file's name appears in the text of any other script, every
  script is linted.
- A linter with nothing listed that it owns does nothing and passes.

**Only through the environment.** A file name is a pull request author's to
choose, so the list never becomes shell text. The Lint and Tests steps read
the output through `env:` (`CHANGED_JSON`), write it with `printf`, and pass
only the file's path; every path reaches a linter as a separate argument after `--`,
never through a shell. The lint contract
(`tools/quality/lint_contract_test.sh`) fails on a `run:` script in `ci.yml`
that interpolates the output with `${{ }}`, and on `CHANGED_FILES` anywhere
outside the gate's Lint, Types and Tests steps.

**A proof is narrowed only where CI is.** `make ci-verify` runs the targets
CI's gate narrows -- `lint-py`, `lint-shell`, `lint-yaml`, `lint-spell`,
`lint-cpp`, `typecheck-cpp` and `test-cpp` -- on the files the branch changes
against the merge base of `origin/main` and `HEAD`, the list `plan` would hand
the gate for a ready pull request: it sets `CHANGED_FILES` for those targets
alone, and runs them on the whole tree when there is no merge base or the plan
would not narrow the changes (a `widen` path, too many files). Every other
target in a proof ran on the whole tree, and `make ci-verify` refuses to run while the caller has
`CHANGED_FILES` set, before it runs any target and without writing a record
([Proving a local run](#proving-a-local-run)). A proof of a narrowed target
therefore says what CI's own pass would say: the change lints, analyzes and
tests clean on a base that did.

## Narrowing a gate step

A project that wants a gate step to run only in some repositories or on some
events says so in `.github/ci.toml`'s `[gate.conditions]` table, not in the
lint contract. A key is one of the gate's outputs -- `agents` (the adapter
check), `setup` (the setup action and the gate's checkout), `lint`, `format`,
`typecheck`, `test` or `build` -- and its value is a GitHub expression,
written without `${{ }}`:

```toml
[gate.conditions]
lint = "github.repository_owner == 'acme'"
```

The step that output steers in `.github/workflows/ci.yml` then reads the
plan's condition joined to it:

```yaml
        if: needs.plan.outputs.lint != '' && (github.repository_owner == 'acme')
```

`tools/quality/lint_contract_test.sh` builds each step's expected `if:` from
the table, through `python3 -m tools.ci.scope gate-conditions`, and fails on a
step whose line differs, so the workflow and the table cannot drift apart. The
plan's condition is always there and the values below are refused, so a
condition can only narrow a step. The "Plan succeeded" step is not a key: its
condition stays fixed.

The loader refuses any other key, and any value that could loosen the step
rather than narrow it:

- parentheses that do not balance outside `'...'` literals, which could close
  the one around the value;
- a `${{` or `}}` anywhere, even inside a literal: a template is expanded
  before GitHub reads the expression, and it would make the whole `if:` a
  string, always true;
- an unclosed `'...'` literal, which would hide the rest of the value, and any
  `)` in it, from the parenthesis check;
- a `#` anywhere, even inside a literal, where YAML would cut the line;
- a status function (`always()`, `success()`, `failure()`, `cancelled()`),
  which drops GitHub's implicit `success()` check;
- an empty value, more than one line, or a control character.

The table is empty in this repository, so every step runs whenever the plan
names it.

## Proving a local run

A run on your machine, or in a cloud session, can say that it already checked
a tree, so the gate does not check it again. The proof is one line in a
commit message, `CI-Verified: <tree> <target>...`, naming the tree the checks
passed on and the targets that passed. `plan` counts it only when that is
exactly the tree under test, and then leaves out the gate steps and the
slow-job targets it covers ([What runs when](#what-runs-when), [The slow
jobs](#the-slow-jobs)).
`make ci-verify` records what passed on the tree under test, and a target
this machine cannot run is left to CI.

`make ci-verify` produces it. It runs the leaf targets of each gate step, as
`make ci-steps` lists them -- `test` as `test-py` and the rest, never as the
aggregate -- so a machine that lacks one toolchain still proves every other
leaf. Where `.github/ci-scopes.toml` exists and every file the branch changes
falls under its areas, none under a `[widen]` path, it runs only the leaves
CI's gate would run for a ready pull request labeled with exactly those areas
-- the adapter check, the `[always]` leaves and each touched area's -- and
names the labels to put on the pull request; a documentation change then
proves in seconds. A change in no area or under a `[widen]` path, or a branch
with no merge base, runs every leaf, and the output says why
([Scoped CI](ci-scopes.md)). Then it runs the targets of every slow job whose paths the branch
changes, the decision `plan` makes for a ready pull request ([The slow
jobs](#the-slow-jobs)): the files are those the staged tree changes against
the branch's merge base with `origin/main`, both names of a moved file
included, and each target runs once, after the gate's leaves.
When the job table names a job and `origin/main` is not fetched, or shares
no history with the branch, the command says so and verifies the gate's leaves
only, leaving the slow jobs to CI; `git fetch origin main` first, or deepen a
shallow clone (`git fetch --unshallow origin`), to prove them too. A
repository whose table names no job says nothing of `origin/main`. A target
`tools/dev/check-available.sh` reports this machine cannot run is not run and
not recorded; its output names it, with the reason, as left to CI, and CI
runs it -- unless an earlier run passed it on this same tree, when it stays
recorded, its output says it is kept from that pass and CI does not run it.
`TARGETS=` names the targets to verify instead, and adds no slow
job, as in `make ci-verify TARGETS=lint-py`; an aggregate such as `test`, or
`check`, stands for its leaves.
When the run ends it prints whether `ci:skip` is safe for the branch ([When
`ci:skip` is safe](#when-ciskip-is-safe)).
Targets that passed are recorded even when another fails, and the command then
exits non-zero. The record is the index's tree and the passed targets, kept
inside the Git directory, so it is never committed and never makes the tree
dirty. A run on the tree the record already names adds to it: the targets it
did not run stay recorded, and one it ran is recorded only if it passed this
time, so `make ci-verify TARGETS=test-py` after a failed `test-py` completes the
record without running the rest, and a rerun that fails takes its target out.
A record for another tree, or one that cannot be read, is replaced. One run
holds the record at a time: a second `make ci-verify` is refused, exit 2,
naming the lock file beside the record, until the first ends. Any later
change to the staged files voids it; run `make ci-verify` again. A proof is a
whole-tree run but for the targets CI narrows, which `make ci-verify` narrows
to the branch's changes as CI does ([Narrowed lint](#narrowed-lint)): it sets
`CHANGED_FILES` for those targets alone, and refuses, exit 2 and nothing run,
while the caller has it set, so a lint narrowed by hand never ends up
recorded as a pass.

In this order:

1. Merge `main` into the branch only as "Merging a pull request" says: on a
   conflict, or when the person asks. A branch behind `main` without a conflict
   skips this step. On a pull request the gate then tests GitHub's merge of the
   branch with `main`; that merge tree nobody ran, so a proof of the branch's
   own tree saves nothing, and the proof is not safe for `ci:skip`. Run
   `make merge-guard` while the merge commit is `HEAD`, before any further
   commit or the push.
2. Stage the work. `make ci-verify` refuses a tracked file with an unstaged
   change and a file that is untracked and not ignored, because the tree it
   proves must be the tree that ran.
3. Run `make ci-verify`.
4. Commit with the line it recorded:

   ```bash
   line=$(python3 -m tools.ci.evidence trailer) && git commit --trailer "$line"
   ```

   The `&&` keeps a failed `trailer`, which prints nothing when the record is
   not for the staged tree, from committing without a proof. Commit the staged
   index as it stands, without `-a` or paths, so the commit has the tree the
   line names.

For work that is already committed, `make ci-verify` on a clean tree and then
`make ci-record` carries the line for `HEAD`'s tree. When no remote-tracking
branch contains `HEAD` yet, it amends `HEAD`, adding the line to its message
and keeping its tree and parents; once `HEAD` was pushed, it makes one empty
commit, `Record the local checks`, instead, unless `make ci-record AMEND=1`
asks for the amend. It refuses a dirty tree, a staged change, a missing record
and a record for another tree.

The difference matters for a branch that may be rebased. GitHub merges a
native stack by rebasing each layer onto `main`, and that rebase drops an
empty commit, with the proof it carried, while it keeps every other commit's
message and, where the layer's base did not move, its tree. A push to `main`
then finds no proof for a tree that was proven and runs the gate. So every
layer of a stack carries its proof on a commit with content: commit with the
trailer, or run `make ci-record` before the first push of that commit, or
`make ci-record AMEND=1` after it and push the layer's branch with
`--force-with-lease`, which only a stack's own layer branches allow
([AGENTS.md](../../AGENTS.md#online-sessions)).

Locally, a commit still needs the person's request, as
[AGENTS.md](../../AGENTS.md) says: `make ci-record` makes a commit like any
other. `ci:full`, a scheduled run and a manual run ignore any proof, and a
push to `main` honors one only as [Trusting a proof on
`main`](#trusting-a-proof-on-main) says.

## When `ci:skip` is safe

`ci:skip` removes the whole CI run of a pull request, so it is safe only when
a local proof already covers everything that run would check, on exactly the
tree it would test. `make ci-verify` ends with that verdict, after its
summary, and `make ci-covers` gives it again later for `HEAD`'s tree, from the
record, running nothing. The verdict is for a ready pull request with no
label, the most that CI runs short of `ci:full`; a draft runs less, so what
holds for the first holds for the second. `ci:skip` is safe when all five hold:

1. The record names the tree.
2. The record holds every gate leaf the branch needs: every leaf of every
   gate step, as `make ci-steps` lists them, or, where the scope file narrows
   the branch as above, the leaves of the areas its changes fall under. A
   scoped proof leaves the other areas' leaves unproved, so a push to `main`
   that trusts proofs (`main = "trust"`) runs them there; `skip-proven` runs
   nothing for such a merge.
3. The record holds every target of each slow job the branch reaches, the
   jobs `plan` would run ([The slow jobs](#the-slow-jobs)).
4. No changed file falls under the `pull_request` paths of a workflow that
   `.github/ci.toml`'s `[ci_only]` table lists, read from the workflow file
   itself. Those workflows run by their own `paths:` filter and skip a pull
   request labeled `ci:skip`, and no local proof covers them. The
   repository's own table is empty, so this condition holds unless a project
   adds such a workflow.
5. `HEAD` contains `origin/main`. GitHub tests the merge of the branch with
   `main`, and only a branch that contains `origin/main` has a merge tree
   equal to its own.

Otherwise the verdict says `ci:skip` is not safe, with each reason on its own
line: no record, or a record for another tree, or else every target the record
lacks; then every `[ci_only]` workflow reached, with a changed file that
reaches it; and a branch that does not contain `origin/main`. When it cannot tell, it says so and lists what it could not
read: `origin/main` does not resolve or shares no history with `HEAD`, a
settings file, record or listed workflow cannot be read, or the working tree
is not clean. A safe verdict never comes out of any of these. The verdict
changes no exit code: a `make ci-verify` that passed every target exits 0
whatever it says.

`make ci-covers` prints the same lines, prefixed `covers:`, and exits 0 only
when `ci:skip` is safe and non-zero otherwise, because `make` reports any
failing recipe as 2. The command under it,
`python -m tools.ci.evidence covers`, tells the cases apart: it exits 0 when
`ci:skip` is safe, 1 when it is not (a record for another tree counts, named
as such, so a commit after the verification voids it) and 2 when it cannot
tell or `.github/ci.toml` is malformed. Run it after `make ci-verify` and the
commit that carries the proof: its answer is for the tree being pushed.

What a pull request labeled `ci:skip` still runs, workflow by workflow:

- `security.yml` runs: it ignores the label, so a safe verdict says it still
  runs.
- `pr-labeler.yml` runs.
- No job of `ci.yml` runs, `plan` included.
- `coverage.yml` is skipped: it runs only under `ci:full`, which `ci:skip`
  beats.
- `sanitizers.yml` is skipped: it runs only under `ci:full`, which `ci:skip`
  beats.
- `windows.yml` runs where its paths changed: it ignores the label, since
  no local proof covers a Windows build.
- `cuda.yml` runs where its paths changed: it ignores the label, since no
  local proof covers a CUDA build. `cuda-gpu.yml` runs only under `ci:gpu`.
- The `dev-image` job is a `ci.yml` job, so it is skipped, and a proof covers
  it: its target, `dev-image-check`, is one `make ci-verify` runs when the
  branch reaches the job's paths.
- A workflow a repository lists in `[ci_only]` is skipped, with no proof
  covering it: a change under the paths it watches is never covered.

The repository's `[ci_only]` table in `.github/ci.toml` is empty: the image
checks were its only entries, and they are `ci.yml` jobs now. A project that
adds a workflow with a `pull_request` `paths:` filter and a `ci:skip` guard
lists it there, and that workflow is then skipped with no proof covering it.
The lint contract fails on such a workflow that is not listed, and on a listed
workflow that does not exist, so a missing or empty table never hides a
workflow that needs listing.
The verdict says whether `ci:skip` is safe for a tree, and `make ci-covers`
gives it for `HEAD` without running anything.

## Trusting a proof on `main`

A push to `main` honors a proof as a pull request does, but only for exactly
the merged tree: the `CI-Verified:` line of the pushed commit, or of its
second parent when it is a merge commit, must name the tree the push checked
out. If `main` moved after the verification, the merged tree is one nobody
ran, the line names another, and the full gate runs, with every target of
each slow job the push's changes reach.

`.github/ci.toml` decides whether a push to `main` counts a proof at all:

```toml
[proof]
main = "trust"
```

`"trust"`, the default and what a missing file means, honors it. `"full"`
ignores every proof, for the gate and the slow jobs alike, so each push to
`main` runs the full gate and every target of each slow job its changes
reach. `"skip-proven"` goes the other way: a merge commit whose second
parent, the merged pull request's head, carries a well-formed proof runs
nothing at all on `main` -- no gate step, no slow job, mode `proven` -- whatever
tree the proof names, so a merge after `main` moved is not checked again
either. A push that is not a merge commit, or whose merged head carries no
proof, is read as under `"trust"`. It suits a small team whose runners are
the bottleneck and whose pull requests are verified before they merge; what
two pull requests that each passed break together is left to the next full
run (a manual run or the monthly schedule). A table, a
key or a value the file does not know is an error, so a typo cannot leave a
protection off.

This repository is public, so its merged commits can carry lines an outside
contributor wrote, and it sets `main = "full"`: every push to `main` runs the
full gate and the slow jobs its changes reach, whatever a proof says. Its
GitHub-hosted CI costs nothing, so the check costs only time.

`plan` reads `[proof]` alone from `main` as it was before the push, the
commit the push event names as `before`, and not from the merged tree; the
file's `[jobs]` tables are read from the tree under test, like the workflow. A
pull request that changes the setting therefore takes effect only after it
lands, and cannot get its own proof honored by loosening it. For a merge
commit, a squash merge and a push of one commit, `before` is the pushed
commit's first parent. A push of several commits -- GitHub's merge of a native
stack, which pushes one merge commit per layer, or a rebase merge -- leaves
`before` further down the first-parent chain: the workflow fetches the first
parents down to it, at most 50, and `plan` reads the setting from `before`
itself, which none of the pushed commits wrote. Where `before` is not on that
chain, the pushed commit has no first parent in the checkout, or there is no
usable `before`, as for a new branch, the full gate runs, and every slow job,
since the push's changed files then count as unknown. The summary says why.

Trusting the proof on `main` trusts everyone whose commits get merged. Anyone
who can push can write a `CI-Verified:` line, and every merge method carries
an outside contributor's lines onto `main`: a merge commit carries their
commit, a rebase replays it, and a squash carries its body. A fork's pull
request never counts a proof for its own run, but that does not stop its lines
from arriving with the merge. A public repository with outside contributors
should set `main = "full"`.

## Merging a pull request

**Update the branch only on a conflict.** A branch merges `main` only when its
pull request conflicts with it (`gh pr view <n> --json mergeable` reads
`CONFLICTING`) or when the person asks, never only because `main` moved, and
never by rebase. A branch behind `main` without a conflict is pushed as it is.
`UNKNOWN` means GitHub is still computing the merge: ask again after a few
seconds, until it reads `MERGEABLE` or `CONFLICTING`. A merge of `main` is a
commit: locally it needs the person's request, and online the session's default
covers it ([AGENTS.md](../../AGENTS.md#commits-pushes-and-pull-requests)). Once
merged, while the merge commit is `HEAD` and before any further commit, run
`make merge-guard`: exit 1 names each line the branch added that the merge lost,
and that line is restored before the push.

Run `make merge-method PR=<n>` before every merge, and merge as it prints. Where
it prints `squash`, a pull request nothing builds on, choose "Squash and merge"
in GitHub's interface. Where it prints `merge`, which names its reason (another
open pull request is based on the branch or holds a commit of it, or the pull
request is a stack's layer), choose "Create a merge commit".
With the repository's squash settings, `COMMIT_OR_PR_TITLE` for
the title and `COMMIT_MESSAGES` for the message, the squash message keeps the
branch's commit messages, so a `CI-Verified:` proof in them survives the merge, and `main` gains one commit titled
with the pull request's title, or its one commit's subject, and its number.
A stack's layer is merged with "Create a merge commit" and never squashed.
`make absorb-squash PR=<n>` is for a branch cut from a pull request that was
squashed anyway: it records the squash in the branch, so the branch stops
conflicting with it. `make merge-guard` runs after any merge of `main` into a
branch, under the update rule at the top of this section.

A commit hash a record cites for a squashed, deleted branch resolves
through the pull request's head ref, which GitHub keeps:
`git fetch origin pull/<n>/head`, with `<n>` the number in that title.

## The scheduled runs

Whether a repository has scheduled runs is its own choice, its `schedule`
answer:
`none`, the default, starts none, and then a pull request and the push to `main` check what they
change and a manual run (`workflow_dispatch`, from the Actions tab) checks
everything; `monthly` turns on the monthly full run of `ci.yml` and of the
full-run workflows; `weekly` the weekly run of `ci.yml` and the weekly secret scan of `security.yml` as well. Every
schedule trigger is in its file either way, live or commented out, and
the next update of the repository changes the answer.
The template itself
has none. What follows holds where they are
on.

Where they are on, the scheduled runs are the net under every proof.
`schedule` in `ci.yml` starts two runs on the default branch, and neither
reads a proof. A manual run
(`workflow_dispatch`, from the Actions tab) and a pull request labeled
`ci:full` read none either. A wrong line that let a broken tree through is
then found within about a week, in a week in which `main` moved; while
`dev-image-check` waits for the monthly run, it can take a month to show.

- **The weekly run**, Sundays at 03:17 UTC (`17 3 * * 0`).
  In a week in which `main` moved, meaning its tip was committed under eight
  days before the run (a day of slack for a cron GitHub starts late), it runs
  the full gate and every slow job but the monthly ones, and reads no proof.
  In a quiet week it
  runs no gate step and installs nothing: it starts only the slow jobs
  `.github/ci.toml`'s `[schedule]` lists as `weekly`.
  The `plan` job's summary says whether `main` moved and why the gate ran or
  did not.
- **The monthly run**, on the 1st at 03:17 UTC (`17 3 1 * *`, the cron
  `[schedule]` names as `full`). It runs everything, the full gate and every
  slow job, `dev-image` included, which the weekly run leaves to it.
  `coverage.yml` and `sanitizers.yml` run on this cron line, and a repository
  that moves `[schedule]`'s `full` moves their lines too; the lint contract
  holds them to each other.

A manual run and a pull request labeled `ci:full` are full runs, every job
included. A `ci.toml` without the `[schedule]` table makes both scheduled runs
full runs: that costs more and never checks less. A weekly run that is not
given the run's time, which only a hand-edited workflow can cause, also runs
in full. A repository that wants the weekly full run back moves the full run to
the weekly time. The lines move together: `[schedule]`'s `full` in
`.github/ci.toml`, the matching cron line in `ci.yml`, and, where a
repository has them, the lines of `coverage.yml`, `sanitizers.yml` and
`template-matrix.yml`.
`ci.yml` keeps exactly two cron lines, live or commented out, one equal to
`full`, so move the other one to another time rather than removing it, or two
runs start at the same time.

`ci.yml`'s scheduled runs share a concurrency group of their own, so they
never queue behind a push to `main`, and no push can replace one. On a Sunday
that is the 1st both fire: one runs while the other waits, and GitHub keeps
the pending one. A manual run of `ci.yml` has a group of its own per branch,
so a push cannot replace it while it waits and a manual run on another branch
cannot cancel it.
`coverage.yml` keeps one group per ref, so a manual run of it on `main` can
replace its monthly run while that waits, which is harmless: the manual run
checks the same. `sanitizers.yml` keeps one group per ref too: a manual run of
it with `all` checks what the monthly run does, but one that chooses a single
sanitizer can replace a waiting monthly run on `main`, which then checks only
that one; dispatch a single sanitizer on a branch rather than on `main`.

A quiet week does not rerun a full run that failed: it stays red until
someone fixes it, and the monthly run reruns everything.
A repository chooses its scheduled runs, none by default, and where it has
them `ci.yml` runs on a weekly and a monthly one; the weekly run checks in full only
when `main` moved, and the full-run workflows run on the monthly cron.

GitHub disables the scheduled workflows of a public repository after 60 days
without activity, and does not turn them back on by itself. It may also delay
or drop a scheduled run under load.
After a quiet period, re-enable the
workflow in the Actions tab, or the scheduled net is gone and a repository on
`main = "trust"` has nothing under its proofs.

## The labels

The two CI labels have to exist in the repository before anyone can apply
them, in every repository: GitHub copies a template's files when it creates
a repository from it, never its labels. `make ci-labels` creates or updates both with
`gh label create --force`, so running it again is safe; it needs `gh`
signed in to the repository.

| Label | Effect |
| --- | --- |
| `ci:full` | A draft runs the full gate, any pull request runs every slow job and every check that runs only in a full run, and ignores its proof |
| `ci:self-hosted` | Every job of the pull request runs only on a runner `LINUX_RUNS_ON` names as `self-hosted`, and fails rather than falling back to a GitHub-hosted one ([Runners](#runners)) |
| `ci:self-hosted` | Every job of the pull request runs only on a runner `LINUX_RUNS_ON` names as `self-hosted`, and fails rather than falling back to a GitHub-hosted one ([Runners](#runners)) |
| `ci:gpu` | `cuda-gpu.yml` runs `test_cuda` and the `//libs/gpu` tests on the GPU runners `CUDA_RUNNERS` lists, for a pull request from this repository ([GPU runners](#gpu-runners)) |
| `ci:skip` | No job of `ci.yml` runs on this pull request, and no check that runs only in a full run; `ci:full` beside it changes nothing. Any `[ci_only]` workflow is skipped too, and `security.yml` still runs ([When `ci:skip` is safe](#when-ciskip-is-safe)) |

A person applies them, or an agent following [the change
workflow](../../.agents/skills/change-workflow/SKILL.md) adds or removes
`ci:skip` by what `make ci-covers` says. `pr-labeler.yml` never does: a path
rule that skipped CI would be a way to merge untested.

`make ci-labels` also creates a `ci:<area>` label for every area in
`.github/ci-scopes.toml`, which narrows a ready pull request's gate
([Scoped CI](ci-scopes.md)). A person applies those too; `make ci-areas`
prints the ones a branch's changes fall under.

`make ci-labels` also creates `ignore-for-release`, which keeps a pull
request out of the release notes ([Releases](release.md#the-notes)).

## Runners

Every job but one kind asks for its runner with the same expression, which
`python3 -m tools.ci.workflows check`, in the lint contract, holds every
workflow to:

- **The default.** A job runs on what the repository variable `LINUX_RUNS_ON`
  names, a JSON label list such as `["self-hosted","linux"]`, and on a
  GitHub-hosted `ubuntu-24.04` where the variable is unset. That overflow is
  allowed: in a private repository it is billed per minute, and nothing
  warns about it.
- **Self-hosted only.** A pull request labeled `ci:self-hosted` turns the
  overflow off for its runs: a job then runs only where `LINUX_RUNS_ON` names
  a `self-hosted` runner. Otherwise it fails as its runner is evaluated --
  red at once, before any runner is asked for, with an "Error when
  evaluating 'runs-on'" on the job -- rather than falling back to a paid one.
  A push to `main` and a run by hand carry no label, so they keep the
  overflow.
- **A job no self-hosted machine can run**, a Windows or macOS one, keeps its
  own `runs-on:`, and its `if:` names the label, so the label skips it. So
  do `cuda.yml`'s `build` and `release.yml`'s `cuda-wheel`, which delete the
  hosted image's preinstalled SDKs and install CUDA system-wide, steps that must
  never run on someone's own machine.

A label is read when a run starts, like every CI label: apply
`ci:self-hosted` before the push it should hold ([The labels](#the-labels)).

### GPU runners

The required behavior is specified in
[the tooling-cuda-build-ci spec](../../openspec/specs/tooling-cuda-build-ci/spec.md).

`cuda-gpu.yml`'s `gpu` job runs `//evaluation/performance:test_cuda` and `//libs/gpu:all` on machines
with an NVIDIA GPU that the project registers as its own self-hosted runners.
They are chosen by a repository variable, `CUDA_RUNNERS`, a JSON list of
runner label lists, one entry per machine:

```json
[["self-hosted", "linux", "gpu", "cuda12"], ["self-hosted", "linux", "gpu", "cuda13"]]
```

A runner's labels name its GPU and the CUDA toolkit installed on it, and adding
a machine is registering its runner with its labels and adding its entry. The
variable is separate from `LINUX_RUNS_ON`, which routes every other Linux job:
the lint and the gate must never queue on a GPU machine. The job installs no
package and no toolkit, only the pinned Bazel into its own temporary directory,
and fails when `nvidia-smi` finds no GPU, since the GPU tests skip themselves
without a device. It also sets `LSFM_REQUIRE_CUDA_DEVICE=1`, which makes those
tests fail instead of skip, so a build that sees no usable device (one compiled
for an architecture the card cannot run, say) does not pass for nothing, and
reuses no cached test result, since Bazel does not notice a device that is gone.
It does not run for a pull request labeled `ci:self-hosted`,
as every job with a `runs-on` of its own, because that label's rule is that every
job runs on `LINUX_RUNS_ON`'s runners.

The repository is public, so a self-hosted runner must never run a fork's code:
the job runs only by hand or for a pull request whose head branch is in this
repository and that carries the `ci:gpu` label, which a person applies after
reading the change; it stays in force for the pull request's later pushes, so remove it to stop them. These conditions guard this workflow only: a fork's pull request can bring a workflow of its own that names the runner's labels, so a registered runner also needs the approval setting [below](#setting-up-a-gpu-runner). The label is the one label that does start a run when applied, which is why the job is a workflow of its own: a label event on the CUDA build's workflow would cancel its run in flight and leave a skipped check behind. The runner needs `nvcc` on its `PATH`, and Bazel's output base stays in the runner user's home. Without the variable, or without the label, no job starts.

The `windows` job of the same workflow runs the same tests on Windows machines
the repository variable `CUDA_WINDOWS_RUNNERS` lists, in the same format and
under the same gates. The runner needs Bazelisk, Visual Studio's C++ tools, Git
for Windows (its bash runs the steps), an NVIDIA driver and a CUDA toolkit with
`nvcc` on the `PATH`.

#### Setting up a GPU runner

A machine such as oxygen needs, before its entry goes into `CUDA_RUNNERS`:

- a Linux runner registered for this repository itself, with the labels its entry
  lists, for example `self-hosted`, `linux`, `gpu` and `cuda12`. The repository
  belongs to a personal account, so a runner registered for an organization never
  takes its jobs, and they stay queued;
- the repository's Actions setting "Require approval for all external
  contributors", and no approval for a fork's pull request that a person has not
  read, its workflow files included. GitHub
  [advises against](https://docs.github.com/en/actions/reference/security/secure-use)
  self-hosted runners on a public repository, so prefer a runner that takes one
  job (`--ephemeral`), runs only while it is wanted, and shares no user account
  with anything private;
- a working `nvidia-smi` and `nvcc` on the `PATH` of the runner's own
  environment, which a runner service or container started outside a login
  shell often lacks (`/usr/local/cuda/bin`), and, in a container, access to the
  GPU;
- the C++ toolchain `containers/packages/ubuntu-cpp.txt` lists, since the job
  installs no package;
- a CUDA release that supports the GPU: CUDA 13 no longer supports Pascal
  cards such as the GTX 1060. The hosted build compiles with the release
  `CUDA_VERSION` in `containers/packages/toolchain.env` names; the GPU job does
  not check that a runner's toolkit matches it.

## The dev image

The gate provisions a runner with `tools/dev/install-tools.sh` directly, so
nothing in it builds the image the dev container uses. The `dev-image` job of
`ci.yml` does, whenever a file the image is made from changes ([The slow
jobs](#the-slow-jobs)): it runs `make dev-image-check`, which builds
`containers/dev.Dockerfile` and then checks that it provisions and runs, in
one container: the locked dependency syncs (`make setup-deps`), `make doctor`
to compare the installed tools with the pins, and a smoke run of the fast
checks, `make agents-check lint format-check`, which starts every linter and
formatter the image installs. It does not run the full gate again: the proof
or the gate job runs that on the same tree, and repeating it in a cold image,
every C++ test and the whole-tree clang-tidy included, took an hour or more
on a self-hosted runner while adding nothing only the image could show.

`tools/dev/dev-image-check.sh` runs in a throwaway copy of the staged tree,
never the live checkout, so a local run never touches the host's
environments: the inner `make setup-deps` rewrites `.venv` and `node_modules`
with paths that exist only in the container.
It clones the repository, applies
the staged diff, and fails if the copy's tree differs from the index, so the
tree it checks is the tree a proof records.
It removes the copy and the image,
pass or fail.
Stage the work first, as `make ci-verify` asks, because only the
staged files are in the copy.

The container runs as the caller's uid with a scratch `HOME`, because that uid
owns the checkout it mounts. `.dockerignore` limits the build context to the
two files the Dockerfile copies. `tools/quality/lint_contract_test.sh` holds
the job's paths in `.github/ci.toml` to those inputs, and holds every apt
package `tools/dev/bootstrap.sh` installs to the Dockerfile's list, so a
native host never has a package the dev container lacks.
The image check is a make target a proof can cover.

## A repository without a Makefile

The gate and its plan name targets in the template's spelling -- `lint-py`,
`typecheck-cpp`, `test-cpp` -- and by default each runs as `make <target>`,
with `make -s ci-steps` listing each step's targets. A repository that runs
everything through Bazel need not keep a Makefile for that. It sets, in
`.github/ci.toml`:

```toml
[gate]
runner = "commands"

[gate.steps]
agents = ["agents-check"]
lint = ["lint-py", "lint-cpp"]
format = ["format-check-cpp"]
typecheck = ["typecheck-cpp", "doc-check-cpp"]
test = ["test-py", "test-cpp"]
build = ["build-cpp"]
```

and maps every target those lists name in `.agents/project.toml`'s
`[commands.make]` table, the same table the skills read, for example
`test-cpp = "bazel test {BAZEL_FLAGS:} //..."`.
A new repository gets both from `init --build bazel`, which leaves out the
`make` module: it writes the template's mapping of every target its
selection has, and the gate steps its Makefile would have printed.
`lint-shell` reads its scripts from `tools/quality/shell-scripts.txt`, with
or without a Makefile, and the setup action, the cloud-session setup, the
bootstrap script, the dev container and the dev image check run every target
through `python3 -m tools.ci.targets run`, so they work either way.
The targets of `.github/ci-scopes.toml`'s areas need a mapping too.
`tools/ci/targets.py` then runs each target as its mapped command, under
bash, in the plan job's step list and in every gate step and slow job of
`ci.yml`, and in `coverage.yml` and `sanitizers.yml` where the repository has
them.
A local proof's run goes through it as well, and asks
`tools/dev/check-available.sh --target <target> '<mapped command>'` whether
a target can run here, so `tools/dev/check-requirements.txt` still names
what each target needs beyond bash and what setup installs.
A target the table does not map fails the run by name rather than passing
unchecked.
`.agents/project.toml` and `[gate.steps]` are then what CI runs: a check is
changed there, not in a Makefile the repository may still keep, which the gate
no longer reads. Because the table decides what every check runs, the
repository lists `.agents/project.toml` in `[narrow] widen` and in
`.github/ci-scopes.toml`'s `[widen] paths`, so a change to it runs the full
gate.

A variable CI hands a target, such as `CHANGED_FILES` for the narrowed
linters, reaches the mapped command's environment, and fills a
`{CHANGED_FILES}` or `{CHANGED_FILES:}` placeholder where the mapping names
one, so a Bazel lint target can narrow to the changed files as make's does.
The targets that narrow are the ones the Makefile narrows: `lint-py`,
`lint-shell`, `lint-yaml`, `lint-spell`, `lint-cpp`, `typecheck-cpp` and
`test-cpp`, the list `tools/ci/evidence.py` keeps as `NARROWED`. A mapping
of one of them that never reads `CHANGED_FILES` still passes, but checks the
whole tree on every pull request, so map each to a command that narrows when
the variable is set and checks everything when it is empty:

```toml
lint-py = '''if [ -n "{CHANGED_FILES:}" ]; then uv run python -m tools.ci.changed run py; else uv run ruff check --force-exclude .; fi'''
typecheck-cpp = "uv run python -m tools.cpp.clang_tidy {BAZEL_FLAGS:}"
```

`tools/ci/changed.py` narrows the linters, and `tools/cpp/clang_tidy.py` and
`tools/cpp/affected.py` read the variable themselves, whichever runner calls
them.
Everything else works as it does with make.

## The setup action

`.github/actions/setup` installs the pinned toolchain with
`tools/dev/install-tools.sh` -- the same installer the development image
and a native host use -- and then runs the locked dependency syncs,
`make setup-deps`: the dependency half of `make setup`, so every environment
the repository's modules install. It reads every version and checksum from
`containers/packages/toolchain.env` at run time, so it carries no copy of a
pin. `tools/quality/lint_contract_test.sh` fails on a version literal in the
action or in a workflow, and on a gate that provisions other than through
the action.

`make setup` also runs `make bindings-env`, a Bazel build of the C++
bindings copied where the `.venv` imports them, and `setup-deps` leaves it
out: a job that tests no Python builds no C++. `make test-py` and
`make typecheck-py` run it themselves, so the gate's `Tests` and `Types`
steps still see the current C++.
`make bindings-env` makes every extension importable from the uv environment.

The OpenSpec schema contract skips itself where the CLI is not installed,
so a contributor without Node can still run `make check`. The gate sets
`LINEEXTRACTION_REQUIRE_OPENSPEC=1`, which turns that skip into a failure: CI
never passes on a contract it did not run.



For the C++ stack it installs the Ubuntu packages
`containers/packages/ubuntu-cpp.txt` lists -- the compilers, clang-format,
clang-tidy and gdb, the same list the image and a native host install -- and
caches Bazel's repository and disk caches with `bazel-contrib/setup-bazel`,
writing them from `main` only. The Bazel that runs is still the pinned one
the installer put on `PATH`. The action selects Bazel's `ci` configuration
through the runner's `~/.bazelrc`: warnings are errors, and
`--lockfile_mode=error` fails a dependency change that did not commit its
`MODULE.bazel.lock`.

Third-party actions are pinned by commit SHA, with the release they
correspond to in a comment beside it.

`make lint` runs actionlint over the workflows (`make lint-actions`), so a
broken workflow fails the gate rather than only the pre-commit hook.

## Security

`security.yml` runs on every pull request, on every push to `main`, and on
manual dispatch; nothing is scheduled:

- `secrets` runs gitleaks from its image, pinned by digest, over every
  commit a pull request brings, a branch merged into it included, and over
  the full history on `main` and on dispatch, so a manual run carries a rule
  update in the scanner to commits nobody is pushing to. Findings are redacted and stay in the job log. It needs Docker on the
  runner and no license key, which `gitleaks-action` requires for a
  repository an organization owns.
- `dependency-review` checks the dependencies a pull request adds or
  changes, and fails on a known vulnerability of high severity or above. It
  needs GitHub's dependency graph, which a private repository has only with
  GitHub Advanced Security, so it runs on public repositories alone.

## The pull request labeler

`pr-labeler.yml` applies labels from a pull request's branch name and the
paths it changes, as `.github/pr_labeler_config.yml` lists them: `bugfix`,
`feature` and `maintenance` from the branch prefix, and `ci_cd`,
`documentation`, `agent-tooling`, `toolchain` and one label per stack from
the paths. It runs on `pull_request_target`, as `main` has the workflow,
and checks nothing out, so a pull request's own code never runs with its
token.
