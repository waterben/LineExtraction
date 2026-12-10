---
name: troubleshooting
description: "Diagnose and fix the failures that recur in this repository. Use when: make agents-check fails on a stale .claude tree, a lockfile disagrees with its manifest, the type checker rejects an untyped value at a module boundary, a linter passes but checked nothing, a golden or fixture test fails after something rewrote a recorded file, CI fails on format-check, or the disk fills up."
metadata:
  module: agents
---

# Troubleshooting

Symptom first. Every entry here is a failure with a cause specific to this
repository. For an unfamiliar failure with no known pattern, switch to
`.agents/skills/systematic-debugging/SKILL.md` rather than guessing, and when a
new failure starts recurring, add it here rather than starting a second list.

## `make agents-check` fails after a skill edit

`.claude/` is generated from `.agents/skills/` by
`tools/agents/generate-claude-adapters.sh`, and the check asserts the committed
adapters reproduce byte-for-byte. Editing a skill without regenerating leaves
the two trees disagreeing, and Claude Code then answers with stale
instructions.

```bash
make agents        # regenerate
make agents-check  # then verify
```

Never fix this by hand-editing `.claude/`: a file under `.claude/skills/` that
is not a one-line pointer is itself the failure. The same check enforces the
frontmatter contract, so a `name` that does not equal its directory, a missing
`description`, or a sibling reference file linked as anything other than
`../../../.agents/skills/<skill>/<file>.md` fails here too. So does a stale
`ANTHROPIC_DEFAULT_OPUS_MODEL`, `_SONNET_MODEL` or `_HAIKU_MODEL` key under
`env` in `.claude/settings.json` -- after an `avoid` edit in
`.agents/models.toml`, or a hand edit of the key: the line names the file and
the key, and `make agents` rewrites it. A `warning:` line about
`.claude/settings.local.json` or your user settings overriding a pin does not
fail the check.

## A lockfile disagrees with its manifest

Every dependency set is resolved once, into a committed lockfile, and CI
installs from the lockfile only. A manifest edit that does not update its lock
fails the moment anything installs from it. Update the lock on purpose, in the
same change as the manifest edit, and commit both.

Do not work around a frozen-lockfile failure by dropping the flag that makes
the install refuse to rewrite the lock -- from the Makefile or from CI. That
turns a loud divergence into an unpinned install.

### `uv.lock` disagrees with `pyproject.toml`

`uv.lock` is the only resolution input CI reads -- there is no second
`requirements.in`.

```bash
uv lock        # re-resolve after editing pyproject.toml
make setup-py  # uv sync --all-groups, from the lock
```


### `MODULE.bazel.lock` is out of date

CI runs Bazel with `--lockfile_mode=error` (`.bazelrc`'s `ci`
configuration), so a `MODULE.bazel` edit without a refreshed lock fails there
with `MODULE.bazel.lock is no longer up-to-date`, even though the same build
passes locally, where Bazel updates the lock silently. Refresh it on purpose
and commit it with the `MODULE.bazel` change:

```bash
bazel mod deps --lockfile_mode=update
git diff --stat MODULE.bazel.lock
```

A lock that changes when `MODULE.bazel` did not usually means a different
Bazel: the one that counts is `containers/packages/toolchain.env`'s
`BAZEL_VERSION`, which `.bazelversion` copies, and `make doctor` names the
one on `PATH`.

## mypy rejects an untyped dict crossing a module boundary

mypy runs `strict` with `warn_unreachable` and the `redundant-expr`,
`truthy-bool` and `ignore-without-code` error codes enabled, aimed at exactly
this defect: parsed input handed onward as a bare `dict`, losing every
guarantee the parser established.

The fix is a typed structure at the boundary -- a pydantic model, a dataclass
or a `TypedDict`. Not `Any`, not a cast, not a `# type: ignore`;
`ignore-without-code` makes a bare ignore an error in its own right, and an
ignore with a code is still something you have to justify in the change.

```bash
make typecheck   # includes uv run mypy python tools
```

## ruff passes but checked nothing

`.ruff.toml` anchors the generic directory names that are also legitimate
repository paths with a leading `/` -- `/build`, `/dist`, `/venv`,
`/site-packages`. Unanchored, `venv` matches **any** directory of that name at
any depth, silently hiding files from both `ruff check` and
`ruff format --check`. If a file you expect to be linted is not, look for an
ancestor directory whose name collides with an entry in that list, and anchor
the entry rather than renaming your tree.

The mirror-image mistake is `--force-exclude`: ruff applies its excludes to
files it discovers, not to a path you name on the command line, so without the
flag an explicit path under an excluded directory gets reformatted. See
`.agents/skills/formatting/SKILL.md`.

## clang-tidy fails with "is in no compile action"

`make typecheck-cpp` analyzes every `.cpp` under the C++ roots
(`tools/cpp/roots.txt`) and checks that each one is in the compile database
Bazel's own actions produce. A file no
target compiles fails as `FAIL: <path> is in no compile action; no target
builds it` instead of passing unread. The file is outside every glob in
`tools/bazel/cc.bzl` -- not under `src/`, not a `test/*_test.cpp`, not a
`bench/*_benchmark.cpp` -- and no `srcs` names it. Move it, rename it, name
it in a target's `srcs`, or delete it if it is dead. A vendored library's
sources are not this repository's to analyze: keep them outside the roots,
or list them in `tools/quality/format-exclusions.txt`. A header is analyzed
through the sources that include it, so a header nothing includes is never
analyzed; give it a test that includes it. With `CHANGED_FILES` set, as in
CI and `make ci-verify`, only the changed sources are checked for this, and
only the units the change reaches are analyzed; run
`uv run python -m tools.cpp.clang_tidy --files <path>...` to analyze what one
file reaches.

Any other finding is a defect to fix: `WarningsAsErrors: '*'` is meant.
Suppress one only with a named `NOLINT` and its reason, as
`.agents/skills/cpp-governance/SKILL.md` says.

## A sanitizer reports a finding

A report from `make sanitize-cpp` is a real defect: every package under the
C++ roots is clean under AddressSanitizer and UndefinedBehaviorSanitizer,
and the local run before a C++ push is the gate, since CI runs the sanitizers
only in a full run. Read the first report from the top, fix the cause, and never
add a suppression or a `no_sanitize` attribute to get a run green; see
`.agents/skills/sanitizers/SKILL.md`. A finding only with every feature flag
on comes from a path a flag switches, and reproduces with the same flags:
`make sanitize-cpp-asan`, the run that skill names before a push.

## `make format-check-cpp` disagrees with the editor

Every clang-format version formats some construct differently. The one the
gate and CI run is the one `uv.lock` pins, LLVM 18.1.3, through
`uv run clang-format`, so a machine whose distribution ships a newer one, or
an editor extension that bundles one, reformats files the gate then rejects,
or the reverse. Point the editor at `.venv/bin/clang-format`, which
`make setup` installs, then run `make format-cpp`.

## What a cloud session cannot run

A Claude Code cloud session reads Bazel's `online` configuration, which
`tools/dev/online-session-setup.sh` selects, so the registry is fetched
through its GitHub copy. The same setup then runs `make prefetch-cpp`: the
session's proxy refuses GitHub source archives, so the target rebuilds each
refused one from a clone with `git archive` and `gzip -cn`, and caches it
only when its sha256 matches the integrity Bazel records. With that done, the
fetch of `google_benchmark` no longer fails, so the targets that failed at
it -- `make build-cpp`, `make test-cpp`, `make sanitize-cpp`,
`make bench-cpp` and the commands that build `//...` or a C++ root -- get
past it. The same setup also installs the packages of
`containers/packages/ubuntu-cpp.txt` that `dpkg-query` reports missing, and
runs `apt-get update` only when one is. `make typecheck-cpp` needs
`clang-tidy` on the `PATH`, which comes from that list, not from
`tools/dev/install-tools.sh`, so it is there once that install has
succeeded; a failed install is printed in the setup's output, and
`make typecheck-cpp` then does not run. The prefetch and the package install
have not yet been run in a real cloud session, so none of this is confirmed
there.
The same holds for pybind11: its fetch no longer fails, so the bindings in
each package's `python/` can build.

This still does not reach everything:

- **Coverage.** `bazel coverage` downloads its coverage tool from
  `mirror.bazel.build`, which the session's proxy refuses, so
  `make coverage-cpp` cannot run there.

When the prefetch fails, the setup says so and carries on; the targets that
need a GitHub source archive then fail at the fetch. Rerun
`make prefetch-cpp` and read which repository it names. A hash mismatch
means that archive did not reproduce from its clone, which no rerun fixes:
build and test the targets that do not depend on it by name,
`bazel test //<root>/<pkg>:test/<name>_test`, and say so in the report. Leave
the rest of the tests to CI's gate. CI runs the sanitizers only in a full run,
so `make sanitize-cpp` has no fallback here: report it as not run.

Say in the report which checks ran -- and that coverage, which runs only in a
full run, did not run at all; pending CI is not a pass.

## A golden or fixture test fails and a recorded file is dirty

```bash
git status --short
git diff --stat -- <the fixture or golden directory>
```

A recorded fixture or a byte-exact golden is compared as it stands, and may
look untidy on purpose -- a missing final newline, trailing whitespace, an
odd delimiter. A formatter, an editor's format-on-save, a
trailing-whitespace pass or a hand edit that normalized line endings breaks
the comparison without touching a line of code.

```bash
git checkout -- <the rewritten path>   # restore, then find what rewrote it
```

`tools/quality/format-exclusions.txt` keeps every tool off these paths, but an
agent editing a file directly bypasses all of it. If the diff turns out to be
real and intended, that is a contract change and has to be reported as one --
never a test adjusted to match.

## CI fails on format-check or lint

Run the gate locally before assuming CI is wrong; it is the same command.

```bash
make format-check
make lint
make check        # the whole gate, as CI runs it
```

## Stale caches and a full disk

`make clean` removes the local tool caches and build output. Nothing here
caches across a checkout, so a stale cache is rarely the real cause -- a full
disk often is. Each worktree carries its own installed dependencies, and
several at once stop every build on the machine. Remove a worktree once its
work is merged, and remove the containers and volumes an end-to-end run
created. Remove only what you created.

Bazel adds the largest of these: every checkout and worktree gets an
output base of its own, outside the tree and often gigabytes. Run `bazel clean --expunge` in a worktree before removing
it; `make clean` runs only `bazel clean`, which keeps the fetched
dependencies.
