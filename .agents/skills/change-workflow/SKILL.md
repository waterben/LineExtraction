---
name: change-workflow
description: "The loop for an ordinary change in this repository: inspect, change, validate, commit, push, merge. Use when: implementing a change, preparing a pull request, submitting or updating a stack, deciding what to run before committing, working in an online session, touching a golden or recorded fixture, changing a dependency or the toolchain, or editing a skill under .agents/skills."
metadata:
  module: agents
---

# Change workflow

The loop an agent follows for an ordinary change here, from first look to
merge. It does not replace `code-review` or the OpenSpec skills -- use
those for a structured review, or for planned work through an OpenSpec
change. This is what happens in between.

## 1. Before changing anything

Inspect the current tree before proposing paths or commands. Parts of the
layout a document describes may not exist yet. Read `AGENTS.md`'s
"Repository purpose" and "Constraints" first: the domain facts that change
how you work here are stated there, not in this skill.

## 2. While changing

American English, and deliberate, reviewable edits. Three rules carry most of
the weight here:

- **A recorded fixture or golden is a contract, not a file to tidy.** Tests
  compare such files byte-exactly, and some may deliberately look untidy --
  a missing final newline, a trailing delimiter. Never reformat or "clean
  up" a path `tools/quality/format-exclusions.txt` names. A behavior change
  that moves a golden re-baselines it in its own change, with the diff
  explained -- never as a side effect of another change.
- **An adapter may not rename or reinterpret a quantity.** A boundary over
  an external tool, service or format returns what that dependency
  produced, under names that mean what they say. Writing one measure into a
  field named for another is the kind of bug that passes every test and
  silently changes every result downstream.
- **A derived file is generated and checked, never hand-edited.** `.claude/`
  comes from `.agents/skills/` through `make agents`, and any other
  generated copy comes from its single source. Edit the source and
  regenerate.

## 3. Validating

```bash
make lint               # every linter
make test               # every suite and contract check
make check              # the baseline: lint, format, types, tests -- what CI runs
```

Run the smallest command that covers the change and its direct consumers,
and record what it ran. CI's `gate` job runs `make check` on every push of a
ready pull request.
The steps a valid local proof covers are skipped
(`docs/development/ci.md`, "Proving a local run").
A pull request's lint
reads only the files it changes (`docs/development/ci.md`, "Narrowed lint") --
a draft runs only lint and formatting unless it is labeled `ci:full` -- so run
it locally only for a cause:

- a focused check fails;
- the change touches paths outside its planned `Change:` lines (the
  change's own planning files aside);
- the recorded evidence cannot support the claim being made;
- the person asks.

Name what you left to CI in the report; pending CI is not a pass. Read what a
command actually covered, not only its exit code: `make check` runs lint,
format, types, every language suite and the repository's `*-check` targets,
and nothing it does not name -- a suite kept outside it is run by name.

A ready pull request labeled `ci:<area>` runs a narrowed gate: that area's
checks and those of the areas its changed files fall under
(`docs/development/ci-scopes.md`). A narrowed pass is
not a `make check` pass; say which areas it covered. The push to `main`
runs the full gate, less what a proof for exactly the merged tree covers, when
`.github/ci.toml` trusts it.

### Area specifics

- **Python** -- `uv run pytest <path>` or `uv run pytest -k <name>` while
  iterating, plus `make lint-py` and `make typecheck-py` when the change touches
  code or types; `make test-py` when the change reaches beyond the tests it
  names.
- **C++** -- `bazel test //<root>/<pkg>:test/<name>_test` while iterating,
  plus `make format-check-cpp` and `make typecheck-cpp` (clang-tidy) when the
  change touches code; `make test-cpp` when it reaches beyond the tests it
  names, `make lint-cpp` when it touches a Bazel file, and
  `make coverage-cpp` when it changes what the tests reach. The sanitizers
  are not run before a push by default: each is a full rebuild of every
  package, and `memory-checks.yml` checks a ready pull request that changes
  the C++ code under both, as a full run does. Run `make sanitize-cpp-asan` and
  `make sanitize-cpp-ubsan` only for a cause the `sanitizers` skill names. A
  new package needs its floor in `tools/cpp/coverage-floors.txt`.
- **Skills under `.agents/skills/`** -- run `make agents` first, then
  `make agents-check`. The check asserts the committed adapters reproduce
  byte-for-byte and fails on a stale tree.
- **Shell, YAML and workflows** -- `make lint-shell`, `make lint-yaml`,
  `make lint-actions`.
- **OpenSpec changes and specs** -- `make openspec-validate` and
  `make task-format-check`.
- **ADRs and `ARCHITECTURE.md` files** -- `make adr-check`,
  `make architecture-check`.

### Heavy checks

A check that costs more than it is worth on every push -- a long suite --
runs here when this machine can run it. First ask whether it can:
`tools/dev/check-available.sh '<command>'` exits 0 when the command can run
here, and 77 with the reason on stderr when it cannot, without running it.
Where it can, run it locally and record the result. Where it cannot, do not
start the run in CI. Propose the exact command to the person and say what it
costs: the workflows and jobs it starts, and roughly how long each takes. A
manual run is `gh workflow run <workflow> --ref <branch>`, with the
workflow's inputs as `-f <name>=<value>`. A pull request's `ci:full` label
starts nothing when it is added: from the next push on, until it is removed,
every push runs every step of `ci.yml`, every slow job and every full-run
workflow, whatever a local run already checked. Who may start such a run, a
manual one or one the label asks for, is stated in
`AGENTS.md#commits-pushes-and-pull-requests`.
In a C++ repository the heavy check is the sanitizer run, which no push
needs by default: CI checks a ready C++ pull request under both sanitizers. When a change has
a cause for one before its push (the `sanitizers` skill),
`make sanitize-cpp-asan` and `make sanitize-cpp-ubsan` run the suites under
AddressSanitizer and UndefinedBehaviorSanitizer here. When the machine cannot,
propose `gh workflow run sanitizers.yml --ref <branch> -f sanitizer=all`
instead; it starts the `cpp` job of `sanitizers.yml`, which runs both,
roughly 20 to 30 billed minutes.

## 4. The loop, in order

1. Validate the working tree -- fast feedback, dirty is fine.
2. **Ask for the commit.** Online, on the session's own branch, commit
   without asking, as often as the work calls for, unless the user said not
   to -- see the online default in `AGENTS.md#commits-pushes-and-pull-requests`.
3. **Ask for the push.** Online, on the session's own branch, push without
   asking unless the user said not to. Once the branch has an open pull
   request every push triggers its checks, so push at a natural boundary
   rather than after every commit.
   Before a push to a branch that has, or is
   about to get, an open pull request, prove it (the next step).
   Skip that step only when the person asks for CI to test the pull request.
   - **Prove it, in order.** First run `git fetch origin main`, so the
     verdict's base, the local `origin/main`, is the `main` GitHub will merge
     with. When the fetch shows `main` has moved past the branch, the branch
     is behind and the verdict says so (not safe). A branch merges `main` only
     when its pull request conflicts with `main` (the update rule after step
     4), or the person asks, and never rebases; a branch behind `main` without
     a conflict is pushed as
     it is. Its proof is then not safe for `ci:skip`, so CI tests GitHub's merge
     of the branch with `main`. Two routes carry the proof in the
     pushed commit. To commit with it, stage the work, run `make ci-verify`, then
     commit the staged index with the trailer (`line=$(python3 -m
     tools.ci.evidence trailer) && git commit --trailer "$line"`). For work
     already committed (step 2 above), run `make ci-verify` on the clean
     branch, then `make ci-record`, which writes the line onto `HEAD` while
     no remote branch holds it and makes one empty commit once one does.
     A branch that may be rebased, such as a layer of a native stack, never
     relies on that empty commit, because GitHub's rebase drops it with its
     proof: commit with the trailer, or run `make ci-record` before the first
     push of the commit it proves. Then run
     `make ci-covers`: exit 0 means `ci:skip` is safe, so add the label;
     any other exit means it is not, so remove the label before the push.
     Then push. The commit and the push keep their own consent, as above;
     the proof never widens it. Locally, when the commit that carries the
     proof was not requested, ask for it; without it, push only with
     `ci:skip` removed. Adding or removing the label on the session's own
     pull request follows the same consent as updating it.
   - **The label.** On an open pull request, `gh pr edit <n> --add-label
     ci:skip` or `gh pr edit <n> --remove-label ci:skip`; when opening one,
     `gh pr create --label ci:skip`. A label read when a run starts is what
     counts, which is why it comes off before a push the proof does not
     cover. A label added at `gh pr create` can miss the `opened` run, which
     then costs only `plan` and a gate whose steps the proof skips: nothing
     is cancelled or reopened.
   - **The body.** The pull request's body quotes what the verdict left to
     CI. A cloud session that cannot run a toolchain gets "not safe" from
     `make ci-covers` and leaves the label off.
   - `docs/development/ci.md`, "When `ci:skip` is safe", says what the
     verdict checks.
4. **Ask before opening a pull request, and again before merging.** Neither is
   covered by the online default.

**Update the branch only on a conflict.** A branch merges `main` only when its
pull request conflicts with `main` (`gh pr view <n> --json mergeable` reads
`CONFLICTING`), or when the person asks, and never only because `main` moved;
it never rebases. A branch behind `main` without a conflict is pushed as it is.
`UNKNOWN` means GitHub is still computing the merge: ask again after a few
seconds, until `mergeable` reads `MERGEABLE` or `CONFLICTING`. The merge of
`main` is a commit: locally it needs the person's request, and online the
session's default covers it, as `AGENTS.md#commits-pushes-and-pull-requests`
says. Once merged, and while the merge commit is still `HEAD` and before any
further commit, run `make merge-guard`. Exit 1 names each line the branch added
that the merge lost: treat it as a lost line to restore, and push only once
none is lost.

## Running tasks

An OpenSpec change writes its work as tasks in the shared task format
(`docs/development/task-format.md`). An implement run -- `openspec-apply` on a
change -- works through them one at a time with
[the task loop](../../../.agents/skills/change-workflow/references/task-loop.md):
red, green, tick, stage, a fresh-context review against
[this brief](../../../.agents/skills/change-workflow/references/task-review.md),
the fixes it asked for, and one commit of the scope with its fixes and records,
after its review where the cadence has one -- a task under `per-task`, a work
package otherwise -- then the next. Before the
first task the entry skill resolves the run's cadence and its autonomy level
from the change, a session preference or its own flag: the cadence says how
often the loop reviews, and the level how far it goes before it stops for a
person, from `supervised`, which stops on every judgment, to `unattended`,
which decides what it can, records each decision for review and parks a work
package it cannot finish. A fixed set of hard stops ends any run whatever its
level, unless the change's resolved grants -- its `grants:` line, else its
workflow's -- accepted its class in advance, and the standing answer
`run.scope-overflow` answers a scope decision about work beyond the promise
from `unattended` up; see [the loop](../../../.agents/skills/change-workflow/references/task-loop.md#standing-answers)
for exactly when and what it reports. Its steps run on the models the change's model
profile names -- its own `profile:` line, else the person's `.agents/models.local.toml`,
else the registry's default; every step that reads the change resolves on
it, so a change that needs a heavier model says so once; see
[the models](../../../.agents/skills/change-workflow/references/task-loop.md#the-models).
This replaces
steps 1-2 of the ordinary loop above for the tasks it covers, locally as well
as online -- a run always commits its tasks. Step 3 onward is unchanged:
locally the push is still its own request; online it is covered by the
session's default, and the pull request and the merge are not -- outside a
`full-unattended` run, online from any source and locally where its start
names it, whose start covers its push and its pull request (the
full-unattended exception in `AGENTS.md#commits-pushes-and-pull-requests`).

## 5. After a merge

**Before merging, land the planning material's tracked half and retire the
rest.** Drafts and coordination notes stay in the gitignored
`docs/untracked/`, and nothing that survives the merge cites them.
An OpenSpec change is archived with `openspec-archive` --
`openspec-verify` cleared first, no CRITICAL, every task ticked -- which
merges its spec into `openspec/specs/` and moves the change folder to
`openspec/changes/archive/`, the tracked record of past changes; the result
is committed like any other change, on request locally -- or, locally, under an
`archive.commit` answer of `commit` in the preferences file -- and without asking
online.
Locally, a ticked task
is not a request to commit it: that still needs its own request, outside an
implement run's own exception.

**When the change changed real behavior, the affected tracked document under
`docs/` moves in the same change.** Recording an outcome only in a change
folder loses it at merge time.

**Ask before merging, in that same turn, every time** -- see
`AGENTS.md#commits-pushes-and-pull-requests`. Once merged, watch CI on
`main`: a failure there is a finding on `main`, fixed on `main`.

**How to merge, once asked:** before every merge run
`make merge-method PR=<n>`, and merge as it prints. Where it prints `squash`,
a pull request nothing builds on merges by squash, `gh pr merge --squash`, so
`main` gains one commit titled with the pull request's title, or its one
commit's subject, and `(#<n>)`. With the repository's squash settings,
`COMMIT_OR_PR_TITLE` for the title and `COMMIT_MESSAGES` for the message, the
squash message keeps the branch's commit messages. Where it prints `merge`, the
reason it names applies (a stack's layer, or another open pull request builds
on the branch), and the merge is `gh pr merge --merge`, by merge commit.
A `CI-Verified` proof in the branch's commits still reaches the gate on `main`
either way: a squash keeps it in the squash message under `COMMIT_MESSAGES`, and
a merge commit keeps the branch's commits themselves.
A merge still needs its
own request: this says how, never that an agent may.
A commit hash a record cites outlives a squash and the deleted branch
through the pull request's head ref, which GitHub keeps:
`git fetch origin pull/<n>/head`, with `<n>` the number in the squash
commit's title.

A branch cut from a pull request that was squashed anyway runs
`make absorb-squash PR=<n>` on a request to update it (a request to update the
branch covers it). That records the squash in the branch, so it stops
conflicting with it; if the branch still conflicts with `main`, merge `main`
and run `make merge-guard` after that merge, as the update rule after step 4 says.
A stack's layer merges with a merge commit and is never squashed, as
the stack section below says.

## Submitting a stack

A change whose run outgrew one pull request carries cuts in its
`stack.md`, one per layer (see
[the task loop](../../../.agents/skills/change-workflow/references/task-loop.md)).
Those cuts are submitted as one
native GitHub stack of pull requests -- and only then, since a cut is still
editable while no layer branch exists.

Submit only where the person asks for it, as opening any pull request
needs its own request, or where a `full-unattended` run reaches its end
with no open decision, whose start is that request. Submit only once the
change has no open decision and `openspec-verify` has run on its `HEAD` --
after `openspec-walkthrough` and the verify that follows it where the run
left decisions -- and before the archive. The order is that way for two
reasons: a cut a walkthrough changed can still be edited or removed
because no layer branch exists before submission, and the archive must not
run while `stack layers` still needs the change folder and its `stack.md`.
A partly merged stack leaves its `decisions.md` entries `open` on `main`
until the top layer lands with the archive.

To submit:

```bash
uv run python -m tools.planning.stack layers openspec/changes/<name> --head <branch>
```

Create a `stack/<change>/L<n>` branch at the commit each row but the last
names -- the last row is the change branch.
Give every layer its proof before anything is pushed: `make ci-verify` on
the layer's checkout, then `make ci-record`, which writes the proof onto the
layer's own last commit while no remote branch holds it. A layer below
another is rebased by GitHub when the stack merges, and that rebase drops
an empty commit with the proof it carried; a proof on a commit with content
survives it, because the rebase keeps every message and, where the base did
not move, the tree. Each layer needs its own proof, or marking it ready
runs the full gate.

Then register the stack as one native GitHub stack, bottom to top, which
pushes the branches and opens the missing pull requests base-chained:

```bash
gh stack link --base main stack/<change>/L1 stack/<change>/L2 <change-branch>
```

The pull requests open as drafts. Add each one's CI labels while it is a
draft
-- `ci:skip` where `make ci-covers` exits 0 on that layer
and otherwise the `ci:<area>` labels `make ci-areas` names
--
and only then mark the layers ready, lowest first (`gh pr ready <n>`), so
the run that `ready_for_review` starts reads the labels. Each body names its
place in the stack and the pull request below it.

`gh stack` is the `github/gh-stack` extension of `gh` 2.90 or later. A
cloud session whose `gh` is limited to the REST API has neither, so it runs
these commands through a session on a machine that has them, one whose
load is low, and never opens the layers as plain base-chained pull requests
instead. Where no such machine answers, stop there, say which branches
exist, report which branches were pushed, and say the stack waits for one. Where a push
of a layer branch is refused, stop the same way: never retry on another
branch name and never push the layers another way.

Updating a stack is the person's request too, and one that names it:
commit the fix on the lowest unmerged layer it belongs to, give that layer
its proof again, then `gh stack rebase` to carry every layer above it onto
the new commit and `gh stack push`, which pushes the stack's own branches
with `--force-with-lease`. `gh stack sync` brings the unmerged layers up to
`main` the same way once `main` moved.
A layer pushed before its proof was written takes it with
`make ci-record AMEND=1`, then `gh stack push`.
That
lease-guarded push of the stack's own branches is the only force push a
stack allows; never rebase or force push any other branch. A layer's cover
lapses once its pull request is merged or closed.

The layers merge bottom-up, with merge commits and never squashed, and
merging any layer's pull request needs its own request. `gh stack merge
<top pull request> --merge` merges every layer up to it at once; from a
cloud session, `gh api -X PUT repos/<owner>/<repo>/pulls/<top>/merge-async
-f merge_method=merge` does the same, where the plain merge endpoint
refuses a stacked pull request. GitHub rebases the layers onto `main` as it
merges them, so `main` holds a proven layer's tree only where `main` did
not move during the merge; the push to `main` then skips what the top
layer's proof covers.

The archive happens on the top layer, once every lower layer's pull
request has merged, after a second `openspec-verify` on that layer's
`HEAD`: the merges that bring `main` and the lower layers in move the
`HEAD` the first verify named, and the archive refuses a verification of
an older commit.

## A full-unattended run

A change whose autonomy resolves to `full-unattended` carries its own
end: once the task loop has finished and `openspec-verify` is clean, the
run archives the change, pushes the session's branch, opens its pull
request or submits its stack, and drives that pull request's CI to green.
It runs online from any source and locally only where its start names it,
under the full-unattended exception `AGENTS.md#commits-pushes-and-pull-requests` states, and it never
merges.
[A full-unattended run after verify](../../../.agents/skills/change-workflow/references/full-unattended.md)
is that end in full, including where the run opens no pull request at
all.

## The consent rules

When an agent may commit, push, or open or merge a pull request is stated
once, in `AGENTS.md#commits-pushes-and-pull-requests`: the local rule, and
the online-session default with its limits. Read it there. This skill
restates none of it: every step above that commits, pushes, opens a pull
request or merges asks or goes ahead as that section says.

The same section states a stack's own branches, which a request to submit
or update a stack covers, and the three named exceptions to the local
rule: the implement loop's, a `commit` standing answer's and a
`full-unattended` run's.

## Toolchain and dependency changes

- **A toolchain change lands in its manifest, its lockfile and the
  `Makefile` together**, and a tool version moves in
  `containers/packages/toolchain.env`, the one file the development
  container, the host bootstrap and CI read their pins from (`make doctor`
  reports what is installed against it). Run `make check` in full after one: a
  toolchain change is one such case of the recorded evidence not supporting
  the claim, since every earlier check ran on the old toolchain.
  For Python the manifest and lockfile are `pyproject.toml` and `uv.lock`.
  For C++ they are `MODULE.bazel` and `MODULE.bazel.lock`, refreshed with
  `bazel mod deps --lockfile_mode=update`; Bazel's version is
  `toolchain.env`'s, copied into `.bazelversion`, the compilers are
  `containers/packages/ubuntu-cpp.txt`'s, and clang-format and clang-tidy
  are pinned in `pyproject.toml`'s dev group and `uv.lock`.
- **A dependency whose license forbids redistribution is never vendored,
  never baked into an image, and never added to a lockfile.** A change that
  pulls one into the dependency graph is not a toolchain change to validate
  -- it is a change to refuse and raise with the person.

## What not to do

- Commit, push, open or merge a pull request, amend, rebase or force-push
  beyond what `AGENTS.md#commits-pushes-and-pull-requests` allows: the local
  rule, the online default and the named exceptions, inside an implement
  run as outside one, each exactly as wide as that section states it.
- Report work as finished on the strength of a command you did not run. If a
  check was skipped, say which and why.
- Re-baseline a golden, or touch a recorded fixture, to make a test pass.
- Hand-edit anything under `.claude/`, or any other generated copy.
