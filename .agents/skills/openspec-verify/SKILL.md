---
name: openspec-verify
description: "Check an OpenSpec change's tasks, requirement-to-test coverage, design or decisions, and branch before anything leaves it, reporting CRITICAL, WARNING or SUGGESTION into review.md. Counts its own passes: a second pass checks only what changed since the last, and the third is capped, turning each CRITICAL left into an open decision in decisions.md. Fixes nothing itself, and suggests openspec-apply or openspec-update for what it found. Run before openspec-archive."
metadata:
  family: openspec
  module: openspec
  role: verify
  short-description: Check an OpenSpec change's tasks, coverage, design and branch before archiving
---

# openspec-verify

Checks an `openspec/changes/<name>/` change is ready to archive, without
fixing anything: it writes its own section of `review.md` and, on a capped
pass, the decisions that section names. Reachable as `/opsx:verify` (Claude Code),
`/opsx-verify` (Copilot) or `$openspec-verify` (Codex), alongside its own
name.

## Model

In Claude Code the turn that runs this step is already on its model: the
adapter `make agents` generates carries the `model:` and `effort:` the
default profile of `.agents/models.toml` gives the `verify` role, and
Claude Code switches to them for that turn, with no one typing `/model`.
A committed adapter cannot know the person's own
`.agents/models.local.toml` or a change's `profile:` line, so still
resolve the model `.agents/models.toml` recommends for this step. The change carries its own `profile:` line, so read the
change's settings first and pass the profile they report:

```bash
uv run python -m tools.planning.change_settings resolve openspec/changes/<name>
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles verify --change-profile <the profile that printed>
```

Leave `--change-profile` off where the `profile` line printed `-`: the
change names no profile, and the person's own profile and then the
registry's default apply.

When the turn runs on another model, say so in one line --
"Recommended for verify: <alias> (<model ID>, effort <effort>); this
turn runs <its model ID, or unknown>" -- and carry on. Say it
when the turn's model is unknown too: a step that cannot tell its own
model cannot tell whether it differs, and that is the case where the line
is worth most. This skill never refuses over a model: a recommendation is
not a gate, and only the person's `/model` moves the whole session.
If the resolver fails, skip the line and carry on. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model. See
[Agent tooling](../../../docs/development/agent-tooling.md#step-models).

## Rounds

Before checking anything, count the earlier passes over this change:

```bash
uv run python -m tools.planning.status rounds openspec/changes/<name>
```

It prints `passes <n>`, `last <commit>` (`-` with none) and `mode`, read
from the `openspec-verify` sections of `review.md` on disk, so a section
left uncommitted still counts. State the mode in the opening lines of the
section this pass writes. Verify is capped: the third pass runs in the
`final` mode, and every pass after it, so a change never goes round verify
and its fixes without a limit.

- `first`: no earlier pass, or the last one names a commit that is no
  longer an ancestor of `HEAD`. Check everything below, as a first pass
  always has.
- `delta`: one earlier pass. Check what changed since it, not the whole
  change: the paths `git diff --name-only <last commit>..HEAD` lists, every
  task in `tasks.md` and the decision log. Carry forward, citing the newest
  earlier section, each earlier finding whose file the diff does not list;
  do not re-read a file the diff does not list for new findings. A finding
  whose file the diff lists is checked again, and stands or is dropped.
  Every pass, `delta` and `final` included, grades the affected documents as
  a first pass does, running the document lister against the base a
  first pass uses (check 3), a stacked change's top layer included (its first
  commit), because a fix between passes can leave an unchanged document
  stale. A finding an existing `verify` entry in `decisions.md` already
  records, whatever its status, carries forward as that entry, with no new
  entry and no CRITICAL; an `accepted` one is not reported again.
- `final`: two or more earlier passes, the cap. Check the same delta, then
  record each CRITICAL still standing as a new entry in the change's
  `decisions.md`, except a finding of the decision-log check (5), which
  already names an entry or is a malformed log, which stays CRITICAL, and a
  finding an existing `verify` entry already records. Write each entry in
  the log's own format, with the scope `verify`, the status `open` whatever
  the change's `decisions:` setting says -- a CRITICAL recorded as `defaulted`
  would reach `main` unreviewed -- a `What:` line stating the finding with
  its `file:line`, and a `Why:` line saying that the verify cap was reached.
  A WARNING still standing is carried forward as a WARNING, not recorded,
  because a WARNING never blocks the archive. Then check the log:

  ```bash
  uv run python -m tools.planning.decisions check openspec/changes/<name>
  ```

  Where the check fails on an entry this pass wrote, repair the entries this
  pass wrote and check again, and report anything still failing as CRITICAL.
  The section names those entries in place of the findings, reports no
  CRITICAL for them, and names `openspec-walkthrough` as the next step,
  not another round of fixes. A SUGGESTION is not recorded; it stays in
  the section.

The checks below describe a first pass. A `delta` or `final` pass applies
each to its delta, except check 3's document grading, which runs in full on
every pass; check 6 reruns only what its own rule names.

## What it checks

1. **Completeness.** Every task in `tasks.md` is ticked. On `strict`,
   every item of each work package's acceptance criteria and definition
   of done is ticked or carries an `Outcome:` note;
   one that is neither is CRITICAL.
2. **Correctness.** Every requirement's scenario is proven by a test some
   task's `Test:` names -- read from `tasks.md`, or
   on `strict` from its work-package block -- and that test exists and
   passes. Accept
   the passing result recorded in its task's `Outcome:`; rerun the test
   only when its scope changed since that task's commit, as step 6 says,
   or for a cause step 6 names. A scenario whose only evidence is a
   `Deferred:` command is reported under the deferred checks (7) as a
   WARNING, not as unproven. On `lean`,
   every name on a group's `Covers:` line is a `### Requirement:` heading
   in the change's spec deltas, and every requirement is covered by some
   group.
3. **Coherence.** The code follows `design.md`, or on `lean` and `poc`
   the proposal's Decisions section and the ADRs it links; a tracked document under
   `docs/` links to the change's spec rather than restating its
   requirements. Every document the change affects is graded too. Run

   ```bash
   git fetch origin <base branch>
   uv run python -m tools.agents.doc_impact --base origin/<base branch>
   ```

   (`tools/agents/doc_impact.py`, run from the repository root against
   the fetched remote-tracking ref, so a stale or missing local branch
   neither skews nor breaks the diff), adding `--term=<t>` for each term on the `Lister terms:` line
   of the proposal's Impact list, and read each listed document that
   shows `unchanged`. One that now
   describes the old behavior is CRITICAL; one that is still accurate
   gets no finding. Each document the Impact list names as made stale
   that the branch never changed is a WARNING, listed or not; one it
   names only as staying accurate is no finding. A document that other
   work merged from the base branch changed reads as `changed` too:
   read it for accuracy rather than for being untouched.
   On a stacked change's top layer (a `stack.md` in the change folder)
   whose lower layers have merged, `origin/<base branch>` already holds
   their work, so that diff reads a document they changed as unchanged
   and reports a falsely missing update. Run the lister against the
   change's first commit instead, `--base <first commit>~1`, where the
   first commit is the last line of

   ```bash
   git log --diff-filter=A --format=%H -- openspec/changes/<name>/.openspec.yaml
   ```
4. **The whole branch**, reviewed by `code-review`'s priorities.
   A work package that only repeats evidence other tasks already
   established is a WARNING, and so is
   a planned `make check` with no reason in the change.
5. **The decision log.** Run, from the repository root:

   ```bash
   uv run python -m tools.planning.decisions open openspec/changes/<name>
   ```

   Exit 1 with `D-NNN -- ...` lines names each `open` decision and
   `parked` entry: every one is a WARNING naming it and
   `openspec-walkthrough`, because `openspec-archive` refuses while one
   stands, so a change that verifies clean with one open is not ready to
   archive. Exit 1 with `decisions.md:<line>: ...` findings means the log
   is malformed, which is CRITICAL: neither the walkthrough nor the
   archive reads a malformed log. Exit 0, and a change with no
   `decisions.md`, is no finding. Each `defaulted` entry -- the command
   does not list one, so find them with
   `grep -nE '^## D-[0-9]{3} -- .* -- defaulted[[:space:]]*$' openspec/changes/<name>/decisions.md` --
   is a SUGGESTION naming the entry, its `What:` and `openspec-walkthrough`,
   never a WARNING or CRITICAL: it is the run's own recommendation, open
   to review and not owed one, and it does not block the archive.
6. **The checks.** Run both of these, then
   rerun only the recorded checks whose scope changed -- those whose task's `Change:` names a path that
   `git diff --name-only <task commit>..HEAD` lists, or a later task in that same commit
   names one of its `Change:` paths -- rather than
   `make check` by default:

   ```bash
   openspec validate <name> --strict
   make task-format-check
   ```

   Run `make check` only for a cause: a focused check fails, the branch
   touches paths outside its tasks' `Change:` lines (the change's own
   planning files aside), the recorded evidence cannot support the claim,
   or the person asks. Name in the report what was left to CI; pending CI
   is not a pass.
7. **Deferred checks.** Every `Deferred:` line still in a ticked task's
   `Outcome:` is a check no run has discharged, and is a WARNING naming the
   command and the task. The WARNING suggests a run of `openspec-apply`
   where the command is available, on the unarchived change, and says the
   deferred checks are to be named in the pull request's body: only a
   `full-unattended` run lists them there itself. It does not block the
   archive: the pull request's CI may run the command, and otherwise it
   needs a local run. A discharged check is no finding: its `Outcome:`
   records the command, result and date in place of the `Deferred:` line.

## Reporting

Write a new section to the change's `review.md`, headed with the date and
the commit `HEAD` this check ran against, as
`## <date> -- openspec-verify -- <commit> -- <summary>`, at the top of
`review.md`, above every earlier section, because `rounds` reads the newest
first. Writing it, and on a `final` pass the `decisions.md` entries it
names, are the only changes this skill makes outside what it reports --
leave them uncommitted, the way `code-review`
leaves its own review. A commit that only adds this section does not move
the code or the tasks, but it does move `HEAD`; committing it here would
make the section's own named commit stale the moment it lands, so
`openspec-archive` reads it as still current, from disk, whether or not it
has been committed. Report each finding at one of three levels: CRITICAL
(blocks archiving), WARNING (should be fixed first, does not block),
SUGGESTION (worth noting, does not block). This skill fixes nothing
itself: for what it found, it suggests `openspec-apply` for
an unticked or newly needed task, `openspec-update` for the change's
own artifacts, or `openspec-walkthrough` after a `final` pass that recorded
entries.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, unless another skill's run is reading it, and never acts on
the suggestion.
