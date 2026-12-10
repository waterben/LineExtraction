---
name: openspec-refine
description: "Refine an OpenSpec change before it runs: an architecture review in decision-sized batches, then a readiness pass that settles, while a person is present, what would stop or park an unattended run -- dry red steps, unavailable checks, unplanned toolchain or fixture changes, open questions, grants, oversized tasks, unknowns needing a spike. Records both in refine.md with a verdict that openspec-apply's gate reads. Use after openspec-propose and before openspec-apply, only when the user starts it by its command or by naming it."
metadata:
  family: openspec
  module: openspec
  role: refine
  short-description: Refine a change and record whether it is ready to run unattended
disable-model-invocation: true
---

# openspec-refine

Reviews an `openspec/changes/<name>/` change after `openspec-propose`
wrote it and before `openspec-apply` runs it, and records what it found
and did in the change's `refine.md`. Reachable as `/opsx:refine` (Claude
Code), `/opsx-refine` (Copilot) or `$openspec-refine` (Codex), alongside
its own name.

An unattended run stops on a hard stop and parks a work package on a
blocker, and most of those are knowable before it starts. This step
finds them while a person is present, so the run meets only what is
new. It changes the change's artifacts through `openspec-update`'s rules
-- never losing finished work, never rewriting a ticked task -- and
nothing outside the change folder but `decisions.md` beside it.

## Model

In Claude Code the turn that runs this step is already on its model: the
adapter `make agents` generates carries the `model:` and `effort:` the
default profile of `.agents/models.toml` gives the `refine` role, and
Claude Code switches to them for that turn, with no one typing `/model`.
A committed adapter cannot know the person's own
`.agents/models.local.toml` or a change's `profile:` line, so still
resolve the model `.agents/models.toml` recommends for this step. The
change carries its own `profile:` line, so read the change's settings
first and pass the profile they report:

```bash
uv run python -m tools.planning.change_settings resolve openspec/changes/<name> \
    [--workflow=<name>]
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles refine --change-profile <the profile that printed>
```

Leave `--change-profile` off where the `profile` line printed `-`. Pass
`--workflow=<name>` where this invocation names a workflow (a tier) -- a `/plan:*` command passes no `--workflow`
and runs the default tier -- so the testing mode, refine setting and
level read below are the ones that workflow's run will have.

When the turn runs on another model, say so in one line --
"Recommended for refine: <alias> (<model ID>, effort <effort>); this
turn runs <its model ID, or unknown>" -- and carry on. Say it when the
turn's model is unknown too. This skill never refuses over a model: a
recommendation is not a gate, and only the person's `/model` moves the
whole session. If the resolver fails, skip the line and carry on. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model.
See [Agent tooling](../../../docs/development/agent-tooling.md#step-models).

## Before starting

Confirm the person started this skill in this turn, by its command or by
naming it: it records their answers and grants as theirs. A harness that
does not honor `disable-model-invocation` can still surface it unasked;
if there is no such request, say so and stop. `openspec-ship` reads this
skill inside its own run, which counts as the request; there the
question round asks nothing, as ship says.

Resolve the change from the request (a name, or the only open change).
Refuse, naming the reason, unless `openspec validate <name> --strict`
and `make task-format-check` both pass. Read every artifact: the
proposal and its Decisions, `planning.md` where the change has one, the
spec deltas, the design and work packages on `strict`, `tasks.md`, and
any `decisions.md` and earlier `refine.md`. The settings resolver above
also printed the change's testing mode, refine setting and grants; keep
them for pass 2.

`refine.md` starts with `# Refine` and gains one section per pass, each
headed `## <date> -- <architecture | readiness>`. A later run appends
sections, never rewrites earlier ones: the latest `Verdict:` line is the
change's verdict.

## Pass 1: architecture

Establish the baseline first: what the code does today in the area the
change touches, with `path:line` evidence. Then look for findings, in
this order:

- a boundary crossed or moved without the tracked document that draws it
  changing in the same change;
- coupling the change adds that a later change will have to undo;
- a compatibility promise -- an API, a CLI, a file format, a recorded
  contract -- the change breaks or leaves unstated;
- behavior that changes with no characterization, golden or regression
  test ahead of it;
- a security exposure: untrusted input, a credential path, a permission;
- a work package too large for one review, or ordered so a later one
  undoes an earlier one, or a `Depends:` line naming a work package it
  does not need -- a false dependency
serializes a wave and
lets one
  park block more than it must.

Present findings in decision-sized batches, a few at a time, each with
its evidence, a recommendation and the alternatives. The person decides
each one. Apply the decided ones to the artifacts the way
`openspec-update` revises a change. Record each finding, its decision
and what changed in the section; a finding the person declined is
recorded too, with their reason.

## Pass 2: readiness for an unattended run

Look for what would stop or park the run, and settle each one now:

- **Dry red.** Under `testing: tdd`, for each unticked task whose `Test:`
  names a file that already exists, run that test now. Where it fails
  for a reason other than the one the task gives, or passes for an
  unrelated reason, the task's model of the code is wrong: rewrite the
  task, or its test, until they agree. A test whose file does not exist
  yet is read, not run.
- **Checks that cannot run.** Run `tools/dev/check-available.sh
  '<command>'` on every unticked task's `Validate:`. A command
  unavailable here gets a replacement, a planned deferral, or a task
  that makes it available.
- **Planned, not stumbled on.** A task that will need a toolchain or
  dependency change, or will change a recorded contract or fixture,
  gets that change as a task of its own, with the diff it expects. A
  planned change is not a hard stop; an unplanned one is.
- **Questions, in one round.** Collect every question the tasks leave
  open -- scope, architecture, a compatibility promise, the shape of an
  interface a later task depends on -- and ask them all now, in one
  message, each with a recommended answer. Record each answer in the
  artifact it changes, and in `decisions.md` as an `accepted` entry,
  scope `proposal`, with `What:` the answer, `Why:` the question, and a
  `Reviewed: <date> -- answered in refine` line, so the walkthrough has
  nothing left to review for it. Check the file with
  `uv run python -m tools.planning.decisions check openspec/changes/<name>`.
- **Grants.** Read the grants and their source the resolver printed.
  Where the source is `none`, ask which classes of hard stop the person
  accepts in advance for this change -- `toolchain`, `recorded-contract`,
  `scope`, `architecture`, `compatibility` -- recommending none unless
  the change's own risks call for one, and write their answer as the
  change's `grants:` line. Never propose a grant the person did not
  agree to; a credential, a never-commit path, a gate and a prerequisite
  are never grantable. Where the source is `change` or `workflow <name>`,
  do not ask: state the grants with their source in one line, and write
  no `grants:` line of its own. There it writes a `grants:` line only on
  the person's ask, when they want other classes, and then it is the
  change's line, which replaces the workflow's list, so it names every
  class they accept.
- **Dependencies.** On `lean` and `poc`, run
  `uv run python -m tools.planning.waves deps openspec/changes/<name>`.
  For each entry it reports `disjoint` -- the two work packages' footprints
  share no path -- ask whether the dependent needs that work package at
  all, only one of its tasks, or all of it, recommending the narrowest
  the tasks support. Remove the entry, narrow it to a task, `N.M`, or
  keep it only on the person's answer: two work packages that touch
  nothing in common can still need each other's behavior. Record each
  answer in this section. A false dependency
serializes a wave and
lets
  a parking hold more than it must.
- **Too large or too vague.** A task whose `Change:` spans several
  modules, or whose `Test:` names no specific behavior, is where three
  failed fix attempts come from: split it, or make it specific.
- **Unknowns.** An unknown that reading cannot settle -- whether a
  library does what the plan assumes, how slow a path is -- gets a
  spike: a `## 0. WP-000 Spike: <question>` work package, `Depends:
  none`, whose tasks answer the question and record the answer, and on
  which the work packages that need it depend. Its findings feed
  `openspec-update` before they run.
- **Testing mode.** Where test-first is the wrong discipline for this
  change -- a proof of concept, glue whose behavior is only known once
  it runs -- say so and recommend `testing: test-after`, writing it only
  if the person agrees.

Then validate again -- `openspec validate <name> --strict` and
`make task-format-check` -- and end the section with the verdict, one
line:

```text
Verdict: ready: unattended
Verdict: ready: workpackage -- <what still needs a person at a boundary>
Verdict: not ready -- <what is still unsettled>
```

`ready: unattended` means nothing found would stop the run;
`ready: workpackage` that something will need a person at a work-package
boundary; `not ready` that something unsettled would stop it.
The line starts at the beginning of a line, exactly as shown -- no
bullet, no emphasis -- since `uv run python -m tools.planning.refine
check openspec/changes/<name>` holds it to that form, reporting any other
line that tries to be one, and `openspec-apply` runs
`tools.planning.refine gate` on it.

## Finish

Report the verdict, what each pass changed, the grants and their source,
the testing mode, and what is still open. Where the plan itself still
feels soft, suggest `openspec-grill` before running. Otherwise
`openspec-apply` runs it next. This skill never implements a task and never commits on its own
-- `refine.md`, `decisions.md` and the revised artifacts are committed
like any other change to the folder, on request, and in an online
session by the session's own default.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, unless another skill's run is reading it, and never acts on
the suggestion.
