---
name: openspec-apply
description: "Run an OpenSpec change's tasks.md task by task, one commit per reviewed scope, after a fresh-context review whose fixes and records ride that commit, stopping on its own at a gate, a decision, or the end. Use only when the user starts it by its command or by naming it: every run commits its reviewed scopes by design, under a documented exception to the repository's own commit-consent rule."
metadata:
  family: openspec
  module: openspec
  short-description: Run an OpenSpec change's tasks through the task loop, one commit per reviewed scope
disable-model-invocation: true
---

# openspec-apply

Runs an `openspec/changes/<name>/` change through
[the task loop](../../../.agents/skills/change-workflow/references/task-loop.md)
until it stops. It is not itself the loop: it resolves the change, checks
that it is valid, and hands the loop its tasks; every per-task step --
red, green, commit, review, fix -- is defined once there, not repeated
here. Reachable as `/opsx:apply` (Claude Code), `/opsx-apply` (Copilot) or
`$openspec-apply` (Codex), alongside its own name.

## Before starting

Confirm the user started this skill in this turn, by its command or by
naming it. A harness that does not honor `disable-model-invocation` can
still surface this skill unasked; if there is no such request in this
turn, stop and ask instead of running. A run started by `openspec-ship`
counts as that request, locally as well as online: the person started
`openspec-ship`, whose last step is this one, and its hand-off passes
`--autonomy=full-unattended` where its tier's level is
`unattended`. So does a run resumed by
`openspec-walkthrough` -- online once its edits are committed, locally
only on the person's yes to resuming, given with its commit offer, or
alone under a `walkthrough.commit` answer of `commit` --
because the person started the walkthrough, whose last step this is. Once
started, the run commits each review scope without asking again. Its start
covers the scope commits and, for a wave, its commits on the sub-branches,
their merges and their deletion; online, the session default adds pushing
the session's own branch; a resumed run commits the same way under its own
start. What each covers, and what neither ever does, is in
[the rules](../../../AGENTS.md#commits-pushes-and-pull-requests): the
implement-loop exception and the online default.
A `full-unattended` run's start -- online from any source, a
change's `autonomy:` line included; locally, only the flag
`--autonomy=full-unattended` -- adds its push, its pull request
or its stack and its CI fixes, as
[A full-unattended run after verify](../../../.agents/skills/change-workflow/references/full-unattended.md)
says.

Resolve the change from the user's request (a name, or the only open
change present -- ask if more than one is plausible). Refuse to start,
naming the reason, unless `openspec validate <name> --strict` and
`make task-format-check` both pass.

## Resolve the cadence and the level

Before the first task, resolve the settings the loop runs by, from the
repository root:

```bash
uv run python -m tools.planning.change_settings resolve \
    openspec/changes/<name> [--loop=<value>] [--session-loop=<value>] \
    [--autonomy=<value>] [--session-autonomy=<value>] \
    [--parallel=<n>] [--session-parallel=<n>] \
    [--testing=<value>] [--session-testing=<value>] \
    [--refine=<value>] [--session-refine=<value>] \
    [--workflow=<name>]
```

Pass `--loop`, `--autonomy`,
`--parallel`,
`--testing` or `--refine` for a value
this invocation names, and the `--session-` form for one the person
stated earlier in the session;
leave them out otherwise, and the change's own `.openspec.yaml` line,
then the workflow that applies, then its schema's default
-- or, for the limit, 3 locally and 2 online --
decides. Pass `--workflow=<name>` where
this invocation names a workflow -- a `/plan:*` command passes no `--workflow`
and runs the default tier -- and the resolver takes that workflow's values over the change's `workflow:`
line and the repository's default; it refuses a workflow on another
schema than the change's, and the refusal says to run the change without
`--workflow`, as `/opsx:apply` does -- say so to the person rather than
dropping the flag yourself. Where `--workflow` names a workflow and the
change's `.openspec.yaml` carries no `workflow:` line, write that line
and commit it with the first task, so a run that resumes later -- from
`openspec-walkthrough`, or after a stop -- keeps the same workflow. The resolver prints the cadence, the level, the change's profile,
the parallel limit, the testing mode, the refine setting, the grants
(the change's `grants:` line, else its workflow's), the decisions setting
and the workflow that applies, with the source of each, and exits 2 on a value none of them
accepts -- refuse to start on that, naming the value, rather than running at a
default the person did not ask for.

The run also uses one standing answer, `run.scope-overflow`, which the loop reads
from `unattended` up where it meets work beyond the change's promise; the
resolver above does not print it, and
[the loop's "Standing answers"](../../../.agents/skills/change-workflow/references/task-loop.md#standing-answers)
says how it applies.

Then run the refine gate, with the same `--autonomy`, `--refine`,
`--workflow` and `--session-` arguments -- "skip refine this time" earlier in the session
is `--session-refine=off`:

```bash
uv run python -m tools.planning.refine gate openspec/changes/<name> \
    [--autonomy=<value>] [--session-autonomy=<value>] \
    [--refine=<value>] [--session-refine=<value>] \
    [--workflow=<name>]
```

It prints `go`, `warn` or `stop` with a reason, from the change's
`refine:` setting, the level and the latest verdict in its `refine.md`.
On `stop` refuse to start: name the reason and suggest `openspec-refine`,
or a lower level the verdict allows. On `warn` state the reason in one
line and go on. A `full-unattended` run is started by its own request --
online from any source, a change's `autonomy:` line included; locally that
means the flag `--autonomy=full-unattended`, which
`openspec-ship` passes or the person's words in this turn name -- so the
gate's `stop` still refuses it.
Locally, a `full-unattended` from the change's line, a workflow or an earlier
statement resolves to `unattended`, and the resolver's source says so.

One more flag belongs to the level rather than the loop: `--draft` asks a
`full-unattended` run to open its pull request as a draft, and
`openspec-ship` passes it through. It changes nothing before the run's
end, where
[A full-unattended run after verify](../../../.agents/skills/change-workflow/references/full-unattended.md)
reads it.

Before the first task, in one line,
state the workflow that applies, the cadence, the level, the parallel
limit and the testing mode (with the grants, wherever the list is not
empty or its source is not `none`), with the source of each, and the
model recommended for `implement` where the resolver named one.
At `full-unattended` the line also says that the run will push and open
a pull request, naming the branch `git branch --show-current` prints, and
locally the run first checks that it can reach GitHub: `gh auth status`
exits 0 and `git remote get-url origin` names a remote. Where either
fails, the line says so and the run goes on, to stop as
[Without GitHub](../../../.agents/skills/change-workflow/references/full-unattended.md#without-github)
says. Under `openspec-ship`, ship made that statement and that check
before its hand-off. Then hand the settings to the loop: the cadence
decides how often it reviews and over what diff, the level how far it goes before it stops for the
person, and the limit how many work packages one wave runs at the same
time.
The loop's stop report names them again. The profile the
resolver printed is not resolved here: it is the change's own line, which
the loop passes to the step-model resolver.

## Models

In Claude Code, the loop runs its reviewer, and under `delegate`'s
`auto` its implementer, verify and archive too, in subagents on the
models and efforts
[its models section](../../../.agents/skills/change-workflow/references/task-loop.md#the-models)
resolves, so no part of the run needs the session's model switched.
This skill's flags, and what the person said earlier in the session,
translate to that resolver:

| Flag | Resolver |
| --- | --- |
| `--profile <name>` | `--profile <name>` |
| `--set <role>=<alias>` | `--set <role>=<alias>` |
| `--selected` | `--selected` |
| "use opus for the reviewer" earlier in this session | `--session review=opus` |

When the settings resolver printed a profile for the change (not `-`),
pass it as `--change-profile <name>`; it ranks below `--profile` and
above the person's local file. A resolver error -- an unknown alias, role
or profile -- stops the run before the first task, naming it. In Codex
and Copilot, resolve with `--harness codex` or `--harness copilot`; the
reviewer and any delegated part start on their resolved models where the
harness can choose a subagent's model, and otherwise the loop states the
recommendation and runs them on the session's.

### The model check

A change carries the profile its proposal recommended, and a new session
may run on another model than that profile wants. Before the first task,
compare the model this session runs on with the resolved model of every
part that will run in the conversation rather than in a subagent -- under
`delegate`'s `off`, or where the harness can start no subagent on a model
of its own: the implement steps, verify at the `unattended` end, and
archive in a `full-unattended` run. The orchestrating conversation itself
is not compared, since no role names it.

- Nothing runs in the conversation, or every such part matches: say in
  one line which model each subagent will run on, and go on.
- A part runs in the conversation on another model, at `supervised`,
  `task` or `workpackage`: ask first, in one question -- switch with
  `/model <alias>` and start the run again, or continue on this model --
  and start no task until the person answers.
- The same at `unattended` or `full-unattended`: ask nothing, continue,
  and name the mismatch in the stop report.

## Running the loop

Hand `tasks.md`, top to bottom, the change folder, the cadence and the
level to
[the task loop](../../../.agents/skills/change-workflow/references/task-loop.md).
Do not restate its steps here; follow it as written, including its stop
conditions and its stop report.

## After the run stops

Add to the loop's own stop report that `openspec-verify` is the suggested
next step -- suggested, never taken; it still needs its own request.

Where the run parked a work package, the report lists it and every work
package it holds, from
`uv run python -m tools.planning.waves held openspec/changes/<name>`,
and the next step is `openspec-walkthrough`, which resumes the run once
nothing is left `open` or `parked`.

For a stacked change -- one the loop gave a `stack.md` -- that order has
two more steps, because the layers merge one at a time. For a stacked
change that left decisions the order is walkthrough, `openspec-verify`,
submit on the person's request, then, once every lower layer has merged,
a second `openspec-verify` on the top layer's `HEAD`, then archive; one
that left none goes `openspec-verify`, submit on the person's request,
then, once every lower layer has merged, `openspec-verify` on the top
layer's `HEAD`, then archive. Merging `main` or a fix into the top layer
moves its `HEAD`, and the archive needs a verification that names it.
Each of those steps is still suggested rather than taken.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, unless another skill's run is reading it, and never acts on
the suggestion.
