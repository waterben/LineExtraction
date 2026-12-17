---
name: openspec-ship
description: "Take one feature request to a ready-for-review pull request: proposes the change with a speed tier (the registry's default tier unless `--workflow` names one), asking no question only when the change resolves to `unattended` or `full-unattended` and recording each question as a decision, then runs openspec-apply on it online, and locally only where the run level is `full-unattended` (the tier's level `unattended`, or a level the person states), passing `--autonomy=full-unattended` so the run pushes its branch and opens the pull request. At another run level, locally it offers the commit, or makes it under `propose.commit`, and stops. Never merges. Use only when the user starts it by its command or by naming it in that turn."
metadata:
  family: openspec
  module: openspec
  short-description: Take one feature request to a ready-for-review pull request
disable-model-invocation: true
---

# openspec-ship

Takes one feature request from the first word to a ready-for-review pull
request. It proposes the change, asking no question only when the change
resolves to `unattended` or `full-unattended`. Where the run level is
`full-unattended`, it commits the change and hands it to `openspec-apply`
with `--autonomy=full-unattended`, locally as well as online: starting
this skill is the request for that run's commits, its push and its pull
request. At another run level, online it commits the change and hands it on;
locally it offers the commit, or makes it where `propose.commit` resolves
to `commit`, and stops, naming `openspec-apply` as the next step. So
locally it hands the change to `openspec-apply` only where the run level is
`full-unattended`. `openspec-apply` runs it as
[the full-unattended reference](../../../.agents/skills/change-workflow/references/full-unattended.md)
says. Reachable as `/opsx:ship` (Claude Code), `/opsx-ship` (Copilot) or
`$openspec-ship` (Codex), alongside its own name.

## Model

In Claude Code, resolve the model `.agents/models.toml` recommends for
the proposing step:

```bash
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles propose
```

When the session runs on a different model, say so in one line and carry
on; this skill never refuses for it and never switches the session's
model. `openspec-apply` resolves the models of its own steps. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model.

## Before starting

Confirm the user started this skill in this turn, by its command or by
naming it. A harness that does not honor `disable-model-invocation` can
still surface this skill unasked; if there is no such request in this
turn, stop and ask instead of running.

Refuse on `main` or the remote's default branch, naming the branch, and
suggest a branch name from the request; this skill does not create
branches.

| Flag | Meaning |
| --- | --- |
| `--workflow=<tier>` | the tier the change is proposed with (default: the registry's default tier, the row `uv run python -m tools.planning.workflow list` marks `default`); the command shows them |
| `--decisions=<value>` | how the run records the decisions it takes (`open` or `defaulted`); passed to `workflow write` |
| `--draft` | asks the run to open its pull request as a draft; passed to `openspec-apply` |
| `--autopilot` | stands for `--workflow=standard --decisions=defaulted`: one request taken to a `full-unattended` run on the standard tier, with the run's own decisions recorded as `defaulted`; see below |

Refuse `--preset`, with a message naming `--workflow`, and stop with nothing written.

`--autopilot` stands for `--workflow=standard --decisions=defaulted`, so the
run is a `full-unattended` run started by name, locally as well as online: the
start is the request for its commits, its push and its pull request, as
[the rules](../../../AGENTS.md#commits-pushes-and-pull-requests) say. `standard`
is then a tier the person passed, so its `balanced` profile stands, and a path
in `[paths].strict` refuses the tier rather than yielding to `strict`. The flag
names `standard` rather than the repository's default tier so that a
repository whose default is `strict` still gets an unattended run. A
`--workflow` other than `standard` or a `--decisions` other than `defaulted`
beside it is refused with nothing written, naming both flags; the same values
given twice are accepted. A `--draft` or a level the person states
in the turn is passed through, as it is without the flag.

The run level is `full-unattended` where the tier's level is `unattended`,
and `supervised` where it is `supervised`; the tier's level is the fourth
column `uv run python -m tools.planning.workflow list` prints for it. A level
the person states in the turn that starts this skill, such as "ship X, but
supervised", is passed as that level instead of
`--autonomy=full-unattended`, so the run never pushes, and so does "ship X, but
unattended", a level other than `full-unattended`: it replaces the run
level, and goes to section 2's resolver as `--autonomy=<level>`. Every
hand-off and commit condition in sections 3 and 5 compares the run level
against `full-unattended`. An earlier "don't commit" or
"don't push" holds as sections 3 and 5 say, and as
[the full-unattended reference](../../../.agents/skills/change-workflow/references/full-unattended.md#a-dont-push-or-a-dont-commit)
sets out.

## 1. Size

Apply [the size check](../../../.agents/skills/openspec-propose/SKILL.md#1-check-the-requests-size-first)
of `openspec-propose` to the request. When it needs more than one change,
stop before writing anything and report the proposed split: the ordered
changes, what each delivers and which earlier one it depends on. Nothing
is written; the person agrees to the split, and proposes the first
change, in a later turn.

## 2. Propose

Follow `openspec-propose`, reading its `SKILL.md` rather than invoking
it -- an invoked skill would move the rest of this turn, the apply run
included, onto propose's model -- with `--workflow=<tier>`: the tier decides
the schema, and `workflow write` sets the change's settings. Only a tier
the person passed counts as named for
[the profile recommendation](../../../.agents/skills/openspec-propose/SKILL.md#7-recommend-the-profile):
without `--workflow`, the registry's default tier sets the schema, the cadence and
the level, and the recommendation replaces its profile.

Without `--workflow`, a strict path yields the default tier to `strict`: where a
path the change plans to touch matches `[paths].strict` in `.agents/project.toml`,
the change is created on `strict` with no `workflow:` line, as
[openspec-propose section 3](../../../.agents/skills/openspec-propose/SKILL.md#3-pick-the-schema-and-create-the-change)
says, and the report names the path that decided it. The default tier's grants
and decisions are not carried over. A `--decisions=<value>` the person passed is
dropped with the tier, since `workflow write` does not run, and the report says
so. The run level is then the `strict` schema's, `supervised`, unless the person
stated a level, which applies as above. Where the run level is `supervised`, the
run stops as a supervised run does. A tier the person passed with `--workflow`
is not yielded: propose refuses it on a strict path, with nothing written.

When the person names a planning proposal under `docs/planning/`, it is
the request: propose takes it as its input and moves it into the change
as `planning.md`, as
[its opening section](../../../.agents/skills/openspec-propose/SKILL.md#before-starting)
says, and its open questions are among those the paragraph below turns
into decisions.

Right after that write, resolve the change's autonomy:

```bash
uv run python -m tools.planning.change_settings resolve \
    openspec/changes/<name>
```

When it resolves to `unattended` or `full-unattended`, this section
replaces `openspec-propose`'s
[section 5](../../../.agents/skills/openspec-propose/SKILL.md#5-ask-only-what-the-repository-cannot-answer):
ask no question. Each question that section would ask becomes an
entry in the change's `decisions.md`, scope `proposal`: `What:` is the
conservative answer, already applied to the artifacts, and `Why:` is the
question and the reason that answer is the safe one. Its status is
`open`, or `defaulted` where the change's `decisions:` setting is
`defaulted` -- the line `workflow write` wrote, which the resolver prints as
the decisions setting. Check the file with
`uv run python -m tools.planning.decisions check openspec/changes/<name>`.
An `open` entry waits for `openspec-walkthrough`; a `defaulted` one is
open to its review but not owed one. At another run level,
`openspec-propose` asks as it does on its own.

## 3. Validate and commit

A strict path that propose's tasks check found on a change not on `strict`
stops the run here, before the checks below, and the report names the path.

Both must pass, else stop and report what failed:

```bash
make openspec ARGS='validate <name> --strict'
make task-format-check
```

Then commit the change folder. Where the run level is `full-unattended`,
starting this skill covers that commit, locally as well
as online, since it is the request for the run's commits, its push and its
pull request: commit the change folder by its paths, with the removal of
the planning proposal propose moved in, and go on. A "don't commit" from
the person earlier in the session still holds for a local run. At a
`full-unattended` run level this skill then does not commit and takes the
local path of another level: `propose.commit` resolved to `ask`, the
commit offered, then the stop. At another
run level, online, the session default in
[the rules](../../../AGENTS.md#commits-pushes-and-pull-requests) covers that
commit and the run goes on. Locally at another run level it is not covered, so
resolve `propose.commit`, as
[the propose skill's standing answers](../../../.agents/skills/openspec-propose/SKILL.md#standing-answers)
set out; this skill declares no key of its own, because this commit is
propose's own result. Under `ask`, offer the commit and stop there, naming
`/opsx:refine` (`openspec-refine`) and then `/opsx:apply` (`openspec-apply`)
as the next steps. Under `commit`, make that commit without asking and print
the record line, as
[standing-answers.md](../../../.agents/skills/change-workflow/references/standing-answers.md)
sets out, then stop exactly as under `ask`, naming the same next steps. The
answer covers the change folder only -- with the removal of the planning
proposal propose moved in -- on the current branch by named paths, never a
push, a pull request, a merge, an amend or a rebase, and never on `main`,
where the skill refuses anyway. A "don't commit" in the session resolves it to
`ask`. Where `propose.commit` resolved to `ask` and the person said yes to the
commit, the skill offers to remember the commit answer, as
[the remember offer](../../../.agents/skills/change-workflow/references/standing-answers.md#the-remember-offer)
sets out. Either way the run ends with no push, no pull request and no
`openspec-apply` run: at a run level other than `full-unattended`, starting
this skill is not the start of an implement loop, which `openspec-apply`
checks for in its own turn.

## 4. Refine

Unless the change's `refine:` setting resolves to `off`, follow
`openspec-refine`, reading its `SKILL.md` rather than invoking it, as for
propose above. Where the change's autonomy resolves to `unattended` or
`full-unattended`, its question round asks nothing: each question becomes
a decision, scope `proposal`, recorded exactly as section 2 says for
propose's questions, `open` or `defaulted` by the change's `decisions:`
setting, and no grant is added that the person did not name.
Refine's architecture pass applies its recommendations through
`openspec-update`'s rules. Validate again as section 3 does, and commit
`refine.md` with what refine changed.

## 5. Apply

Where the run level is `full-unattended`, run `openspec-apply` on
the change with `--autonomy=full-unattended`, locally as well as online,
passing `--draft` through when the person gave it. Before the hand-off,
state in one line that the run will push and open a pull request, naming
the branch it will push, the one `git branch --show-current` prints, and
never `main`. Locally, check GitHub access first: `gh auth status` exits 0
and `git remote get-url origin` names a remote. Where the session has no
GitHub access -- no authenticated `gh`, no remote -- say so in that line
and hand off all the same: the run stops after the committed, archived
branch and reports that the push and the pull request are owed, as
[Without GitHub](../../../.agents/skills/change-workflow/references/full-unattended.md#without-github)
says. An earlier "don't push" still holds too: the run stops before the
push, with the push and the pull request owed; say so in that line.
Otherwise the run continues as
[the full-unattended reference](../../../.agents/skills/change-workflow/references/full-unattended.md)
says, through verify and archive to the pull request.

At a `supervised` tier (`strict`), or at any other run level, online it
runs `openspec-apply` on the change; locally it stops after the commit, made or offered, as section 3 says. The online
run stops where that level stops, and its stop report names the next
step.

## Decisions

The `--decisions=defaulted` flag, which `--autopilot` gives, makes `workflow write` write `decisions: defaulted` into the change's
`.openspec.yaml`, so every decision the run takes on its own -- a question
propose or refine would have asked, a judgment in the task loop -- is
recorded as `defaulted`: the run's recommendation, open to review and not
owed one, and no block on the archive. Whatever the line says, a granted
stop and a scope overflow stay `open`, and the walkthrough reviews them.
The pull request body lists each `defaulted` decision, merging the pull request accepts them, and `/opsx:walkthrough` (`openspec-walkthrough`) reviews them on the branch first where the person wants to.

## What it never does

Never merges a pull request, never enables auto-merge, never force
pushes, never pushes a branch other than the one it named, and never opens
more than one change.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, unless another skill's run is reading it; the steps it reads
inside its run print none, and it never acts on the suggestion.
