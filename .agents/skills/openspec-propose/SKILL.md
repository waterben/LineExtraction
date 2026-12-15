---
name: openspec-propose
description: "Turn a feature request or a planning proposal into a strictly valid OpenSpec change: a proposal and, by the schema it picks, specs, a design, work packages and tasks, asking only what the repository and the proposal cannot answer. Splits work too big for one pull request into ordered changes. Use only when the user starts it by its command or by naming it; a plain request for a proposal goes to write-proposal. Never implements or archives, and commits only under a `propose.commit` answer of `commit`."
metadata:
  family: openspec
  module: openspec
  role: propose
  short-description: Turn one feature request into a strictly valid OpenSpec change
disable-model-invocation: true
---

# openspec-propose

Turns a feature request, or a planning proposal a person has reviewed,
into an OpenSpec change under `openspec/changes/<name>/`, ready for
`openspec-apply`. Reachable as `/opsx:propose` (Claude Code),
`/opsx-propose` (Copilot) or `$openspec-propose` (Codex), alongside its
own name.

## Before starting

Confirm the person started this skill in this turn, by its command or by
naming it: task planning starts only when someone asks for it. A plain
request to create or write a proposal is not that request -- it goes to
`write-proposal`, which writes a planning proposal for review and plans
nothing. A harness that does not honor `disable-model-invocation` can
still surface this skill unasked; if there is no such request in this
turn, say so and offer `write-proposal` instead of running.
`openspec-ship` reads this skill as part of its own run, and that run
counts as the request.

When the person names a planning proposal -- a file under
`docs/planning/`, written by `write-proposal` -- or the branch carries
exactly one, it is this run's input: read it whole before section 1.
Its recommendation, scope and non-goals, risks and next step stand as
the person reviewed them, so the size check takes its shape, the schema
choice its suggestion and the profile recommendation its signal unless
the repository shows them wrong, which the report then says. Its open
questions are the first ones section 5 asks, each with the proposal's
recommended answer. Where the branch carries several proposals and the
person named none, ask which one.

This skill runs `make openspec-status` before it writes a change. The
report lists each change left unfinished, unverified or unarchived, in the
working tree, on a local branch and on `origin/main` as last fetched, and
reads git alone. Where it lists a change, name each in one line with its
state, then go on. The skill never refuses or asks because of the report: it
shows what an earlier session left, and the person decides what to do with
it. Where it prints `No open changes.`, say nothing of it.

## Model

In Claude Code the turn that runs this step is already on its model: the
adapter `make agents` generates carries the `model:` and `effort:` the
default profile of `.agents/models.toml` gives the `propose` role, and
Claude Code switches to them for that turn, with no one typing `/model`.
A committed adapter cannot know the person's own
`.agents/models.local.toml` or a change's `profile:` line, so still
resolve the model `.agents/models.toml` recommends for this step:

```bash
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles propose
```

When the turn runs on another model, say so in one line --
"Recommended for propose: <alias> (<model ID>, effort <effort>); this
turn runs <its model ID, or unknown>" -- and carry on. Say it
when the turn's model is unknown too: a step that cannot tell its own
model cannot tell whether it differs, and that is the case where the line
is worth most. This skill never refuses over a model: a recommendation is
not a gate, and only the person's `/model` moves the whole session.
If the resolver fails, skip the line and carry on. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model. See
[Agent tooling](../../../docs/development/agent-tooling.md#step-models).

## Standing answers

This skill declares one, read as
[standing-answers.md](../../../.agents/skills/change-workflow/references/standing-answers.md)
sets out: resolve the key, act without asking where the value is not `ask`,
and print the record line it gives.

`propose.commit` stands in for the offer to commit the change this skill
wrote:

- `ask`, the default: offer the commit, as "8. Finish" says.
- `commit`: commit the change folder locally, without a request.

The `commit` answer covers the change folder only: `openspec/changes/<name>/`,
every file this run wrote in it, and the removal of the planning proposal it
moved in as `planning.md` where that proposal was tracked, so the commit does
not leave `docs/planning/<slug>.md` deleted in the tree. It commits on the
current branch, by naming those paths and no other file -- the backlog edit
the size check made stays out of it -- never on `main`, and never a push, a
pull request, a merge, an amend or a rebase. On `main`, resolve the key with
`--session=ask`, so it prints no record line and the commit is offered as
without the key. `openspec-ship` reads this key for its own local commit of
the change it proposed where the tier's level is not `unattended`,
whose start covers that commit itself, and declares none.

Where `propose.commit` resolved to `ask` and the person said yes to the commit,
the skill offers to remember the commit answer, as
[the remember offer](../../../.agents/skills/change-workflow/references/standing-answers.md#the-remember-offer)
sets out.

## 1. Check the request's size first

This is the default entry point for all planned work. A change small
enough to state fully in the request needs no change folder at all -- say
so and stop. Everything else is proposed here.

One change fits one branch and one pull request. When the request is
larger -- several ordered steps, a golden re-baseline or data-contract
gate, a component-boundary change -- split it before writing anything:

- Propose an ordered list of changes, each fitting one branch and one
  pull request, naming what each one delivers and which earlier change it
  depends on. A gate falls between two changes, never inside one. A
  direction change the rest depends on -- a product decision that belongs
  in a tracked document under `docs/` or an ADR under `docs/adr/` -- is
  the first change of its own.
- Once the user agrees to the split, add the sequence to
  `docs/internal/backlog.md`, in order, so it survives the merge of any
  one change. Tracked, not the gitignored planning home: an online session
  and a fresh clone see only what `main` carries.
- Then write only the first change (or the one the user picks) below.
  Each later change is proposed when its turn comes, against the specs
  the earlier ones left behind.

A change that moves a component boundary updates the tracked document
that describes that boundary -- the component's `ARCHITECTURE.md`, or
the document under `docs/` that draws it -- in that same change.

## 2. Branch

If the current branch is `main` (or the remote's default branch), say so
and suggest a branch name from the feature. Create the branch only if the
user asks; this skill does not create branches on its own.

## 3. Pick the schema and create the change

Before anything is written, check the paths the change plans to touch against
the overlay's strict paths. Take them from the request, or from the planning
proposal's Impact list where one is named, and run
`uv run python -m tools.agents.project_overlay match <path>...` over them. A
`strict` line in its output means a path matches `[paths].strict` in
`.agents/project.toml`, and the change is planned on `strict`, naming the path
that decided it. A non-zero exit stops the run with nothing written, and its
output names the finding. A request that names no path gets no match here; the
task loop's stop catches a strict path that planning missed.

A strict path decides the schema over a tier. A tier the person passed with
`--workflow=<tier>` whose schema is not `strict` is refused, naming the path,
with nothing written. A tier a caller applied as its own default -- `openspec-ship`
without `--workflow`, or a `/plan:*` command -- yields: the change is created on
`strict` with no `workflow:` line, so it takes the `strict` schema's settings,
the default tier's grants and decisions are not carried over, a
`--decisions=<value>` a caller passed is dropped with them, since `workflow
write` does not run, and the report names the path and says so.

When the person passes `--workflow=<tier>`
(`uv run python -m tools.planning.workflow list` shows them: `fast`,
`standard` and `strict`), the tier decides the schema, unless a strict path
did above, and the choice below is skipped; a `/plan:*` command passes no `--workflow` and runs the default tier.
Refuse `--preset`, with a message naming `--workflow`, and create nothing.
Check the tier against that list before anything is written, so an unknown
tier stops the run with nothing created. Then create the change on the tier's
schema and run
`uv run python -m tools.planning.workflow write <tier>
openspec/changes/<name>`, which writes its `workflow:` line and its
`profile:` line where the tier sets one, and its `grants:` and `decisions:`
lines where it or the person's `--decisions=<value>` sets them, in place of the
separate lines this section otherwise writes on request. A `fast` tier's
change still gets `skip_specs: true`. The one-line choice below then names the
tier and the settings it set. If `workflow write` refuses, remove the change
folder just created, stop the run, and say so.

Without a tier, and where no strict path decided the schema, create the change on `lean` unless one of two cases
applies:

- the request asks for a proof of concept, which gets `poc`;
- the change puts behavior under characterization, re-baselines a golden
  or another recorded contract, changes a parser or writer for a recorded
  data format, is a migration step, or moves a component boundary, which
  gets `strict`.

Say which schema you picked and why in one line of the report.

Run `openspec new change <kebab-case-name>` for `lean`, the project's
default, or add `--schema poc` or `--schema strict`, the name derived from
the feature. A `poc` change sets `skip_specs: true` in its
`.openspec.yaml`, since it has no spec deltas.

With a planning proposal as input, move it into the new change folder as
`planning.md` right after creating the folder -- `git mv` when it is
tracked, a plain move otherwise -- so it is archived with the change and
`docs/planning/` no longer holds it: `make proposals-check` fails while a
proposal is left there. The change's own proposal then states the why and
the decisions in its own words, taken from `planning.md`, which stays
the record of the options considered; it never links the file from
anything outside the change folder.

The tier that applies, else the schema, sets how the change runs:
its review cadence and its autonomy level. State both in the same line
as the schema, as `uv run python -m tools.planning.change_settings
resolve openspec/changes/<name>` prints them, with their sources -- the
schemas alone would have `lean` review per work package and run
unattended, `poc` not review and run unattended, `strict` review per
task and run supervised, and the repository's default tier may set
other values for its schema. Write a `loop:` or `autonomy:` line into
the change's `.openspec.yaml` only when the person asked for something
other than what the resolver prints, and say in that line that they
did; `make task-format-check` rejects a value the settings do not
accept. A tier the person passes is written by `workflow write` above, so every
later step takes that tier's values rather than the repository's default; state
the settings as the resolver prints them with it. Where the person passed none,
write no `workflow:` line. `make task-format-check` reports a workflow the
registry does not define or one on another schema, and a tier on another schema
than the change's is refused by `workflow write`. The model profile the change's steps run on is written at the
end (section 7), as a `profile:` line: the one the person named, the one
their tier set, or otherwise the one this skill recommends. The check
does not read that line, so an unknown name is reported where it is used,
by `tools/agents/step_models.py`.

## 4. Write each artifact in the order OpenSpec asks for

Run `openspec status --change <name> --json` and take the artifacts it
reports ready, in that order. For each one, run
`openspec instructions <artifact> --change <name> --json` and write the
file from its `template`, `context` and `rules` -- these already carry
this repository's own conventions through `openspec/config.yaml`; do not
restate them by hand.

Once the proposal's What Changes section is written, name the documents
the change makes stale, before the specs (on `poc`, before the tasks):

```bash
uv run python -m tools.agents.doc_impact --path <path> ... --term <name> ...
```

`tools/agents/doc_impact.py` is that lister; run it from the repository
root. Pass `--path` for every path the change plans to touch, and
`--term` for every name a reader would search for: a Makefile target, a
flag (as `--term=--flag`, since a separate value starting with `-` fails
in argparse), a command name. A changed skill is found by its `--path`,
not as a term, because a term gets the plain match and would list every
document that uses the skill's name as an ordinary word.

Record the terms you passed in the proposal's Impact list, on a
`Lister terms:` line next to the documents they found, so that
`openspec-update`, the reviewer and `openspec-verify` re-run the lister
with the same terms.

Read each document the command lists. One the change would leave
describing old behavior goes on the proposal's Impact list as made stale,
and gets a task in the work package whose behavior it describes -- never
in a final documentation work package. One that is still accurate is
left out, or named only as staying accurate, so that `openspec-update`
and `openspec-verify` can tell it from one made stale.

## 5. Ask only what the repository cannot answer

After the proposal and the specs (on `poc`, the proposal alone) exist,
ask the questions whose answers would change the specs, the design or
the Decisions section, or the tasks -- at most five, one at a time. A
question the planning proposal already answers, in its recommendation
or in an open question the person left with its recommended answer, is
not asked again.
Record each answer in the artifact it changes, not only in the
conversation.

One caller replaces this section: `openspec-ship`, where the change's
autonomy resolves to `unattended` or `full-unattended`, asks nothing and
records each question that would have been asked as an `open` decision,
or a `defaulted` one where the change's `decisions:` setting is
`defaulted`, instead. Started on its own, this skill asks as written above.

## 6. Write the decisions, work packages and tasks

A `lean` or `poc` proposal has a `## Decisions` section in place of a
design document. A decision that constrains work after the change merges
becomes an ADR under `docs/adr/`, written by a task of the change and
linked from the section; one that ends with the change is a line there.

Write `tasks.md` in the shared task format
(`docs/development/task-format.md`). On `lean` and `poc`, each group is a
work package, `## N. WP-NNN <title>`, with a `Depends:` line -- naming a
task, `N.M`, rather than its whole work package where only that much is
needed, so a parking in a later task holds nothing it need not -- and, on
`lean`, a `Covers:` line naming the requirements it implements, which a
`lean` change that sets `skip_specs: true` leaves out; each task
is `- [ ] N.M <title>` with `Test:`, `Change:` and `Validate:`
sub-bullets. On `strict`, write one `workpackages/WP-NNN-<slug>.md` per
group first, with its task blocks, and then `tasks.md` as their one-line
index. `openspec/config.yaml`'s rules state this to each step; follow
what it returns.

Plan each task's `Validate:` as the smallest existing command that covers
the task's change and its direct consumers, in one invocation where
practical, or `none -- <reason>` where no check covers it.
`make check` in a task needs a reason in the change, and so does an
end-to-end run: CI's
`gate` job runs `make check` on every push of the pull request once it
is ready for review. Do not
write a work package that exists only to repeat evidence other tasks
already produce.

Once the tasks exist, run the matcher a second time, over every task's
`Change:` paths in `tasks.md` (or, on `strict`, in its work-package files):
`uv run python -m tools.agents.project_overlay match <path>...`. Where it
prints a `strict` line and the change is not on `strict`, stop before any
hand-off, `openspec-ship`'s included, and report the path. Do not recreate the
change: which schema it takes is the person's choice.

## 7. Recommend the profile

Once the tasks exist, the change's size and risk are on paper, so this is
where its model profile is chosen. A profile the person named, or a
tier the person named, stands -- a tier a caller applied as its own
default, as `openspec-ship` does without `--workflow`, is not one the person
named, and the caller says so: write it, or leave the line `workflow
write` wrote. Otherwise recommend one of the profiles
`uv run python -m tools.agents.step_models check` holds the registry to,
from what the artifacts record. A profile is recommended only where the
registry holds it.

| Profile | When the change is |
| --- | --- |
| `economy` | ordinary and low-risk: a pattern the repository already has, applied again, with few work packages |
| `guarded` | new behavior with clear, simple tasks, where Haiku can type each one: several work packages or spec deltas, or work across modules, yet each task says exactly what to build |
| `balanced` | new behavior that needs a careful hand: several work packages or spec deltas, work across modules, or an implementation that is itself hard -- an intricate algorithm, concurrency, a parser, a data change -- so Opus plans and reviews and Sonnet types it; the default where the signals disagree |
| `best` | a risk in the design itself: on `strict`, a migration step, a compatibility promise, a boundary move, or security-sensitive code |

| Profile | When the change is |
| --- | --- |
| `light` | mechanical and fully specified: no spec delta or only a small one, no new module, every task's `Change:` a few known paths and its `Test:` an existing pattern -- documentation, configuration, a rename, a well-trodden addition |
| `strong` | new behavior across several modules or capabilities, where the planning and the checks need the strongest judgment too |

Never recommend `frontier`, nor Fable or any other model the registry
marks `opt_in`, and never suggest switching to one. `frontier` puts Fable
on the steps that decide the design; it is written only when the person
asked for it, or for Fable, while this change is planned -- and then it
is a profile the person named, like any other. A person who wants Fable
for one step only names it on that step's command instead
(`--set <role>=fable`); the change does not record that.

Write the choice as the change's `profile:` line and as one line in the
proposal's Decisions section (on `strict`, in the design's), `Profile
<name>: <the signals that decided it>`, so a later session, which reads
neither this conversation nor the person's local file, runs the change on
what its proposal judged it needs: `openspec-apply` checks it before its
first task. Name the profile and its reason in the report.

## 8. Finish

Finish only once `openspec validate <name> --strict` and
`make task-format-check` both pass.

Report the change's folder, the planning proposal it moved in as
`planning.md` if it had one, and what, if anything, is still open. Say what runs next:
`openspec-refine` (`/opsx:refine`), which records whether the change is
ready to run unattended -- `openspec-apply` refuses an unrefined change
whose `refine:` setting resolves to `required`, as it does on `strict` --
or first `openspec-grill` (`/opsx:grill`) where the plan is still soft;
then `openspec-apply`. This skill never implements a task, and never
re-initializes the project or archives a change. It commits nothing unless
the person asks, the session's own default covers it, or `propose.commit`
resolves to `commit`. Locally, resolve it first: under `ask`, offer the commit
of the change folder and make it only on request, like any other change;
under `commit`, make it without asking, as "Standing answers" says, print the
record line, and report the commit with the change's folder. Where the size
check edited `docs/internal/backlog.md`, the report names the backlog edit as
left uncommitted and offers its commit, as under `ask`. In an online session
the session default in `AGENTS.md` covers the commit. Where another skill's
run is reading this one, as `openspec-ship`'s does, that skill makes the
commit, or offers it, at its own step, and this step makes and offers none.

Without `--workflow`, the report names the tier whose schema is the
one picked -- `fast` for `poc`, `strict` for `strict` and `standard` for
`lean` -- with one line on why it fits, and says it did not apply that
tier: the change keeps the settings the resolver printed. Where a strict path
decided the schema, the report names that path instead of a tier.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, unless another skill's run is reading it, and never acts on
the suggestion.
