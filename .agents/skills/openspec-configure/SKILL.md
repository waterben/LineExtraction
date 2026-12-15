---
name: openspec-configure
description: "Interview the person about how this repository runs its OpenSpec changes, one question at a time with the current value and a recommendation for each: the default tier (`fast`, `standard` or `strict`) and each tier's settings in .agents/workflow.toml, the default model profile and delegate in .agents/models.toml, the person's own overrides in the gitignored .agents/models.local.toml, and every key of .agents/preferences.toml, answered for the repository or in the gitignored .agents/preferences.local.toml; checks the registries and the preferences and shows the diff. Use only when the user starts it by its command or by naming it."
metadata:
  family: openspec
  module: openspec
  role: configure
  short-description: Interview the person and write how OpenSpec changes run here
disable-model-invocation: true
---

# openspec-configure

Sets the defaults every OpenSpec change in this repository starts from,
by asking the person rather than by having them edit two registries and a
preferences file by hand. Reachable as `/opsx:configure` (Claude Code), `/opsx-configure`
(Copilot) or `$openspec-configure` (Codex), alongside its own name. Run
it once after `init`, which may already have chosen the workflow and the
profile, and again whenever the team's way of working changes.

It writes five files and nothing else:

- `.agents/workflow.toml`, tracked: which workflow is the default, and
  each workflow's settings;
- `.agents/models.toml`, tracked: `default_profile` and `delegate`, the
  repository's defaults for everyone;
- `.agents/models.local.toml`, gitignored: the person's own profile,
  `delegate` and per-role models, which outrank the repository's;
- `.agents/preferences.toml`, tracked: the repository's answer for a
  preference key, which a standing answer reads (see
  [Standing answers](../../../.agents/skills/change-workflow/references/standing-answers.md));
- `.agents/preferences.local.toml`, gitignored: the person's own answer
  for a key, which outranks the repository's.

A change's own `.openspec.yaml` lines and a run's flags still outrank
everything written here; [Agent tooling](../../../docs/development/agent-tooling.md#workflows)
gives the order.

## Model

In Claude Code the turn that runs this step is already on its model: the
adapter `make agents` generates carries the `model:` and `effort:` the
default profile of `.agents/models.toml` gives the `configure` role, and
Claude Code switches to them for that turn, with no one typing `/model`.
A committed adapter cannot know the person's own
`.agents/models.local.toml`, so still resolve the model
`.agents/models.toml` recommends for this step:

```bash
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles configure
```

When the turn runs on another model, say so in one line --
"Recommended for configure: <alias> (<model ID>, effort <effort>); this
turn runs <its model ID, or unknown>" -- and carry on. Say it when the
turn's model is unknown too. This skill never refuses over a model: a
recommendation is not a gate, and only the person's `/model` moves the
whole session. If the resolver fails, skip the line and carry on. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model.
See [Agent tooling](../../../docs/development/agent-tooling.md#step-models).

## Before starting

Confirm the person started this skill in this turn, by its command or by
naming it: it writes the repository's defaults as theirs. If not, say so
and stop. Read `.agents/workflow.toml`, `.agents/models.toml` and, where
it exists, `.agents/models.local.toml`, and the values each key accepts:
the schema's own values for a workflow's settings, as
[Task format](../../../docs/development/task-format.md) lists them, the
profiles and `delegate` values the model registry defines, and the keys
and values of the preferences, as the table in
[Agent tooling](../../../docs/development/agent-tooling.md#preferences) lists
them. If `make workflow-check`, `make models-check` or
`make preferences-check` fails before anything is written, report it and
stop: an answer cannot be checked against a registry that is already
broken.

## The interview

Ask **one question at a time**. Each question names the key, its
**current value**, and a **recommendation** with its reason, so the
person can keep the value or accept the recommendation in a word.
Recommend from what the repository shows -- its CI, its stacks, how its
recent changes ran -- and say what you read. Skip a question the person
already answered in this session, and stop when they say so: what they
did not answer keeps its value.

In this order:

1. **The default tier**: the registry's workflows are the three speed
   tiers -- `fast` (the template's default: review every work package,
   the `poc` schema), `standard` (review every work package, the `lean`
   schema) or
   `strict` (review every task, supervised, the `strict` schema), the
   three tiers `openspec-propose --workflow=<tier>` applies. Show each tier's
   schema, cadence, level and the tier's profile, which
   `workflow write` writes into the changes proposed with it, from
   `uv run python -m tools.planning.workflow list`. A default reaches only
   a change on its own schema, and never chooses a change's schema: `fast`
   as the default reaches `poc` changes, while a `lean` change, which
   `openspec-propose` creates by default, keeps its schema's defaults
   unless it names a tier. For a change on its own schema that names
   no tier, the default applies to each setting the change does not
   name. Before the
   person chooses `fast` as the default, tell them this, since a `lean`
   change does not become a proof of concept; the guide in
   `docs/development/agent-tooling.md` says the same.
2. **Each tier's settings**, the default first, and the others only
   if the person wants to: the cadence (`loop`), the level (`autonomy`),
   the testing mode (`testing`),
   the `refine` setting and the `parallel` limit.
   Offer to leave a key out, so the schema's default applies.
   Never offer `full-unattended` as a tier's level: starting such a
   run is the request to open its pull request, so a person names it per
   change or per run, and `make workflow-check` rejects it here.
3. **The repository's default profile** (`default_profile`), with what
   each profile costs and where it puts the strong model, from the
   comments in `.agents/models.toml`. Never offer or recommend
   `frontier`: it names an `opt_in` model, `make models-check` rejects it
   as the default, and a person names it per change or per run.
4. **`delegate`**: whether the loop's implementer, and verify and
   archive inside a run, start as subagents on their own models (`auto`)
   or run in the conversation (`off`).
5. **The person's own overrides**: a profile, a `delegate` or a model
   for one role that should hold for them only. These go to
   `.agents/models.local.toml`, never to a tracked file -- a personal
   preference in a tracked registry becomes everyone's default.

6. **The preferences**: run

   ```bash
   uv run python -m tools.planning.preferences list
   ```

   and take every key it prints, one at a time, in the order it prints
   them: the key, its current value and the key's source (`local`,
   `tracked` or `default`, as the third column says; a value the person
   stated this session outranks what `list` shows), the values it accepts,
   and a recommendation. Where the source is `local`, say that the
   repository answer does not reach this person while their local line sets
   the key, and offer `remember` to change that line.

   - For a standing answer, give a recommendation of `ask`, the default that
     keeps the question, wherever nothing in the repository's history or in
     this session shows the person answers that question the same way every
     time. Recommend another value only on that evidence, and say what you
     read.
   - `suggest.mode` is not a standing answer. Recommend keeping the value
     it has, and name the other values it accepts.

   Offer only the keys and values `list` prints and the table accepts. No
   standing answer covers a push, a pull request, a merge, a credential-looking
   value, a never-commit path, a gate or a prerequisite; when the person
   asks for one, decline it, as
   [Answers that are never offered](../../../.agents/skills/change-workflow/references/standing-answers.md#answers-that-are-never-offered)
   states, and offer no key or value outside the registry in its place.

Ask before writing whether an answer is for the repository or for the
person alone whenever it could be either. For a preference, the repository's
answer goes to `.agents/preferences.toml` and the person's to
`.agents/preferences.local.toml`.

## Writing

Change only the keys the person answered, in place, keeping every
comment and every other line: a rewritten registry hides the answer in
noise. Create `.agents/models.local.toml` only when the person gave an
override, in the format [Agent tooling](../../../docs/development/agent-tooling.md#step-models)
shows.

A preference answer for the repository changes that key's line in
`.agents/preferences.toml` in place, and only that line. A preference
answer for the person alone is written with

```bash
uv run python -m tools.planning.preferences remember <key> <value>
```

from the repository root, which writes `.agents/preferences.local.toml`
and creates it when it is missing; never edit that file by hand and never
write a personal answer to the tracked file. A key the person did not
answer keeps its value, in both files. The tracked edit is left
uncommitted, like every tracked file this skill changes, and it leaves the
tree dirty, so `openspec-apply` refuses to start until the person commits
or reverts it; say so when the edit is made.

Two copies follow the tracked registries and change with them:

- the generated adapters carry the default profile's models, so after
  `default_profile` changes, run `make agents`;
- the table of workflows in [Agent tooling](../../../docs/development/agent-tooling.md#workflows)
  is the registry row by row, so after a workflow's `schema`, `loop`,
  `autonomy` or `testing` changes, edit its row to match, `-` where the
  workflow leaves the key out.

Then check all of it:

```bash
make workflow-check
make models-check
make preferences-check
make agents-check
uv run pytest tools/planning/tests/test_workflow.py
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles configure,implement,review
```

The last one reads `.agents/models.local.toml` and reports a malformed
override by its file. `make preferences-check` reads both preference files and reports a key
or value the registry does not declare. Fix and re-check until every check
passes, then show the diff of the tracked files and the content of
`.agents/models.local.toml` and `.agents/preferences.local.toml`.

## Finish

Say what changed and what each change does to the next change proposed
here. This skill never proposes, refines or runs a change, and never
commits on its own; committing the tracked files follows the session's
own rules.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, and never acts on the suggestion.
