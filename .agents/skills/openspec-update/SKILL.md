---
name: openspec-update
description: "Revise an existing OpenSpec change when a requirement moved or the implementation taught something, without losing finished work. Use on a change openspec-propose already created; never on a new idea (use openspec-propose) or a task already ticked (that becomes a new task instead)."
metadata:
  family: openspec
  module: openspec
  role: update
  short-description: Revise an existing OpenSpec change without losing finished work
---

# openspec-update

Revises an existing `openspec/changes/<name>/` when the requirement moved
or something learned while implementing changes what the change should
say. Reachable as `/opsx:update` (Claude Code), `/opsx-update` (Copilot)
or `$openspec-update` (Codex), alongside its own name.

## Model

In Claude Code the turn that runs this step is already on its model: the
adapter `make agents` generates carries the `model:` and `effort:` the
default profile of `.agents/models.toml` gives the `update` role, and
Claude Code switches to them for that turn, with no one typing `/model`.
A committed adapter cannot know the person's own
`.agents/models.local.toml` or a change's `profile:` line, so still
resolve the model `.agents/models.toml` recommends for this step. The change carries its own `profile:` line, so read the
change's settings first and pass the profile they report:

```bash
uv run python -m tools.planning.change_settings resolve openspec/changes/<name>
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles update --change-profile <the profile that printed>
```

Leave `--change-profile` off where the `profile` line printed `-`: the
change names no profile, and the person's own profile and then the
registry's default apply.

When the turn runs on another model, say so in one line --
"Recommended for update: <alias> (<model ID>, effort <effort>); this
turn runs <its model ID, or unknown>" -- and carry on. Say it
when the turn's model is unknown too: a step that cannot tell its own
model cannot tell whether it differs, and that is the case where the line
is worth most. This skill never refuses over a model: a recommendation is
not a gate, and only the person's `/model` moves the whole session.
If the resolver fails, skip the line and carry on. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model. See
[Agent tooling](../../../docs/development/agent-tooling.md#step-models).

## What changed, and why

Start from what prompted the revision: a requirement that moved, a
question answered differently than assumed, or something the
implementation revealed. Re-read every artifact the change already has
before deciding what to touch.

## Revise only what the new information touches

For each artifact that needs a change, run
`openspec instructions <artifact> --change <name> --json` the same way
`openspec-propose` does, and revise using its `context` and `rules`.
Leave everything else as it is.

**Never untick or delete a ticked task.** Work that must change because of
what prompted this revision becomes a new task, appended to the right
group in `tasks.md`, in the shared task format
(`docs/development/task-format.md`). On `strict`, add the new task both to
the index and to its work package, as a task block in its `## Tasks`
section. The history of what was already done stays intact.

**Re-run the document lister.** When a revision adds a path the change
touches or a name a reader would search for, run
`tools/agents/doc_impact.py` again with `--path` and `--term` the way
`openspec-propose` does, over every path the change now touches and the
recorded terms from the Impact list's `Lister terms:` line plus any new
one. Add a new term to that line. Then act on each listed document
not already on the Impact list as made stale that the change, as
revised, would leave describing old behavior -- including one the list
names only as staying accurate: it goes on the Impact list as made stale
and becomes a new task under the rule above, in the work package whose
behavior it describes. The made-stale entry replaces the accurate one.

Record the reason for the revision in a dated "Revisions" section -- what
prompted it, and what changed because of it -- in `design.md`, or, on
`lean` and `poc`, which have none, at the end of the proposal.

## Finish

Finish only once `openspec validate <name> --strict` and
`make task-format-check` both pass -- the same two things
`openspec-propose` ends on.

Report what changed and why. This skill never implements a task, never
commits, and never re-initializes the project or archives a change.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, unless another skill's run is reading it, and never acts on
the suggestion.
