---
name: openspec-explore
description: "A thinking partner for one feature idea before it becomes an OpenSpec change: reads the code and the existing specs, compares options with evidence, and suggests one change or a split, offering to write the session up with write-proposal. Never creates a change of its own."
metadata:
  family: openspec
  module: openspec
  role: explore
  short-description: Think through one feature idea before it becomes a change
---

# openspec-explore

Investigate one feature idea against this repository's real state, before
committing it to a change. Read the relevant source, `openspec/specs/`
(the tracked capabilities that already exist) and any open change under
`openspec/changes/` (`openspec list`, `openspec show <name>`) that might
already cover related ground.

Compare credible options with evidence from the repository -- existing
patterns, prior art, constraints -- rather than from first principles.
State assumptions separately from what the code actually shows.

End by saying what fits: one OpenSpec change through `openspec-propose`,
if this fits one branch and one pull request; an ordered sequence of
changes, each proposed in turn through `openspec-propose`, if it needs
several ordered steps, crosses a golden re-baseline or data-contract
gate, or changes a component boundary -- sketch the split, with a gate
always falling between two changes; or no change at all, if it is small
enough to state fully in the request.

Then offer to keep the session: `write-proposal` writes it up as a
planning proposal under `docs/planning/`, for the person to review and
refine before anything is planned. Task planning -- `openspec-propose` --
starts only when the person asks for it by name or command, so never
start it from here.

Write nothing to `openspec/changes/`. This skill never creates a change
and produces no artifact of its own -- its output is the discussion and
the recommendation, and the proposal file only when the person takes the
offer and `write-proposal` writes it.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, and never acts on the suggestion.

## Model

In Claude Code the turn that runs this step is already on its model: the
adapter `make agents` generates carries the `model:` and `effort:` the
default profile of `.agents/models.toml` gives the `explore` role, and
Claude Code switches to them for that turn, with no one typing `/model`.
A committed adapter cannot know the person's own
`.agents/models.local.toml` or a change's `profile:` line, so still
resolve the model `.agents/models.toml` recommends for this step:

```bash
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles explore
```

When the turn runs on another model, say so in one line --
"Recommended for explore: <alias> (<model ID>, effort <effort>); this
turn runs <its model ID, or unknown>" -- and carry on. Say it
when the turn's model is unknown too: a step that cannot tell its own
model cannot tell whether it differs, and that is the case where the line
is worth most. This skill never refuses over a model: a recommendation is
not a gate, and only the person's `/model` moves the whole session.
If the resolver fails, skip the line and carry on. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model. See
[Agent tooling](../../../docs/development/agent-tooling.md#step-models).
