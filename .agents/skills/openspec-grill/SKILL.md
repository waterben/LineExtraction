---
name: openspec-grill
description: "Interview the person about a planning proposal or an OpenSpec change, one question at a time with a recommended answer for each, answering from the code whatever the code can answer, until no branch of the plan is left open; writes each answer into the artifact it changes and ends with what is still open and whether the change looks ready for an unattended run. Use only when the user starts it by its command or by naming it."
metadata:
  family: openspec
  module: openspec
  role: grill
  short-description: Interview the person until no branch of the plan is left open
disable-model-invocation: true
---

# openspec-grill

A deliberate interview for a plan that is still soft: a planning
proposal under `docs/planning/`, or a change under `openspec/changes/`.
Reachable as `/opsx:grill` (Claude Code), `/opsx-grill` (Copilot) or
`$openspec-grill` (Codex), alongside its own name. It is optional: run
after the proposal, or after refine when its verdict or the person's own
doubt says the plan needs more.

Refine's question round asks only what would stop an unattended run, in
one batch. This goes deeper: it walks the plan's decision tree with the
person, branch by branch, until nothing is left open.

## Model

In Claude Code the turn that runs this step is already on its model: the
adapter `make agents` generates carries the `model:` and `effort:` the
default profile of `.agents/models.toml` gives the `grill` role, and
Claude Code switches to them for that turn, with no one typing `/model`.
A committed adapter cannot know the person's own
`.agents/models.local.toml`, so still resolve the model
`.agents/models.toml` recommends for this step:

```bash
uv run python -m tools.agents.step_models resolve --harness claude \
    --roles grill
```

When the turn runs on another model, say so in one line --
"Recommended for grill: <alias> (<model ID>, effort <effort>); this
turn runs <its model ID, or unknown>" -- and carry on. Say it when the
turn's model is unknown too. This skill never refuses over a model: a
recommendation is not a gate, and only the person's `/model` moves the
whole session. If the resolver fails, skip the line and carry on. In Codex or Copilot, resolve the same way with `--harness codex` or
`--harness copilot`; no adapter moves their turn, so the line compares
with the session's model.
See [Agent tooling](../../../docs/development/agent-tooling.md#step-models).

## Before starting

Confirm the person started this skill in this turn, by its command or by
naming it; if not, say so and stop. Resolve what to grill: the proposal
or change the person named, or the only one the branch carries -- ask
which when there are several. Read it whole, and the code and specs it
touches.

## The interview

Walk the plan's open branches, most consequential first: scope edges,
failure modes, compatibility and migration, data, the test approach,
what "done" looks like, and anything the plan assumes without saying.

- Ask **one question at a time**, each with a **recommended answer** and
  the reason for it, so the person can accept it in a word.
- Answer from the code whatever the code can answer -- an existing
  pattern, a caller, a constraint -- and say so rather than asking it.
- Follow an answer where it leads before moving to the next branch: an
  answer that opens a new question gets that question next.
- Stop a branch once its answer is settled; never re-ask a settled one.

Write each answer straight into the artifact it changes, as it is
given, not at the end:

- in a planning proposal, the section it settles -- the Recommendation,
  the Scope and non-goals, the Risks -- and the question removed from
  its Open questions, or marked answered;
- in a change, the proposal's Decisions section or the artifact it
  changes, through `openspec-update`'s rules, and `decisions.md` as an
  `accepted` entry, scope `proposal`, with `What:` the answer, `Why:` the
  question and a `Reviewed: <date> -- answered in grilling` line. Check
  the file with
  `uv run python -m tools.planning.decisions check openspec/changes/<name>`.

The person can end the interview at any point; what is unanswered stays
open, recorded as such.

## Finish

List what is still open, and say whether the plan looks ready for an
unattended run and why. For a change, recommend `openspec-refine` next
for the readiness verdict `openspec-apply`'s gate reads; for a planning
proposal, `openspec-propose` once the person approves it. This skill
never creates a change, never implements a task and never commits on its
own.

This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, and never acts on the suggestion.
