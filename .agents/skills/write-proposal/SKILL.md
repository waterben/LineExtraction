---
name: write-proposal
description: "Write a planning proposal: explore one idea against the repository's real state and write the result from a template to docs/planning/<slug>.md -- problem, evidence, options, recommendation, scope, risks, open questions, next step -- for a person to review before any task is planned. Use when asked to create, write or draft a proposal, or to write up an exploration. Plans no work and creates no change, spec or task."
metadata:
  module: agents
  role: explore
  short-description: Write a planning proposal for a person to review before anything is planned
---

# write-proposal

Turns an idea, or an exploration already held in the conversation, into a
planning proposal: one file a person reads, edits and approves before any
work is planned. It is the written form of an exploration, not a plan:
no work packages, no tasks, no settings.

## 1. Investigate

Read what the idea touches: the relevant source, the tracked documents
under `docs/` and the ADRs under `docs/adr/`.
Read `openspec/specs/`, the capabilities that already exist, and any open
change under `openspec/changes/` (`openspec list`) that covers related
ground.
When the conversation already explored the idea, start from what it
found and check its claims against the tree rather than repeating the
search.

Compare credible options with evidence from the repository -- existing
patterns, prior art, constraints -- rather than from first principles,
and keep what the code shows apart from what is assumed. Ask the person
only what the repository cannot answer and the proposal cannot leave
open; everything else goes in its Open questions, each with a recommended
answer.

## 2. Write the file

Copy
[the template](../../../.agents/skills/write-proposal/references/template.md)
to `docs/planning/<slug>.md`, the slug a few kebab-case words naming the
change, and fill every section. A section with nothing to say says so in
one line rather than being dropped, so a reviewer can tell an empty
section from a forgotten one. Keep it to what a person needs to decide:
a page or two, not a design document.

Give each claim about the repository its `path:line`. Fill the Next
step section's size and risk signals from what the investigation found,
so the planning step can judge the work from the proposal alone.
Name there the schema (`lean`, `poc` or `strict`) and the model profile
the signals point to, so `openspec-propose` can take them or say why
not.

## 3. Where the file lives

`docs/planning/` is tracked, on the branch that will execute the
proposal, because an online session and a reviewer see only what the
branch carries. It never reaches `main`: `make proposals-check`, in
`make test`, fails while any file is left there, and a draft pull
request, which runs lint only, can carry one for review. Before the
branch's pull request is ready, the file leaves the directory: to the
gitignored `docs/untracked/`, where the person keeps it for reference,
or into the planned work that executes it.
`openspec-propose` does the second, moving it into the change folder as
`planning.md`, where it is archived with the change.

## 4. Finish

Report the file's path, the recommendation in one line, and the open
questions that matter most. Say what comes next: the person reviews and
edits the proposal, and asks for planning when it is ready
-- `openspec-propose` (`/opsx:propose`) on this file, which only a person
starts --
and nothing is planned before that. This skill never creates a change,
a spec or a task, never commits on its own, and never edits a file other
than its proposal.
This skill, under `suggest.mode`, names the next command as
[the next-step rule](../../../.agents/skills/change-workflow/references/next-step.md)
sets out, and never acts on the suggestion.

## Model

In Claude Code the turn that runs this skill is already on its model:
the adapter `make agents` generates carries the `model:` and `effort:`
the default profile of `.agents/models.toml` gives the `explore` role.
This skill states no model line of its own: a proposal is read and
revised by a person before anything runs on it.
