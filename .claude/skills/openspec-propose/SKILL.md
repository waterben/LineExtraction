---
name: openspec-propose
description: "Turn a feature request or a planning proposal into a strictly valid OpenSpec change: a proposal and, by the schema it picks, specs, a design, work packages and tasks, asking only what the repository and the proposal cannot answer. Splits work too big for one pull request into ordered changes. Use only when the user starts it by its command or by naming it; a plain request for a proposal goes to write-proposal. Never implements or archives, and commits only under a `propose.commit` answer of `commit`."
metadata:
  family: openspec
  module: openspec
  role: propose
  short-description: Turn one feature request into a strictly valid OpenSpec change
disable-model-invocation: true
model: sonnet
effort: high
---

Follow the attached canonical openspec propose skill:

@../../../.agents/skills/openspec-propose/SKILL.md
