---
name: openspec-apply
description: "Run an OpenSpec change's tasks.md task by task, one commit per reviewed scope, after a fresh-context review whose fixes and records ride that commit, stopping on its own at a gate, a decision, or the end. Use only when the user starts it by its command or by naming it: every run commits its reviewed scopes by design, under a documented exception to the repository's own commit-consent rule."
metadata:
  family: openspec
  module: openspec
  short-description: Run an OpenSpec change's tasks through the task loop, one commit per reviewed scope
disable-model-invocation: true
---

Follow the attached canonical openspec apply skill:

@../../../.agents/skills/openspec-apply/SKILL.md
