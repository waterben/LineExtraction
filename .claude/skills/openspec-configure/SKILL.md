---
name: openspec-configure
description: "Interview the person about how this repository runs its OpenSpec changes, one question at a time with the current value and a recommendation for each: the default tier (`fast`, `standard` or `strict`) and each tier's settings in .agents/workflow.toml, the default model profile and delegate in .agents/models.toml, the person's own overrides in the gitignored .agents/models.local.toml, and every key of .agents/preferences.toml, answered for the repository or in the gitignored .agents/preferences.local.toml; checks the registries and the preferences and shows the diff. Use only when the user starts it by its command or by naming it."
metadata:
  family: openspec
  module: openspec
  role: configure
  short-description: Interview the person and write how OpenSpec changes run here
disable-model-invocation: true
model: sonnet
effort: medium
---

Follow the attached canonical openspec configure skill:

@../../../.agents/skills/openspec-configure/SKILL.md
