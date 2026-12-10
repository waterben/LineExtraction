---
name: openspec-grill
description: "Interview the person about a planning proposal or an OpenSpec change, one question at a time with a recommended answer for each, answering from the code whatever the code can answer, until no branch of the plan is left open; writes each answer into the artifact it changes and ends with what is still open and whether the change looks ready for an unattended run. Use only when the user starts it by its command or by naming it."
metadata:
  family: openspec
  module: openspec
  role: grill
  short-description: Interview the person until no branch of the plan is left open
disable-model-invocation: true
model: sonnet
effort: high
---

Follow the attached canonical openspec grill skill:

@../../../.agents/skills/openspec-grill/SKILL.md
