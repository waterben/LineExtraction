---
name: openspec-archive
description: "Land a verified OpenSpec change: merge its spec deltas into openspec/specs/ and retire its change folder, only once openspec-verify has cleared the current commit with no CRITICAL finding, every task is ticked, no decision is open and, for a stacked change, every cut is an ancestor of origin/main. Offers the resulting commit and makes it only under the archive.commit standing answer. Use only when the user starts it by its command or by naming it in that turn."
metadata:
  family: openspec
  module: openspec
  role: archive
  short-description: Land a verified OpenSpec change, merging its spec deltas and retiring its folder
disable-model-invocation: true
model: haiku
effort: medium
---

Follow the attached canonical openspec archive skill:

@../../../.agents/skills/openspec-archive/SKILL.md
