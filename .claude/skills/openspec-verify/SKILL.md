---
name: openspec-verify
description: "Check an OpenSpec change's tasks, requirement-to-test coverage, design or decisions, and branch before anything leaves it, reporting CRITICAL, WARNING or SUGGESTION into review.md. Counts its own passes: a second pass checks only what changed since the last, and the third is capped, turning each CRITICAL left into an open decision in decisions.md. Fixes nothing itself, and suggests openspec-apply or openspec-update for what it found. Run before openspec-archive."
metadata:
  family: openspec
  module: openspec
  role: verify
  short-description: Check an OpenSpec change's tasks, coverage, design and branch before archiving
model: opus
effort: medium
---

Follow the attached canonical openspec verify skill:

@../../../.agents/skills/openspec-verify/SKILL.md
