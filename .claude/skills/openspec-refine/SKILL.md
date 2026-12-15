---
name: openspec-refine
description: "Refine an OpenSpec change before it runs: an architecture review in decision-sized batches, then a readiness pass that settles, while a person is present, what would stop or park an unattended run -- dry red steps, unavailable checks, unplanned toolchain or fixture changes, open questions, grants, oversized tasks, unknowns needing a spike. Records both in refine.md with a verdict that openspec-apply's gate reads. Use after openspec-propose and before openspec-apply, only when the user starts it by its command or by naming it."
metadata:
  family: openspec
  module: openspec
  role: refine
  short-description: Refine a change and record whether it is ready to run unattended
disable-model-invocation: true
model: opus
effort: medium
---

Follow the attached canonical openspec refine skill:

@../../../.agents/skills/openspec-refine/SKILL.md
