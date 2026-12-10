---
name: openspec-ship
description: "Take one feature request to a ready-for-review pull request: proposes the change with a speed tier (the registry's default tier unless `--workflow` names one), asking no question only when the change resolves to `unattended` or `full-unattended` and recording each question as a decision, then runs openspec-apply on it online, and locally only where the run level is `full-unattended` (the tier's level `unattended`, or a level the person states), passing `--autonomy=full-unattended` so the run pushes its branch and opens the pull request. At another run level, locally it offers the commit, or makes it under `propose.commit`, and stops. Never merges. Use only when the user starts it by its command or by naming it in that turn."
metadata:
  family: openspec
  module: openspec
  short-description: Take one feature request to a ready-for-review pull request
disable-model-invocation: true
---

Follow the attached canonical openspec ship skill:

@../../../.agents/skills/openspec-ship/SKILL.md
