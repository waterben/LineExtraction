---
name: fixture-multi-file
description: Fixture skill used only by tools/agents/tests/skills_contract_test.sh to prove a multi-file skill gets a pointer adapter and its reference file is not copied. Not a real skill.
---

# Fixture: multi-file skill

This skill exists only to prove `generate-claude-adapters.sh` gives a skill
with more than one file the same one-line pointer adapter as any other, and
leaves its reference file behind in `.agents/` rather than copying it. See
[REFERENCE.md](../../../.agents/skills/fixture-multi-file/REFERENCE.md).

The link above is deliberately written in the form the contract test enforces:
`.agents/skills/<name>/` and `.claude/skills/<name>/` are the same depth below
the repository root, so that path resolves to the same file from either tree.
