---
name: openspec-fixture-long
description: Fixture member of the OpenSpec family with no short description. Not a real skill.
metadata:
  module: openspec
  family: openspec
---

# Fixture: an OpenSpec family member without a short description

This skill exists only to prove `generate-claude-adapters.sh` falls back to a
family member's own `description` when it has no
`metadata.short-description`.
