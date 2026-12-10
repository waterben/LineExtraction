---
name: openspec-fixture-short
description: "Fixture member of the OpenSpec family used only by tools/agents/tests/skills_contract_test.sh to prove its command and prompt take metadata.short-description. Not a real skill."
metadata:
  family: openspec
  module: openspec
  short-description: Prove the short description reaches the command
disable-model-invocation: true
---

# Fixture: an OpenSpec family member with a short description

This skill exists only to prove `generate-claude-adapters.sh` gives a family
member a `/opsx:` command and an `opsx-` prompt whose description is its
`metadata.short-description`.
