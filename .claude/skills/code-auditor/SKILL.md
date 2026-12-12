---
name: code-auditor
description: "Use for a whole-repository health assessment across six dimensions -- architecture, code quality, security, performance, testing, and maintainability. Triggers on: 'audit the code', 'codebase health check', 'analyze code quality', 'find technical debt', 'assess test coverage', 'maintainability review', 'where is the risk in this repo'. Produces a read-only, severity-ranked report with file:line evidence and a prioritized action plan; it does not change code unless separately asked. Distinct from code-review (which reviews one change, diff, or branch) and security-audit (the deep security pass) -- this is the standing baseline across the whole tree, and it defers the security dimension to security-audit and the per-change pass to code-review rather than duplicating them."
metadata:
  module: agents
---

Follow the attached canonical code auditor skill:

@../../../.agents/skills/code-auditor/SKILL.md
