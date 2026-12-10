---
name: security-audit
description: "Use when auditing this repository for security vulnerabilities. Triggers on: 'security audit', 'security review', 'how could this get hacked', 'is this upload or parser safe', 'find security bugs', 'pentest the API', 'SSRF review', 'is auth safe', 'can someone read another user's data', 'are there secrets in the repo', 'are our dependencies vulnerable', 'is the CI workflow safe'. Covers the surfaces most repositories share -- untrusted input parsing, subprocess and shell calls, deserialization and path traversal, outbound requests, authentication and data isolation, secrets in the tree and its history, dependency CVEs in the committed lockfiles, and CI workflow permissions -- weighted by the repository's own surfaces list. Handles an internal, read-only audit of the worktree and, only with written authorization, black-box probing of a deployment the team owns. Reports severity-ranked findings with file:line evidence."
metadata:
  module: agents
---

Follow the attached canonical security audit skill:

@../../../.agents/skills/security-audit/SKILL.md
