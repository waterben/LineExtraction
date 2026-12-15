# LineExtraction Claude Code guide

@AGENTS.md

`.agents/skills` is the canonical, multi-harness skill root (see
[Agent tooling](docs/development/agent-tooling.md)). Claude Code does not read it
directly, so `.claude/skills` carries adapters generated from it by
`tools/agents/generate-claude-adapters.sh` -- a one-line pointer for every skill,
whatever its file count. Compatible `.claude/commands` adapters expose the same
slash commands on older Claude Code versions.

A skill's own reference files stay in `.agents/skills` and are never copied: the
canonical `SKILL.md` links to them with a `../../../.agents/skills/` path, which
resolves from either tree.

Run `python3 -m tools.ci.targets run agents` after editing a skill (there is no
Makefile: AGENTS.md's Validation section says how the `make <target>` names in
the skills map to commands). `agents-check`, inside the gate, asserts the
committed adapters reproduce byte-for-byte, so a stale `.claude` tree fails
the gate.

## Committing is never part of finishing -- locally

AGENTS.md states when an agent may commit, push, or open or merge a pull
request, in [the rules](AGENTS.md#commits-pushes-and-pull-requests). This is
the reminder that an agent is the likeliest author to break them, and how.

A Claude Code session on a long task falls into a loop: change, validate,
commit, push, watch the result, repeat. After the tenth time the user says "yes,
commit and push", committing stops registering as an action needing consent and
becomes the natural end of a unit of work. The next instruction -- "document
that", "add it to the backlog", "fix this" -- then gets the whole loop applied to
it, including the parts nobody asked for. However often the loop has run, it is
not a request.

A Claude Code session on the web is an online session, where
`CLAUDE_CODE_REMOTE` is `true`, and the rules treat it differently from a
local one.

Work that commits without a request of its own -- a task-loop run, a
`commit` standing answer, a `full-unattended` run -- does so under one of
[the three exceptions](AGENTS.md#the-three-exceptions-to-the-local-rule), and
each covers exactly what it names. A long stretch of those commits is the same
rhythm, and it reaches no further: the request that comes after it is an
ordinary one.

## Resources on a development machine

Claude Code runs work in parallel git worktrees, and each one carries its own
environments -- a synced `.venv`, the `node_modules` its tools install. Enough
of them at once fill the disk and every build on the machine stops.

Clean up as you go rather than at the end: remove a worktree once its work is
merged, and remove the containers and volumes an end-to-end run created once it
has reported. AGENTS.md states the rule for every harness; this is the reminder
that Claude Code creates more of these than a person working alone does.
