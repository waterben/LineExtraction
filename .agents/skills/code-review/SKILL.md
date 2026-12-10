---
name: code-review
description: "Review commits, branch changes, paths, or the current worktree for correctness, weakened assertions, renamed quantities, architecture, security, and missing tests, and record the review as review.md in the active OpenSpec change folder. Use for structured code review; change no other file unless the user separately asks for fixes."
disable-model-invocation: true
metadata:
  module: agents
---

# Code review

Use the review scope explicitly supplied by the user: commits, a branch/base
comparison, paths, or the current worktree. If it remains ambiguous, ask one
concise question before reviewing. Do not modify any file other than the
review record described below unless the user separately requests fixes.

Read `AGENTS.md` -- its "Repository purpose" and "Constraints" state the
domain facts a finding may depend on -- and the `README.md` and
`ARCHITECTURE.md` nearest the changed paths. Inspect the complete diff plus
enough surrounding code, configuration, and tests to validate behavior. Never expose
credential contents while reviewing.

Read `.agents/project.toml` too: its `[paths].generated` entries are derived
files a fix regenerates rather than hand-edits, and its `[review].priorities`
are the repository's own review items. A main conversation may hand over both
lists; when no main conversation hands over the lists, read `[review].priorities`
and `[paths].generated` from `.agents/project.toml` yourself. To see which
overlay entries a diff touches, run
`uv run python -m tools.agents.project_overlay match <path>...` over its
changed paths: a `generated` or `recorded` line applies the rules below to that
path, and a `stop` line is a repository hard stop to weigh against the diff,
where a stop without `paths` is judged rather than matched. A non-zero exit
means the overlay fails its check, which is itself a finding.

Prioritize findings in this order:

1. correctness, data loss, unsafe commands or files, authentication and
   authorization, secret exposure;
2. **an assertion weakened instead of a cause fixed.** A golden re-approved, a
   recorded expected value edited, a threshold relaxed, a tolerance widened,
   a test narrowed to the case that still passes, or a recorded fixture
   touched at all. Those recorded expectations are the evidence that would
   have caught the bug, so moving the assertion destroys it. Treat this as
   high severity even when the new value happens to be correct: it needs a
   deliberate, explained re-baseline in its own change, not a silent edit.
3. **a quantity renamed or reinterpreted at a boundary.** An adapter over an
   external tool, service or format may not write one measure into a field
   named for another, and logic the boundary was meant only to translate for
   may not move behind it. A value written into a field whose name promises
   a different unit or scale passes every test that only checks the field
   exists, and silently changes everything that reads it. Check that each
   field of an output format still means what its name says, and that the
   thresholds reading it are calibrated to that meaning.
4. a behavior change without a characterization, golden, contract, or
   regression test ahead of it;
5. boundary violations: an import that reaches into another package by
   position instead of by name, a hand-edited derived file (`.claude/` or any
   other generated copy), or logic duplicated in a second place that a shared
   module or contract already defines; a hand edit under `[paths].generated` in
   `.agents/project.toml` is a boundary violation too;
6. maintainability problems that create a concrete future failure mode,
   including a tracked document under `docs/` left behind by a behavior
   change;
7. the overlay's `[review].priorities` in `.agents/project.toml`, after items 1
   to 6, in the order the file lists them, each classed as the items above
   are.

For each finding, provide severity, exact file and line, the failing scenario,
evidence, and a focused remediation with the test that should fail first. Avoid
style-only findings unless they obscure correctness or violate an enforced
tool.

Lead with actionable findings ordered by severity. Follow with open questions
and a short verification summary. If there are no findings, say so explicitly
and identify remaining test or environment gaps. Do not include commit or push
commands.

## Record the review

Write the review to `review.md` in the active folder, in addition to
reporting it in the conversation. An active folder is an OpenSpec change
folder, `openspec/changes/<name>/`, holding a `proposal.md`;
`openspec/changes/archive/` never counts. The active one is:

1. the folder the review scope itself changes, if exactly one does;
2. otherwise the only such folder present in the working tree;
3. otherwise none. If more than one is plausible, ask which; if there is none,
   report in the conversation only and say that nothing was written.

Start the review with a header naming the date, the reviewer (this skill, or
the tool that produced the findings), the scope as reviewed -- the base and
head commit SHAs for a branch or commit range, or the paths -- and anything
deliberately left out of it. Then the findings in the order above, each with
its severity, file and line, failing scenario, evidence and remediation, then
open questions and the verification summary.

If `review.md` already exists, add the new review as a new section above the
earlier ones instead of replacing them: a branch is reviewed more than once,
and each round records what the previous one found.

`review.md` is planning material. It travels with its change into
`openspec/changes/archive/` before the branch merges, and is kept there as
part of the change's record, but nothing outside the archive may cite it -- the
same rule `AGENTS.md` states for every planning file.
Writing it is the only change this skill makes; leave committing it to the
user, like any other change.
