---
name: code-auditor
description: "Use for a whole-repository health assessment across six dimensions -- architecture, code quality, security, performance, testing, and maintainability. Triggers on: 'audit the code', 'codebase health check', 'analyze code quality', 'find technical debt', 'assess test coverage', 'maintainability review', 'where is the risk in this repo'. Produces a read-only, severity-ranked report with file:line evidence and a prioritized action plan; it does not change code unless separately asked. Distinct from code-review (which reviews one change, diff, or branch) and security-audit (the deep security pass) -- this is the standing baseline across the whole tree, and it defers the security dimension to security-audit and the per-change pass to code-review rather than duplicating them."
metadata:
  module: agents
---

# Code auditor

A whole-repository health assessment across six dimensions: architecture,
code quality, security, performance, testing, and maintainability. The output
is a read-only report -- findings with `file:line` evidence, severity, and a
prioritized action plan. **Do not change code unless the user separately asks
for fixes.**

## Which skill is this, and which is not

| You want | Use |
|---|---|
| A health baseline across the whole tree, all six dimensions | this skill |
| Review of one change: a diff, commits, a branch, a path | `code-review` |
| A deep security pass over the repository's attack surface | `security-audit` |
| Just run or fix tests | `execute-tests`, and the debugging skills |

This skill **defers** the security dimension to `security-audit` and a
change-scoped read to `code-review`. Summarize their area here and
point at them; do not re-derive their findings.

## Before you start

Read `AGENTS.md` -- its "Repository purpose" and "Constraints" -- and each
component's `README.md` and `ARCHITECTURE.md`. Four facts shape every
finding:

- **Parts of the layout may not exist yet.** A document describes where the
  repository is going, not what is on disk. Inspect the tree first. A
  component nobody has built is a sequencing fact, not a finding: audit what
  exists, and say which dimensions had nothing to read.
- **Recorded fixtures and goldens are contracts.** The paths
  `tools/quality/format-exclusions.txt` names are compared as they stand.
  Never recommend reformatting or regenerating one, and do not report a
  documented, asserted quirk in one as a data bug.
- **Never print or copy a credential value** into the report.
- **No dangling planning references.** Describe what a thing *is*; never cite
  a change folder, a roadmap, or a phase identifier -- a reader of the report
  cannot resolve them.

## Surfaces in this repository

Read `.agents/project.toml` first. Its `[paths].recorded` and
`[paths].generated` lists are fences every finding respects: each path in
`[paths].recorded` is a fence, a contract compared as it stands, so a finding
never proposes re-baselining it; each path in `[paths].generated` is a fence
too, derived and never hand-edited, so a finding names the generator that
produces it instead. An empty list names no fence.

Fill this in for the project; until it is, derive it from the tree and say
in the report that you did. List each component with what it owns and the
fences its design depends on, so a finding can name the fence it breaches.
For example:

- **Components:** each package or app, with one line on what it owns.
- **Python:** packages live under `python/<pkg>/` with their tests beside
  them; repository tooling lives under `tools/`.
- **C++:** Bazel packages under the C++ roots `tools/cpp/roots.txt` lists,
  each with its public headers in `include/<pkg>/`, its sources in `src/`
  and its GoogleTest files in `test/`, built through the macros in
  `tools/bazel/cc.bzl`; the Python tooling that analyzes and measures them
  lives under `tools/cpp/`.
- **Fences:** the boundaries the architecture exists to keep -- an adapter
  that only translates, one registry per concern, a package that imports
  others only by name, a format whose fields mean what their names say.
- **Where a quiet error spreads:** parsers, shared calculations and
  serializers, where a wrong value travels into every result downstream.
- **What is genuinely expensive:** the one or two paths whose cost was
  measured, so a performance finding elsewhere needs a measurement first.

## Scope levels

State the level up front and match the depth to it:

- **Quick** -- the highest-severity issues only: run the gates, skim each
  component's entry points, report the top handful of risks.
- **Standard** -- all six dimensions across every component, with evidence.
- **Deep** -- exhaustive, with worked examples and a fix sketch per finding.

## Approach

1. **Map the tree.** List the components from the section above, or from
   the tree when it is not filled in, and the tests and fixtures over each.
2. **Run the objective gates first** (below) -- they turn opinion into
   evidence and cost little.
3. **Explore breadth**, then read the critical files each dimension points to.
   In Claude Code the Explore agent does the breadth sweep; in another harness
   a `rg`/`glob` pass over the component does the same. Do not launch
   subagents unless the harness offers them.
4. **Synthesize** into the report format below, every finding carrying
   `file:line`, a severity, and a concrete action.

## The objective gates

Run these and read their output before forming opinions; a finding backed by a
gate is not a matter of taste. The `Makefile` is the canonical command surface:

```bash
make lint          # every linter
make format-check  # every formatter, check only
make typecheck     # every type checker
make test          # every suite plus the repository's own checks
make check         # all of the above, as CI runs it
```

Dimension-specific gates:

- **Testing / coverage:** report gaps as scenarios, not only as a percent --
  a covered line whose result was never asserted proves nothing. If a
  coverage tool is installed but no `Makefile` target wraps it, name the
  command you ran in the report.
  For Python, `uv run pytest --cov=python --cov-report=term-missing` gives a
  real figure where `pytest-cov` is installed.
  For C++, `make coverage-cpp` gives each package's line coverage against
  its floor in `tools/cpp/coverage-floors.txt`, and `make sanitize-cpp
  SANITIZER=asan` and `SANITIZER=ubsan` are checks of their own, which
  `make check` does not run; CI runs the sanitizers on a C++ change, in
  `memory-checks.yml`, and coverage only in a full run.
- **A suite outside `make check`:** if one exists and you did not run it, say
  that its dimension is source-read only.
- **Generated files:** `make agents`, then `make agents-check` -- a
  failure there is drift in the committed `.claude/` adapters, not a bug in
  the check.

Where no complexity or duplication tool is committed, those are judged by
reading, not by a metric. Do not invent a number the tree does not produce.

## The six dimensions

### 1. Architecture and design

The fences listed under "Surfaces in this repository" carry the design, and a
finding here is usually one of them breached: logic moved behind an adapter
that should only translate, a second registry or source of truth for one
concern, a package reaching into another by position rather than by name, or
a component that depends on one it should not know about.

Every Python package imports on its own -- no implicit cross-imports, no
relative import that climbs out of its package;
`tools/quality/lint_contract_test.sh` fails on one.
Every C++ package builds through the `project_cc_*` macros, includes another
only through a declared dependency, and grants its own `visibility`; a
`//visibility:public` library, or a header under `include/<pkg>/` exposing
an implementation type, widens a boundary the build would otherwise hold.

### 2. Code quality

Complexity hotspots, duplication, naming drift, and dead code -- found by
reading where no metric tool is committed. The lint and format gates already
enforce mechanical style, so a style-only finding is noise unless it obscures
correctness (mirror `code-review` here). Weight attention toward the places a
quiet error spreads, and toward any field whose name and contents could drift
apart.

### 3. Security

**Summarize, then defer to `security-audit`.** Name the crown-jewel surface
-- usually where untrusted input enters, and what data the repository must
not leak -- and hand the depth to that skill. Say whether a committed
security workflow (secret scanning, dependency review) exists and what it
covers, rather than implying one ran.

### 4. Performance

Without a measurement, a performance finding is a guess. Name what does
cost in principle -- unbounded input with no size limit, a whole-input
reparse where an increment would do, a call to a paid or rate-limited
service with no cache or idempotency key, polling with no backoff or
absolute timeout -- and leave micro-optimizations alone. A cost-inflation
path is a performance and an availability finding at once.

### 5. Testing

Assess against what the tests actually assert, not a line count. The
load-bearing question here: **is behavior protected before it can change?**
A missing characterization, golden or contract test over a parser, a shared
calculation or an output format is high severity -- and so is a weak one: a
tolerance wide enough to pass on the wrong answer, or a golden compared
loosely where the format demands byte-exactness. Report each gap as the
scenario and the test that should exist, in the spirit of `execute-tests` and
`verification-before-completion`.

### 6. Maintainability

Coupling and cohesion, onboarding friction, and technical debt -- ranked by
whether it creates a concrete future failure mode, not by how old the code
looks. Two kinds of drift are real findings here: a tracked document under
`docs/` that no longer matches the code it describes, since `AGENTS.md`
requires the tracked doc to move with behavior; and a fact that should be
generated living in prose instead -- a version, a threshold or a schema
version written in by hand is exactly what rots.

## Report format

```markdown
# Code audit -- <scope level>

## Executive summary
- Overall health, in a sentence per component
- Count of Critical / High findings
- Top three priorities

## Findings by dimension
### Architecture and design
#### High
- <finding> (path/to/file.py:NN)
  - Impact: <what breaks, and when>
  - Action: <focused fix; for behavior, the test that should fail first>
#### Medium
...
### Code quality / Security / Performance / Testing / Maintainability
...

## Prioritized action plan
1. Quick wins (small, local, low-risk)
2. Medium-term (a few days)
3. Long-term (structural)

## What was covered
- Components and gates run; what a deeper pass would add
```

Lead with actionable findings ordered by severity, each with `file:line`,
evidence, and an effort estimate. Follow with open questions and a short
coverage note. If a dimension is clean, say so explicitly. Never include
commit or push commands -- this is a read-only audit.

## Anti-patterns

| Thought | Reality |
|---|---|
| "Component X is missing, that is a Critical finding" | Parts of the layout may not be built yet. Audit what exists; say which dimensions had nothing to read. |
| "This fixture looks malformed -- data bug" | Check whether the quirk is documented and asserted first. If it is, it is not a finding. |
| "Normalize the recorded fixtures" | Tests compare them as they stand. Never. |
| "Report a coverage percentage" | A per-language tool gives a per-language number; nothing gives a whole-repository one. Report gaps as scenarios. |
| "Optimize this loop" | Measure before claiming it is the constraint. |
| "Flag every style nit" | The lint and format gates enforce style. Style-only findings are noise. |
| "Re-run the full security checklist" | Defer to `security-audit`; summarize and point, don't duplicate. |
| "Cite the change folder this debt came from" | A reader of the report cannot resolve it. Say what the debt *is*. |
| "Start fixing what I find" | Read-only unless the user asks. The deliverable is the report. |

## Related skills

- `code-review` -- scoped review of a specific change.
- `security-audit` -- the deep security dimension.
- `execute-tests`, `verification-before-completion` -- the testing and
  validation gates this audit reports against.
- `openspec-propose` -- turn the action plan into ordered, testable work,
  as one OpenSpec change or an ordered sequence of them.
