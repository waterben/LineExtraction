---
name: verification-before-completion
description: "Verification gate before claiming completion. Use when: complete, done, finished, verify, verification, passing, fixed, ready, all tests pass, build succeeds, claiming success."
metadata:
  module: agents
---

# Verification before completion

Claiming work is complete without verification is dishonesty, not
efficiency.

**Core principle:** Evidence before claims, always.

## The Iron Law

```
NO COMPLETION CLAIMS WITHOUT FRESH VERIFICATION EVIDENCE
```

If you haven't run the verification command in this message, you cannot
claim it passes.

## The gate function

```
BEFORE claiming any status or expressing satisfaction:

1. IDENTIFY: What command proves this claim?
2. RUN:     Execute the FULL command (fresh, complete)
3. READ:    Full output, check exit code, count failures
4. VERIFY:  Does output confirm the claim?
   - If NO:  State actual status with evidence
   - If YES: State claim WITH evidence
5. ONLY THEN: Make the claim

Skip any step = lying, not verifying
```

## Common failures

| Claim | Requires | Not sufficient |
|-------|----------|----------------|
| Tests pass | `make test` output: 0 failures | Previous run, "should pass" |
| One module's tests pass | That module's narrowed test run: 0 failures | The rest of the suite passing |
| Lint gate clean | `make lint` and `make format-check` exit 0 | Partial check, extrapolation |
| Types clean | `make typecheck` exit 0 | Linter passing, "looks good" |
| Bug fixed | Reproduce original symptom: now passes | Code changed, assumed fixed |
| Regression test works | Red-green cycle verified | Test passes once |
| Requirements met | Line-by-line checklist against the change's requirements | "Tests passing" |

## Red flags -- STOP

- Using "should", "probably", "seems to"
- Expressing satisfaction before verification ("Great!", "Done!")
- About to commit/push/PR without verification
- Relying on partial verification
- Thinking "just this once"
- **ANY wording implying success without having run verification**

## Rationalization prevention

| Excuse | Reality |
|--------|---------|
| "Should work now" | RUN the verification. |
| "I'm confident" | Confidence ≠ evidence. |
| "Just this once" | No exceptions. |
| "Linter passed" | Linter ≠ type checker ≠ tests. |
| "I'm tired" | Exhaustion ≠ excuse. |
| "Partial check is enough" | Partial proves nothing. |

## Key patterns

**Tests:**

```
✅ [Run make test] [See: 34 passed] "All tests pass"
❌ "Should pass now" / "Looks correct"
```

**Regression tests (TDD red-green):**

```
✅ Write → Run (pass) → Revert fix → Run (MUST FAIL) → Restore → Run (pass)
❌ "I've written a regression test" (without red-green verification)
```

**Types:**

```
✅ [Run make typecheck] [See: exit 0] "Types check"
❌ "Linter passed" (a linter doesn't check types)
```

**Requirements:**

```
✅ Re-read the requirements → Create checklist → Verify each → Report gaps or completion
❌ "Tests pass, task complete"
```

## Verification commands

The Makefile is the canonical command surface; nothing else is.

```bash
make check                       # the full gate, as CI runs it
make lint                        # every linter
make format-check                # formatting only
make typecheck                   # every type checker
make test                        # every suite and every repository check
make agents-check                # the agent-tooling contracts
```

```bash
make test-py                     # the Python suite
uv run pytest <path>             # one file or directory
uv run pytest -k <name> -vv      # one test, full output
```
```bash
make test-cpp                                   # every Bazel test
bazel test //<root>/<pkg>:test/<name>_test      # one test file
make typecheck-cpp                              # clang-tidy, every source under the C++ roots (CHANGED_FILES: what a change reaches)
make sanitize-cpp-asan                          # and -ubsan: only for a cause (sanitizers skill)
make coverage-cpp                               # line coverage against the floors
```

A `(cached) PASSED` is a pass Bazel recorded earlier for the same inputs:
evidence for those inputs, not a new run. The sanitizer and coverage runs
are outside `make check`, so a claim that rests on them names them. CI runs
coverage only in a full run, a scheduled one where the repository turned it
on, a manual run or a `ci:full` label. It runs the sanitizers there too, and
in `memory-checks.yml` on a ready pull request that changes the C++ code. A
pull request's proof leaves the sanitizers to that run: say that they are left
to CI, rather than claiming a sanitizer-clean change before it passed.

If you changed a skill, run `make agents` and then `make agents-check`: the
check asserts the committed `.claude` adapters reproduce byte-for-byte and
fails on a stale tree. `make check` already contains it.

### Recorded expectations are the gate you may not move

A golden comparison, a recorded fixture or a published reference value is the
authority a test checks against. A green run obtained by moving the
expectation is not a green run. Never:

- loosen a tolerance, or add one where the comparison was exact;
- round, truncate or "approximately" an expected value;
- skip such a test or mark it as an expected failure -- a skip is invisible
  in a summary line;
- edit, reformat or normalize a recorded fixture or golden file so a
  comparison passes.

If a value does not reproduce, **that is the finding**. Report it with the
computed value beside the expected one, and say which test and which input.
A test that encodes a known, documented defect in its input is correct; if it
starts failing, the input changed, not the test.

## When to apply

**ALWAYS before:**

- ANY variation of success/completion claims
- ANY expression of satisfaction
- Committing, PR creation, task completion
- Moving to the next task

**The bottom line:**

Run the command. Read the output. THEN claim the result. Non-negotiable.
