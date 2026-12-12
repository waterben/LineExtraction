---
name: systematic-debugging
description: "Systematic root cause debugging methodology. Use when: debug, debugging, root cause, bug, unexpected behavior, test failure, investigation, hypothesis, 3+ fixes failed, thrashing on a fix."
metadata:
  module: agents
---

# Systematic debugging

Find root cause before attempting fixes. Random fixes waste time and create
new bugs.

**Core principle:** ALWAYS find root cause before attempting fixes.
Symptom fixes are failure.

## When to use

Use for ANY technical issue:

- Test failures
- Unexpected behavior
- Performance problems
- Build failures
- Integration issues

**Use this ESPECIALLY when:**

- Under time pressure (emergencies make guessing tempting)
- "Just one quick fix" seems obvious
- You've already tried multiple fixes
- Previous fix didn't work
- You don't fully understand the issue

## The Iron Law

```
NO FIXES WITHOUT ROOT CAUSE INVESTIGATION FIRST
```

If you haven't completed Phase 1, you cannot propose fixes.

**This repository adds one more when the failing test is a golden comparison
or checks a recorded fixture:** the recorded data is the authority. A
byte-exact comparison against a golden file, or an assertion on a recorded
reference value, failing means the code changed -- not that the expectation
was wrong. Investigate the code; never edit the fixture or the expected value
to make the test pass.

## The four phases

You MUST complete each phase before proceeding to the next.

### Phase 1: Root cause investigation

**BEFORE attempting ANY fix:**

1. **Read error messages carefully**
   - Don't skip past errors or warnings
   - They often contain the exact solution
   - Read stack traces completely
   - Note line numbers, file paths, error codes

2. **Reproduce consistently**
   - Can you trigger it reliably?
   - What are the exact steps?
   - Does it happen every time?
   - If not reproducible → gather more data, don't guess

3. **Check recent changes**
   - What changed that could cause this?
   - `git diff`, recent commits
   - New dependencies, config changes
   - Environmental differences

4. **Gather evidence in multi-component systems**

   When the system has multiple components (parser → core logic → output,
   CLI → library, service → client):

   **BEFORE proposing fixes, add diagnostic instrumentation:**

   ```
   For EACH component boundary:
     - Log what data enters component
     - Log what data exits component
     - Verify environment/config propagation
     - Check state at each layer

   Run once to gather evidence showing WHERE it breaks
   THEN analyze evidence to identify failing component
   THEN investigate that specific component
   ```

   **Example:**

   ```bash
   # Layer 1: static -- does the code even agree with itself?
   make lint && make typecheck
   ```

   ```bash
   # Layer 2: the narrowest failing test, full output
   uv run pytest <path>::<test> -vv

   # Layer 3: the package around it, to see the blast radius
   uv run pytest <package path> -q
   ```
   ```bash
   # Layer 2: the narrowest failing test, full output, not from the cache
   bazel test //<root>/<pkg>:test/<name>_test --test_filter='<Suite>.<Case>' \
     --test_output=all --cache_test_results=no

   # Layer 3: the package around it, then under a sanitizer
   bazel test //<root>/<pkg>/...
   make sanitize-cpp SANITIZER=asan
   ```

   A crash, a result that changes with optimization or between gcc and
   clang (`BAZEL_FLAGS=--config=clang`), or a test that fails only in a
   certain order is undefined behavior until a sanitizer says otherwise; see
   `.agents/skills/sanitizers/SKILL.md`. To step through it, the VS Code
   configuration "C++: debug a Bazel target (gdb)" builds with
   `--config=debug` and runs the binary under `bazel-bin/` in gdb.

5. **Trace data flow**

   When the error is deep in a call stack:

   - Where does the bad value originate?
   - What called this with the bad value?
   - Keep tracing up until you find the source
   - Fix at source, not at symptom

### Phase 2: Pattern analysis

**Find the pattern before fixing:**

1. **Find working examples**
   - Locate similar working code in the same codebase
   - What works that's similar to what's broken?

2. **Compare against references**
   - If implementing a pattern, read the reference implementation COMPLETELY
   - Don't skim -- read every line
   - Understand the pattern fully before applying

3. **Identify differences**
   - What's different between working and broken?
   - List every difference, however small
   - Don't assume "that can't matter"

4. **Understand dependencies**
   - What other components does this need?
   - What settings, config, environment?
   - What assumptions does it make?

### Phase 3: Hypothesis and testing

**Scientific method:**

1. **Form single hypothesis**
   - State clearly: "I think X is the root cause because Y"
   - Write it down
   - Be specific, not vague

2. **Test minimally**
   - Make the SMALLEST possible change to test the hypothesis
   - One variable at a time
   - Don't fix multiple things at once

3. **Verify before continuing**
   - Did it work? Yes → Phase 4
   - Didn't work? Form NEW hypothesis
   - DON'T add more fixes on top

4. **When you don't know**
   - Say "I don't understand X"
   - Don't pretend to know
   - Ask for help or research more

### Phase 4: Implementation

**Fix the root cause, not the symptom:**

1. **Create a failing test case**
   - Simplest possible reproduction
   - An automated test if possible, beside the code it exercises -- see
     `execute-tests` for where each suite collects from
   - MUST have before fixing

2. **Implement single fix**
   - Address the root cause identified
   - ONE change at a time
   - No "while I'm here" improvements
   - No bundled refactoring

3. **Verify fix**

   ```bash
   # Run the specific test
   uv run pytest <path>::<test> -vv

   # Run the package it lives in
   uv run pytest <package path>
   ```
   ```bash
   # Run the specific test
   bazel test //<root>/<pkg>:test/<name>_test --test_filter='<Suite>.<Case>'

   # Run the package it lives in
   bazel test //<root>/<pkg>/...
   ```

   ```bash
   # Check for regressions
   make test
   ```

   - Test passes now?
   - No other tests broken?
   - Issue actually resolved?

4. **If fix doesn't work**
   - STOP
   - Count: how many fixes have you tried?
   - If < 3: return to Phase 1, re-analyze with new information
   - **If ≥ 3: STOP and question the architecture (step 5 below)**
   - DON'T attempt Fix #4 without architectural discussion

5. **If 3+ fixes failed: question architecture**

   **Pattern indicating architectural problem:**

   - Each fix reveals new shared state / coupling / problem in a different
     place
   - Fixes require "massive refactoring" to implement
   - Each fix creates new symptoms elsewhere

   **STOP and question fundamentals:**

   - Is this pattern fundamentally sound?
   - Are we "sticking with it through sheer inertia"?
   - Should we refactor architecture vs. continue fixing symptoms?

   **Discuss with the user before attempting more fixes.**

   This is NOT a failed hypothesis -- this is a wrong architecture.

## Red flags -- STOP and follow process

If you catch yourself thinking:

- "Quick fix for now, investigate later"
- "Just try changing X and see if it works"
- "Add multiple changes, run tests"
- "Skip the test, I'll manually verify"
- "It's probably X, let me fix that"
- "I don't fully understand but this might work"
- "One more fix attempt" (when already tried 2+)
- Each fix reveals a new problem in a different place

**ALL of these mean: STOP. Return to Phase 1.**

**If 3+ fixes failed:** Question the architecture (see Phase 4, step 5).

## Common rationalizations

| Excuse | Reality |
|--------|---------|
| "Issue is simple, don't need process" | Simple issues have root causes too. Process is fast for simple bugs. |
| "Emergency, no time for process" | Systematic debugging is FASTER than guess-and-check thrashing. |
| "Just try this first, then investigate" | First fix sets the pattern. Do it right from the start. |
| "I'll write test after confirming fix works" | Untested fixes don't stick. Test first proves it. |
| "Multiple fixes at once saves time" | Can't isolate what worked. Causes new bugs. |
| "I see the problem, let me fix it" | Seeing symptoms ≠ understanding root cause. |
| "One more fix attempt" (after 2+ failures) | 3+ failures = architectural problem. Question pattern, don't fix again. |

## Quick reference

| Phase | Key activities | Success criteria |
|-------|---------------|------------------|
| **1. Root cause** | Read errors, reproduce, check changes, gather evidence | Understand WHAT and WHY |
| **2. Pattern** | Find working examples, compare | Identify differences |
| **3. Hypothesis** | Form theory, test minimally | Confirmed or new hypothesis |
| **4. Implementation** | Create test, fix, verify | Bug resolved, tests pass |

## Relationship to other skills

`troubleshooting` covers **known error patterns** -- a recurring failure
with a recorded fix -- as a quick-lookup table. This skill covers the
**methodology** for investigating **unknown issues** where the cause isn't in
any lookup table. Use `troubleshooting` for a recognized symptom; use this
skill when you don't know what's wrong.
