# Review

## 2026-12-23 -- openspec-verify -- 64b2577c367184419165c4814d3ff128be421d36 -- 0 CRITICAL, 0 WARNING, 1 SUGGESTION

Mode `first`: no earlier pass. Recommended for verify: opus; this turn runs
claude-opus-5-6, effort unknown.

CRITICAL: none.

WARNING: none.

SUGGESTION:

- Headers that other branches change now meet a stricter clang-tidy. The `cuda`
  branch has headers no clang-tidy run has analyzed. Say so in the pull request.

What was checked:

- Completeness: all 6 tasks are ticked, with an `Outcome:` each and no
  `Deferred:` line.
- Correctness: no spec deltas, so no scenario needs a test. Each task's test
  exists and passes.
- The question of the proposal: yes. The existing tests pass unedited, and the
  detectors, edge maps and filters give the results they gave before.
- Coherence: the document lister ran against the fetched `origin/main` with the
  proposal's terms; no document it shows as `unchanged` describes the old
  behavior.
- Decision log: none exists.
- Checks run on this tree: `bazel test //...` with GCC (108 pass, the CUDA test is
  skipped), `bazel test --config=clang //libs/...` (96 pass), clang-tidy 21.1.6 on
  all 128 files (no finding), `lint`, `format-check-cpp`, `format-check-py`,
  `hollow-tests-check`, `license-check`, `task-format-check` and
  `openspec validate --strict`. The documentation check ran over every header
  once and over the changed ones after its fixes.
- Left to CI: `make check` as a whole, with the gate's own clang-tidy command and
  the notebooks.

## 2026-12-23 -- fresh-context reviewer (task loop) -- 464492b.. -- WP-001, WP-002 and WP-003

Reviewed by a fresh opus agent, read-only, over the three work packages
together. It found no change of a value a filter, detector, descriptor or
matcher computes.

- Critical: `doc-comments-baseline.txt` still listed the five headers that parse
  now. Fixed, with the 46 comments the check could see for the first time.
- `segment_sampler.hpp` gave the last point twice for a distance of 1 and for a
  single point. Fixed: `test_segment_sampler.cpp::SamplesEveryPointOnce`.
- `segment_sampler.hpp` divided by a distance of 0 and never returned with a
  negative error distance. Fixed: the setters raise both to the smallest value,
  `test_segment_sampler.cpp::OptionsOutOfRangeAreRaisedToTheSmallestValue`.
- A closed ring whose last point is its first counts as straight. Documented, as
  the header never worked before and nothing uses it.
- `libs/lfd/tests/.clang-tidy` switches the check of virtual calls off for every
  test there. Kept: clang-tidy has no smaller unit than a directory for it, and
  the bindings still cover the descriptor creators but `FdcMotion` and
  `FdcOpenCVLBD`. The proposal says so now.
- The proposal said a setter reaches a derived class everywhere. That holds where
  the repository has such a class. Corrected.
- `_vendored()` is true for a fetched dependency too. Harmless; its docstring says
  so now.
