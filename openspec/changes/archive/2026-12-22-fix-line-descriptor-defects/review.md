# Review

## 2026-12-22 -- openspec-verify -- 13d41a6fdc49321444f7893c85fe7d4a259b18dc -- 0 CRITICAL, 0 WARNING, 1 SUGGESTION

Mode `first`: no earlier pass. Recommended for verify: opus (claude-opus-5-5,
effort medium); this turn runs claude-opus-5-6, effort unknown.

CRITICAL: none.

WARNING: none.

SUGGESTION:

- The `cuda` branch has headers of its own that no build has seen without
  `system_include_paths`. Merging this change there can turn up more warnings.
  Say so in the pull request's body.

What was checked:

- Completeness: all 6 tasks are ticked, with an `Outcome:` each and no
  `Deferred:` line.
- Correctness: no spec deltas, so no scenario needs a test. Each task's test
  exists and passes.
- The question of the proposal: yes. The tests of `libs/lfd` that were there
  before, C++ and Python, pass unedited.
- Coherence: the document lister ran against the fetched `origin/main` with the
  proposal's terms; no document it shows as `unchanged` names a removed helper,
  the feature or an option's old behavior.
- Decision log: none exists, and `decisions open` exits 0.
- Checks run at this commit, with `main` merged in: `bazel test //...` (103 pass,
  1 skipped, the CUDA test), `bazel build --config=clang //libs/...`,
  `license-check`, `core-build`, `openspec validate --strict` and
  `task-format-check`. The documentation check ran over every header before the
  review and over the changed ones after it.
- Left to CI: `make check`, in the pull request's gate, clang-tidy among it.

## 2026-12-22 -- fresh-context reviewer (task loop) -- cd87c41.. -- WP-003 Headers without hidden defects

Reviewed by a fresh opus agent, read-only, which compiled the headers of `main`
and of the branch side by side and compared 200 random scenes in float and
double: equal, and clean under the address and undefined-behavior sanitizers but
for one report inside ARPACK++.

- Critical: `MotionPointFilter` rounded a movement in double to float before
  adding it, which changed a match on a bin's edge. Fixed: the sum is rounded
  once, `test_point_matchers.cpp::RoundsTheMovedPointOnce`.
- `MotionLineFilter::filter` compares angles without wrapping, so the repaired
  neighbor of the first angular bin changes nothing at the default threshold.
  Not changed here, since it would change matches; the backlog has an item.
- The proposal promised every header free of warnings; five that no target with
  the libraries' flags includes still have some. The proposal says so now and
  the backlog has an item.
- The backlog counted `lsd_edta.hpp` among the headers that do not parse; it
  does. Corrected.
- `MotionPointFilter.hpp` did not include what declares `getNeighbouringBins`.
  Fixed.
- The static distance of `MotionDescritpor` had no test. Fixed:
  `test_generic_descriptor.cpp::DistancesOfMidpoints`.
- An angle that is not a number could give a negative bin. Fixed: the remainder
  is taken unsigned, as before.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 6800ab4.. -- WP-002 Options of the matchers and filters

Reviewed by a fresh opus agent, read-only, together with WP-001.

- `StereoPointFilter` kept the reduced number of bins when a later `height`
  raised the image height again. Fixed: the asked number is kept and applied on
  every height, `test_point_matchers.cpp::StereoFilterFollowsANewHeight`.
- `distTh` of the matchers and `maxPixelDist` of `MotionLineFilter` are stored
  but no matching reads them, so setting them has no effect on a result. Not
  changed here, since it would change matches. The comments say so and the
  backlog has an item.
- `MotionPointMatcher`'s options had no test. Fixed:
  `test_point_matchers.cpp::MotionMatcherAppliesOptions`.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 6800ab4.. -- WP-001 Sampling helpers

- `FixedBorderInterpolator` and `Fixed2BorderInterpolator` handed their integer
  border value to the overload with a separate border for x and y. Fixed: the
  value is cast to the element type, `test_interpolate.cpp::FixedBordersReachTheInterpolator`.
- Their `getY` did not take the column count. Fixed, same test.
- The README described the weighting of the bands wrongly, and the proposal's
  sentence on equal values held for one band only. Both corrected.
- Two statements were not as clang-format writes them. Fixed.
- `dsc_test.cpp` had lost its CRLF line endings. Restored.
- A position between -1 and 0 is extrapolated instead of interpolated with the
  border, since the cast to `int` rounds toward 0. Not changed here, since it
  changes values next to the border for every user; the backlog has an item.
