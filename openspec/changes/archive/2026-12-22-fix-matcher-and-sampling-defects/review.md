# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- ea9076d -- WP-001, WP-002, WP-003

Reviewed by a fresh agent, read-only, which compared the headers of `main` and
of the branch on random data and ran `FastMean` under the address sanitizer.
Critical: none.

- Important: `FastMean` took no sample of a line exactly on the last row or
  column a linear or cubic interpolator can read. Fixed:
  `test_mean.cpp::SamplesTheLastRowAndColumn`.
- Important: rounding could move a sample behind the last position, a read
  outside the image with almost no weight. Fixed: each sample's position is
  clamped, and the pixels around the test image are not a number.
- A segment with one end that is not a number, a position below the range of
  `int`, a line without length in the pairwise matcher: fixed.
- Two comments did not say what the code does: fixed.
- The filter's default of 200 pixels now applies: a line of which only the middle
  is found, with both ends farther off than that, has no match. Kept: the README
  says so, and 0 lifts the limit.
- Interpolated values at positions inside the image are identical to `main`.

## 2026-12-22 -- openspec-verify -- e630eff5233bc192789788890b990f67220efd48 -- 0 CRITICAL, 0 WARNING, 0 SUGGESTION

Mode `first`: no earlier pass.

- Completeness: all 7 tasks are ticked, with an `Outcome:` each.
- Correctness: no spec deltas. Each task's test exists, passes, and fails without
  its fix.
- The question of the proposal: yes, but for the pairwise matcher at a small
  movement, which has 1 percent fewer right matches. The motion filter and the
  pairwise matcher gain everywhere else, and the stereo matcher without a
  threshold is unchanged. The result was measured again after the review's fixes.
- Decision log: none exists; the choices are in the proposal.
- Checks run at this commit: `bazel test //libs/... //examples/... //apps/...` (93
  pass), `bazel build --config=clang //libs/...`, `--config=release` for the two
  libraries and the examples, clang-tidy over the changed sources, the
  documentation check of the changed headers. `lint`, `format-check` and
  `docs-cpp` ran before the review's fixes.
- Left to CI: the full gate and the Windows build.
