# Review

## 2026-12-22 -- openspec-verify -- 626e593 -- first pass: 0 CRITICAL, 2 WARNING, 2 SUGGESTION

Mode `first` (0 earlier passes), against `origin/main` 71cfe29. Read by an agent that did not write the change. It ran no Bazel command and no clang-tidy.

- **WARNING, conflict with `main`:** `main` gained `ColorSobelDerivative` and the new Hough presets after this branch left it. A merge conflicts in `docs/internal/backlog.md:19`, `libs/imgproc/include/imgproc/derivative.hpp:16` and `libs/imgproc/tests/test_derivative.cpp:71`. Keep the includes and tests of both sides; in the backlog drop the Hough item and the fixed ones, and keep the new item on the "fast" presets. `ColorSobelDerivative` takes its kernels and `max()` from `SobelDerivative`, so it gets the scaling too, and the recorded test runs do not cover the two together: run the tests of the four libraries again after the merge.
- **WARNING, paths outside the plan:** `libs/edge/tests/test_edge_linking.cpp` (new tests, named only in the outcome of `tasks.md` 3.2) and `libs/lsd/tests/test_lsd_implementations.cpp:193` (a comment) are on no `Change:` or `Touches:` line. Name them there, with `openspec-update`. By the skill's rule this is also a cause for `make check`, which has not run as a whole.
- **SUGGESTION:** the Impact list of `proposal.md` leaves out the evaluation programs that use a Sobel of 7 taps or more from `uchar` to `short`, whose output moves: `evaluation/thesis/src/filter_results.cpp:253` and `evaluation/performance/src/gradient.cpp:78`.
- **SUGGESTION:** in a `float` Laplacian, a sign change over two neighbors that both count as zero (-100, -0.0005, 0.0005, 100) was a crossing with a step of 0.001 and is none now (`libs/edge/include/edge/zc.hpp:247`). This is the documented rule that two zeros in a row are no crossing, and only a threshold below that step shows it, but neither the proposal nor a test says so.

What was checked:

- **Completeness:** all seven tasks are ticked, with an outcome and no `Deferred:` line. There is no `decisions.md`.
- **Correctness:** every test the tasks name exists and asserts what its task says. That they pass, and fail without the fix, is taken from the outcomes and the caller. The change has no spec deltas.
- **Coherence:** the code follows the Decisions. No code or document still names the removed overloads. The two documents the proposal calls stale are changed, and no other listed document describes the old behavior.
- **Run here, passed:** `openspec validate --strict` and `task-format-check`.
- **Left to the caller or CI:** clang-tidy on the last four test files, the clang build, and `make check` as a whole.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 742c685.. -- WP-003 Give traced points and pattern pieces their place and direction

- fix: no test held that the parts of a closed chain lose the flag for a closed one. `EsdPatternTest.PartsOfAnOutlineAreReversedButNotClosed` does, and `WholeOutlineIsClosed` covers the chain that is not cut.
- Taken up as well: `tracePoints` adds nothing for a part that ends before it begins, as before, and the outcome of 3.2 names the effect of the flag exactly.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 759bbf8.. -- WP-002 Compute large Sobel gradients and absolute magnitudes in range

- fix: a comment of `LSDTest.StrongDiagonalEdgeWithLargeKernel` still said that a 7-tap Sobel saturates. Corrected.
- fix: `AbsoluteMagnitude::process` read its new output where the output is one of its inputs and the types differ, which `cv::add` had handled. It keeps the inputs alive, and `MagnitudeTest.L1MatHoldsTheLargestSum` covers both inputs.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 260fe3e.. -- WP-001 Report a zero crossing only where the sign changes -- clean
