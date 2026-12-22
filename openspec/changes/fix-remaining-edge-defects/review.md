# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 742c685.. -- WP-003 Give traced points and pattern pieces their place and direction

- fix: no test held that the parts of a closed chain lose the flag for a closed one. `EsdPatternTest.PartsOfAnOutlineAreReversedButNotClosed` does, and `WholeOutlineIsClosed` covers the chain that is not cut.
- Taken up as well: `tracePoints` adds nothing for a part that ends before it begins, as before, and the outcome of 3.2 names the effect of the flag exactly.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 759bbf8.. -- WP-002 Compute large Sobel gradients and absolute magnitudes in range

- fix: a comment of `LSDTest.StrongDiagonalEdgeWithLargeKernel` still said that a 7-tap Sobel saturates. Corrected.
- fix: `AbsoluteMagnitude::process` read its new output where the output is one of its inputs and the types differ, which `cv::add` had handled. It keeps the inputs alive, and `MagnitudeTest.L1MatHoldsTheLargestSum` covers both inputs.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 260fe3e.. -- WP-001 Report a zero crossing only where the sign changes -- clean
