# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 759bbf8.. -- WP-002 Compute large Sobel gradients and absolute magnitudes in range

- fix: a comment of `LSDTest.StrongDiagonalEdgeWithLargeKernel` still said that a 7-tap Sobel saturates. Corrected.
- fix: `AbsoluteMagnitude::process` read its new output where the output is one of its inputs and the types differ, which `cv::add` had handled. It keeps the inputs alive, and `MagnitudeTest.L1MatHoldsTheLargestSum` covers both inputs.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 260fe3e.. -- WP-001 Report a zero crossing only where the sign changes -- clean
