# Review

## 2026-12-22 -- WP-001 and WP-002 -- 7ff8f85..f023a20 -- 2 WARNING, 2 SUGGESTION

One review of both work packages together, by a fresh-context reviewer (opus). All
four findings were fixed in the commit that adds this section.

- WARNING, `matlab_helpers.hpp`: `hist` read out of bounds for a value in a bin with an
  infinite edge, because the first guess was NaN. Reproduced as a crash by three new
  cases of `PutsAValueInTheBinWhoseEdgesHoldIt`, then fixed.
- WARNING, `gpu/frequency.hpp`: the comment on `kSqf` still said that two odd DFT sides
  give NaN. Removed.
- SUGGESTION, `test_frequency.cpp`: no device case held a black image with noise method
  -2. Added `ABlackImageHasNoPhaseCongruencyOnADevice`.
- SUGGESTION, `test_frequency.cpp`: the device case applies the bound to -2 without the
  spec's condition on the bins. A comment there says what a failure for -2 alone can
  mean.
