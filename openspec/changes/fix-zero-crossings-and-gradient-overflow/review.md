# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- e40e414.. -- WP-001 Find the zero crossings the Laplacian holds

1. `fix` (low): no assertion covered the bound of 2 below and to the right in
   `zc_base`. With the end border set to the start border every test still passed,
   and only AddressSanitizer would have shown the read past the last row. Fixed:
   `ZCTest.WithoutGradientTheSmallestBorderIsWiderBelowAndRight` fails with that
   change.
2. `fix` (low): the proposal and task 1.2 said that every border that worked
   before gives the results it gave before. At a border of 1 without a gradient
   the second to last row and column are no longer searched. Fixed: both say so.
