# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 5387991.. -- WP-002 Compute gradients and suppressions without overflow

1. `fix` (low): the detector test said that a step of 64 gray values fits into
   `short`; it saturates at all eight angles, so no case held the 64-bit
   comparison alone. Fixed: a step of 50 was added, whose largest response is
   30000, and the comment corrected.
2. `fix` (low): the recorded benchmark did not support "no slower than the
   noise". Fixed: measured again with nine interleaved runs, spread included; the
   medians are equal within it.
3. `fix` (low): two test comments gave `cv::sqrt` as the reason for a `float`
   magnitude. Fixed.
4. `fix` (low): `LsdCC` cut the gradient to `int` before the comparison, so it did
   not compute as `FastNMS8` does for a floating-point gradient. Fixed: it casts
   to the magnitude type. No detector in the repository uses such a gradient.
5. `decide`, outside the promise and older than the change: the image form of
   `AbsoluteMagnitude` returns `CV_16S` whatever its magnitude type is. Left as it
   is, on the backlog.

## 2026-12-22 -- fresh-context reviewer (task loop) -- e40e414.. -- WP-001 Find the zero crossings the Laplacian holds

1. `fix` (low): no assertion covered the bound of 2 below and to the right in
   `zc_base`. With the end border set to the start border every test still passed,
   and only AddressSanitizer would have shown the read past the last row. Fixed:
   `ZCTest.WithoutGradientTheSmallestBorderIsWiderBelowAndRight` fails with that
   change.
2. `fix` (low): the proposal and task 1.2 said that every border that worked
   before gives the results it gave before. At a border of 1 without a gradient
   the second to last row and column are no longer searched. Fixed: both say so.
