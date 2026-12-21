# Review

## 2026-12-21 -- fresh-context reviewer (task loop) -- 3630fdf.. -- WP-002 The switched phase congruency operators

No wrong result was found on the device path by reading it against OpenCV's
source. Five `fix` findings and one `decide`, none high.

- Medium: `noise_method = -2`, the Rayleigh estimate, throws `cv::Exception` for
  a black image, dropped the device state for an error of the host, and was not
  documented. Resolved with the next one.
- Medium, `decide`: `rayleighMode` writes one value past its array for about 3
  percent of maxima, silently in an optimized build, and the new class made that
  reachable. Decided in D-001: the new class refuses the method.
- Medium: the constructor ran the Rayleigh estimate for `pc_lgf`. Gone with it.
- Low: the note on `pc_sqf`'s NaN named too many results and was missing from the
  header; `pc_lgf` had lost its test of a DFT size with two odd sides. Both are
  corrected, and `TwoOddDftSidesLeavePcSqfOnlyItsEvenResponse` holds the note.
- Low: a negative noise method without a meaning was accepted. It is refused.
- Low: the README understated the overflow. It names the refusal and the reason.

## 2026-12-21 -- fresh-context reviewer (task loop) -- e827ce4.. -- WP-001 The switched quadrature filter

No wrong result was found on the device path by reading it against OpenCV's
source. Six `fix` findings, no `decide`; all are fixed in this commit.

- Medium: the comparisons of the device test passed on an output of NaN, since
  a norm ignores it. Both helpers now require finite results, and the angle
  helper a mask that is not empty.
- Medium: no two images of the device test had the same size in a row, so the
  kept filter bank was never used. A mirrored image of the same size follows the
  first one.
- Medium: memory for the derived results was taken when they were read, outside
  the fallback to the CPU. It is taken with the filter bank now.
- Low to medium: a result read on the GPU was overwritten by the next image of
  the same size. `process` releases the cached images;
  `ADeviceResultIsNotChangedByTheNextImage` holds it.
- Low: a bandwidth of 1 divides by a zero logarithm. It is refused.
- Low: OpenCV ends the process when destroying a transform plan fails, so a lost
  device may not reach the fallback. A comment says so.

While fixing these, the bound on the direction was tied to the odd magnitude
instead of the energy: the direction of a short odd vector is not determined,
however large the energy is.
