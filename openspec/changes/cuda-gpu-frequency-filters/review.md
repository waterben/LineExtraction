# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- dbb8e7c.. -- WP-004 Python and benchmark rows

No wrong result was found in the bindings. Eight `fix` findings and one
`decide`, none high; all are resolved in this commit.

- Medium, `decide`: there was no multi-threaded CPU row, although the proposal
  promises one and the benchmark's spec asks for the crossover against it. No
  decision was needed: the row exists now, as a parallel version of the same
  computation that a test holds to the CPU classes. The README's claim that the
  single-threaded time divided by the threads bounds it is gone with it.
- Medium: an image without a time could show the time of an earlier image with
  the same file name. The entry is erased first.
- Medium: most phase congruency keywords could be swapped without a failing
  test. `parameters` reads them back, and a test sets each to its own value.
- Low to medium: `calibrate_frequency` changed the caller's calibration without
  the interpreter lock. It times into a copy and merges with the lock held.
- Low to medium: after a device failure every timed loop ran on the CPU for
  nothing. One untimed pass decides first.
- Low: `TOTAL` reads `0.000` for a column without a time. The README says so.
- Low: the `Switched Auto` row was not described. It is.
- Low: an array of rows x columns x 1 was accepted from Python. It is refused.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 482efd1.. -- WP-003 Calibration of the frequency operators

Six `fix` findings, no `decide`; all are fixed in this commit.

- Medium: a frequency operator that ran out of device memory at 3840x2160
  discarded the gradient calibration the command used to write. The command now
  writes what it could time, names the operator with the reason and exits with 1;
  `AnOperatorTheDeviceCannotRunIsReportedAndTheOthersAreWritten` holds it.
- Low: the gradient timer looked at the backend once, after the last pass, so a
  pass that fell back to the CPU could enter the median. Both timers check every
  pass.
- Low: a crossover has no upper end, so `auto` tries the card for images too
  large for it. The README says so and names mode `cpu`.
- Low: a host without a frequency timer was reported as a missing device, after
  the gradients were timed. It has its own message and is refused first.
- Low: two sizes with the same number of pixels were refused after the first
  operator was timed. They are refused before, and the header documents it.
- Low: the README did not say that the warm-up also hides the driver's
  compilation of the kernels.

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
