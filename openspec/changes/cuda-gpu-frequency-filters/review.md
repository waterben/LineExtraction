# Review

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
