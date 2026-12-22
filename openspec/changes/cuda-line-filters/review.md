# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 49b9eab -- WP-003 Calibration and benchmark and WP-004 Python

No finding in the code: the reviewer found no endless loop in 200000 lines within
4096 bins, no refused line in the first 4 million of the motion timer's seed, and
ran the Python README's example. Four findings on text, all `fix`, all fixed; no
`decide`: `libs/gpu/README.md`, `libs/gpu/python/README.md`, `calibrate.hpp` and
`line_reach.hpp` named the line descriptors where the line filters belong too.

The machine timers and the `cuda` benchmark rows need a device and are not covered
by this pass.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 10a840d -- WP-001 The CPU path and WP-002 The GPU path

One pass over both packages, which were written together: the CPU path refuses the
lines WP-002's preparation cannot take. The reviewer compared the device's test of
a pair with both `create` functions in 1000 random and raster rounds on the host:
no difference on x86-64 with the default flags. Five findings, all `fix`, all
fixed; no `decide`:

- `line_pairs.cpp`: lines of the new frame were refused from 2^24 bins on, but
  `pixelOfLine` can loop forever from some 5000 bins on. The limit is 4096 bins,
  and a test holds a line that never ended.
- `line_filter.hpp`, `libs/gpu/README.md`: the lists are equal only where the CPU
  build fuses no multiplication and addition, the default on x86-64. Stated, also
  in the spec.
- The documents and the backlog named the wrong lines for the refusal inside the
  image, and a count from end points that never were a `LineSegment`. Corrected.
- No test held that refusal. Added.
- `kernel_support.cuh`: the file comment and a message spoke of regions alone.
