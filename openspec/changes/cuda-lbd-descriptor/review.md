# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 8e9bd77.. -- WP-004 Python

One finding, `fix`, fixed; no `decide`:

- `libs/gpu/python/README.md` said `le_lfd.FdcLBD` gives the same for `int16`
  arrays, which it reads as `float`. The row names the conversion.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 8e9bd77.. -- WP-003 Calibration and benchmark

Two findings, both `fix`, both fixed; no `decide`:

- `apps/gpu_calibrate.cpp`: its description left the LBD descriptor out.
- `libs/gpu/README.md`: the crossover is measured on `short` gradients and is
  too low for `float` ones, whose upload is twice as large.

## 2026-12-22 -- fresh-context reviewer (task loop) -- ced9702.. -- WP-002 The GPU path

The kernel repeats `FdcLBD<float>` operation by operation and `LbdBands` the code
it replaced, by reading; no `decide`. Five findings, all `fix`, all fixed:

- `test_lbd_bands.cpp`: no case held the place of the negative part across the
  line or of its squares. The case now goes through all four pairs.
- `gpu/lbd.hpp`: the class comment did not name the fallback of a failing device
  nor the condition under which both backends are equal.
- `libs/gpu/README.md`, `lbd.cpp`: device memory is allocated until the blocks
  have grown to the largest image and number of lines, not in the first calls.
- `lbd_kernel.cu`: the bound on a launch does not hold for a single line of
  millions of pixels; the comment says so.
- `lbd_kernel.cu`: `RowSums` got default member initializers.

## 2026-12-22 -- fresh-context reviewer (task loop) -- ccfbdba.. -- WP-001 The CPU path of the switched LBD descriptor

Five findings, all `fix`, all fixed; no `decide`:

- `libs/gpu/src/lbd.cpp`: the bound on a region's reach accounts for a normal
  longer than one, but no test held it and no document said so. Two lines added
  to the test, the documents say it.
- `libs/gpu/README.md` said a result a caller kept does not change, while its
  example keeps a reference, which shows the next result. Reworded.
- `gpu/backend.hpp`, `gpu/calibration.hpp` and the README named image pixels and
  descriptor pairs as the only sizes. Sampled pixels added, with what the
  default threshold means for them.
- The spec refused empty images of another type without a line, the code and its
  test accept them. The spec says so now.
- A row that is not a number, for a line without a sample or a gradient, was not
  documented. It is now.
