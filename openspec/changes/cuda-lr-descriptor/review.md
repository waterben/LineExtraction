# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 39ba1c5.. -- WP-003 Calibration and benchmark and WP-004 Python

Four findings, all `fix`, all fixed; no `decide`:

- `README.md` still said that `le_gpu` needs lines for its LBD descriptor alone.
- `gpu_binding.cpp`: the docstring of `describe` left out that a line shorter
  than a pixel counts as one pixel long.
- `test_calibrate.cpp`: the timer's spec was compared by its `lstep` only.
- `libs/gpu/README.md` referred to the LBD paragraph for the image size, whose
  factor for `float` images differs. It states its own.

The machine timer and the `cuda` benchmark rows need a device and are not covered
by this pass.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 15e3cae.. -- WP-001 The CPU path and WP-002 The GPU path

One pass over both packages, which were written together: the CPU path uses the
class WP-002 splits off. The reviewer compared `FdcGenericLR` before and after the
move byte by byte with three compilers, and ran the kernel's row loop on the host
with separately rounded operations against the CPU code: no difference. Five
findings, all `fix`, all fixed; no `decide`:

- `grad_img_rows.hpp`: `steps_ * rows` overflowed an `int` from 2^30 positions a
  row, which `lr_sampled_positions` documents as allowed. It multiplies in
  `double` now, and a test asks for 2^30.
- `lr_descriptor.hpp`, `lr_descriptor.cpp`, `libs/gpu/README.md` and the spec said
  a step longer than the line gives no position; the line's length in whole
  pixels decides. The texts and the reason say so.
- `lr_descriptor.cpp`: the bound of 2^24 positions divided the length before
  cutting it to whole pixels, so it refused some allowed steps. Fixed.
- No test held the descriptor's arithmetic, only that both classes agree. A case
  in `test_grad_img_rows.cpp` compares it with a written-out copy.
- `test_switched_lr_descriptor.cpp`: in a CUDA build the threshold case accepted
  any reason. It now asks for the device or its failure.

Beyond the findings, a device case with infinity and not-a-number in the images.
