# Refine

## 2026-12-22 -- architecture

Baseline: nothing outside `libs/edge/include/edge/edge_source.hpp` names `EdgeSourceLAPLACE`, so it has no test and no user in the tree; the examples and the evaluation combine `LaplaceSimple<uchar, short>` with `ZeroCrossing<short, short, float, FastZC<...>>` by hand (`evaluation/performance/src/nms.cpp`, `examples/thesis/src/zc_example.cpp`). `FastZC` and `PreciseZC` share `zc_base` where no gradient is given, whose result depends on the order of its loop: a crossing marks the pixel it was found with as done.

- Equality: all of the CPU path is integer arithmetic for `short` but the quotient that picks the direction and the normalized gradient. Division is correctly rounded on both sides. `std::hypot` on `float` is not specified to be; the device computes the correctly rounded value, and a test compares the host's with it.
- OpenCV correlates in `float`, exact while a sum stays below 2^24, and turns to a DFT from 130 weights on. Applied: the limits of 11x11 and 2^24.
- No new dependency; two new kernels.
- `values()` of the source: a `LoG` or `LaplaceCV` registers `grad_kernel_size` over the gradient's option of that name, as with the options constructors today. Applied: the README says how to reach the gradient's.

## 2026-12-22 -- readiness

- Checks: every `Validate:` command runs here; the device cases skip here and run by hand on a machine with a GPU.
- Planned, not stumbled on: no toolchain, dependency, recorded contract or golden changes.
- Grants: none (workflow standard).
- Testing mode: test-after, D-004.

Verdict: ready: unattended
