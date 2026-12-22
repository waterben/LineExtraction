# Refine

## 2026-12-22 -- architecture

Baseline:

- `GchGradImgInterpolate::create`
  (`libs/lfd/include/lfd/GenericDescriptor.hpp`) walks two rows along the line,
  `step` pixels apart, by repeated addition in `FT`, and sums the positive and
  negative parts of the turned gradient, the image, and their squares, serially.
  `FdcGenericLR` calls it twice, the second time with the offset and the
  direction negated.
- A line shorter than a pixel counts as one pixel long, so with the default step
  every line has a position to sample.
- `FastRoundNearestInterpolator` rounds by adding 0.5 in `double` and cutting
  towards zero, then clamps to the image. `FdcLBD` rounds with `std::round`
  instead, so the two kernels cannot share the sampler.
- Compiling `create` of each helper with `LineSegment<float>`: only `GchImgMean`
  and `GchGradImgInterpolate` compile; the other seven still use `cv::Point_`.
- `SwitchedLbd` (`libs/gpu/src/lbd.cpp`) sets the pattern of the class, the
  fallback and the refusals; `lbd_kernel.cu` that of the kernel.

Findings, applied:

1. The rows' first positions, the steps and the count come from one place on the
   host, shared with the CPU helper, so the kernel gets plain numbers and only
   repeats the walk. In the Decisions and task 2.1.
2. The value of a row ends in `std::sqrt` of a difference that rounding can make
   negative. It stays on the host, in the shared class, so both backends give the
   same value or the same not-a-number.
3. The refusal of far and non-finite lines exists in `lbd.cpp`. It moves to a
   private header both sources use (`src/line_reach.hpp`) instead of a copy; the
   upload and launch helpers of `lbd_kernel.cu` likewise
   (`src/kernel_support.cuh`).
4. Task 2.1 changes no result of `GchGradImgInterpolate`: its descriptors are
   compared bit for bit before and after the move, once, by the implementer; the
   committed test holds the class to values worked out by hand.

## 2026-12-22 -- readiness

- Dry red: `test_switched_lr_descriptor.cpp`, `test_grad_img_rows.cpp` and the
  cases named in `test_calibrate.cpp` and `test_le_gpu.py` do not exist yet.
  Read, not run.
- Checks that cannot run: every `Validate:` command is available here. No
  device: `DeviceMatchesCpu` skips, and is deferred to a machine with one.
- Hard stops: none of the planned paths matches one; `libs/**/BUILD.bazel` adds
  `make license-check` and `make core-build`.
- Questions: none asked; D-001 and D-002 record the answers taken.
- Grants: none needed.
- Dependencies: no `disjoint` entry.
- Testing mode: tdd stands.

Verdict: ready: unattended
