# Refine

## 2026-12-22 -- architecture

Baseline:

- `FdcLBD::create` (`libs/lfd/include/lfd/FeatureDescriptorLBD.hpp`) samples the
  gradient at the nearest pixel, clamped to the image, along `bands * width`
  rows; it advances the coordinates by repeated addition and sums each row, then
  each band, serially in `FT`. The weights are computed once per creator.
- `RoundNearestInterpolator::get(src, p)` clamps to the image (replicated
  border), whatever its comment calls it.
- `SwitchedMatcher` (`libs/gpu/src/matcher.cpp`) sets the switch's pattern: the
  choice is committed after the device succeeded, a device error runs the work
  on the CPU with the reason.
- `project_cuda_library` compiles `src/**/*.cu`; nvcc fuses `a * b + c` by
  default, `__fmul_rn` and `__fadd_rn` never do. The CPU build targets baseline
  x86-64, which has no fused instruction.

Findings, applied:

1. A row of band `b` adds to bands `b - 1`, `b` and `b + 1`, at most once to
   each, so a band's sum is one serial pass over the rows of three bands. One
   thread per band repeats the CPU's order. In the Decisions.
2. The last step calls `cv::norm`, whose summation order is OpenCV's own. It
   stays on the host and is shared with `FdcLBD` instead of rewritten.
3. `FeatureDescriptorLBD.hpp` needs geometry, imgproc and
   `FeatureDescriptor.hpp` only, so its own target keeps ARPACK out of `le_gpu`,
   as `lib_lfd_matching` does for the matcher.
4. Task 2.1 changes no result of `FdcLBD`: its descriptors are compared bit for
   bit before and after the move, once, by the implementer; the committed test
   holds the class to values worked out by hand.

## 2026-12-22 -- readiness

- Dry red: `test_switched_lbd.cpp`, `test_lbd_bands.cpp` and the cases named in
  `test_calibrate.cpp` and `test_le_gpu.py` do not exist yet. Read, not run.
- Checks that cannot run: every `Validate:` command is available here. No
  device: `DeviceMatchesCpu` skips, and is deferred to a machine with one.
- Hard stops: none of the planned paths matches one; `libs/**/BUILD.bazel` adds
  `make license-check` and `make core-build`.
- Questions: none asked; D-001 to D-003 record the answers taken.
- Grants: none needed.
- Dependencies: no `disjoint` entry.
- Testing mode: tdd stands.

Verdict: ready: unattended
