# Refine

## 2026-12-22 -- architecture

Baseline:

- `StereoLineFilter::create` sorts the right lines into 12 height bins per
  quadrant of their angle and tests a left line against the lines of the bins it
  crosses. A pair shares a bin where the quadrants are equal and the two bin
  ranges overlap, which a pair test can ask directly.
- `MotionLineFilter::create` bins by 12 angles and a grid of 12 by 12. A line of
  the new frame looks into its grid cells and their neighbors, and into its angle
  bin and the two beside it. A cell set of 144 bits per line answers the same.
- `pixelOfLine` and `getNeighbouringBins` (`MotionLineFilter.hpp`) are free
  functions, so the host prepares the cells with the code the CPU filter runs.
- The angle bin before the first is computed as `(0 - 1) % 12u`, which is 3 and
  not 11. No pair depends on it below an angle limit of 60 degrees, since the
  angles are compared without the step from 360 to 0. Copied, with the same
  expression.
- Neither test multiplies on values that differ per pair, so no fused operation
  can change a comparison.

Findings, applied:

1. The pair tests are plain functions in a header that both the kernel and a host
   test compile (`gpu/detail/line_pairs.hpp`), so the kernel's logic is compared with the
   CPU filters on machines without a GPU too. In task 2.1.
2. Two passes, count and write, one thread per first line, give the sorted order
   without sorting on the device.
3. A launch is limited to 2^28 pairs with `launch_end`, as the descriptor kernels
   limit theirs.

## 2026-12-22 -- readiness

- Dry red: `test_switched_line_filter.cpp`, `test_line_pairs.cpp` and the cases
  named in `test_calibrate.cpp` and `test_le_gpu.py` do not exist yet. Read, not
  run.
- Checks that cannot run: every `Validate:` command is available here. No device:
  `DeviceMatchesCpu` skips, and is deferred to a machine with one.
- Hard stops: none of the planned paths matches one; `libs/**/BUILD.bazel` adds
  `make license-check` and `make core-build`.
- Questions: none asked; D-001 and D-002 record the answers taken.
- Grants: none needed.
- Dependencies: no `disjoint` entry.
- Testing mode: tdd stands.

Verdict: ready: unattended
