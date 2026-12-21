# Refine

## 2026-12-21 -- architecture

Baseline:

- The CPU matcher is `FmBruteForce` (`libs/lfd/include/lfd/FeatureMatcher.hpp:29`):
  it computes every distance, sorts each query's row and keeps the first `k`,
  then those not beyond the maximum distance. It has no ratio test and no cross
  check. `FdMat::distance` is `cv::norm` with `NORM_L2`
  (`libs/lfd/include/lfd/FeatureDescriptor.hpp:308`).
- The switch and its fallback rules are those of `SwitchedGradient`
  (`libs/gpu/src/gradient.cpp`): the choice is committed after the device
  succeeded, and a device error runs the work on the CPU with the reason.
- `cv::cuda::DescriptorMatcher::knnMatch` accepts any `k` for one candidate
  set and `float` L2; for `k` other than 2 it holds a `queries x candidates`
  `float` matrix on the device (400 MB at 10000 x 10000).

Findings, applied:

1. The device computes distances in single precision and the CPU in double.
   Recomputing the selected pairs on the host makes the distances the CPU's and
   leaves only near-equal candidates open. Stated in the Decisions.
2. Masks per query and per candidate need no device mask: the host leaves
   excluded rows out before the upload and maps the indices back, so the pair
   count the policy sees is the work done. In the spec.
3. `lib_gpu` gains a dependency on `lib_lfd`. It is MIT and untagged;
   `make license-check` and `make core-build` run on the `BUILD.bazel` change.

## 2026-12-21 -- readiness

- Dry red: `test_switched_matcher.cpp` does not exist; the cases named in
  `test_calibrate.cpp` and `test_le_gpu.py` do not exist yet. Read, not run.
- Checks that cannot run: every `Validate:` command is available here. No
  device: `DeviceMatchesCpu` skips, and is deferred to a machine with one.
- Planned, not stumbled on: the registry overlay, its digest and the lockfile
  are task 2.1.
- Questions: none asked; D-001 to D-003 record the answers taken.
- Grants: `[toolchain]`, from the change, accepted by the owner for the overlay
  edit on 2026-12-21.
- Dependencies: no `disjoint` entry.
- Testing mode: tdd stands.

Verdict: ready: unattended
