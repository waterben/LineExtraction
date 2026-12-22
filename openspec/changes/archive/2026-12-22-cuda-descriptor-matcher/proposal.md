# Proposal

## Why

Matching line descriptors compares every query with every candidate, so it grows
with the square of the line count: it is the first part of the line-feature
stage that a GPU pays for. `libs/gpu` already decides between the CPU and CUDA
per piece of work, but only the gradient asks it, and the OpenCV build lacks the
CUDA matchers (`cudafeatures2d`). This change brings brute-force descriptor
matching onto the switch, with the CPU matcher of `lib_lfd` as the reference.

## What Changes

- The `opencv_contrib` overlay of the local registry gains `cudawarping` and
  `cudafeatures2d` (which needs it), built only with `--@opencv//:with_cuda`.
- `lsfm::SwitchedMatcher` (header `gpu/matcher.hpp`, in `lib_gpu`) matches two
  sets of `float` descriptors (one per row) by L2 distance: the `k` nearest
  candidates per query, an optional maximum distance and optional inclusion
  masks. It returns the same `Graph` structure `FmBruteForce<float,
  FdMat<float>>` fills, and per call reports which backend ran and why.
- Per call it asks `choose_backend` with the operation `match.l2.<size>` and the
  number of descriptor pairs (queries times candidates).
- On the GPU, `cv::cuda::DescriptorMatcher` picks the `k` candidates and the
  host recomputes their distances with the CPU's own `FdMat::distance`, so a
  pair's distance is the CPU's to the last bit.
- `lsfm_gpu_calibrate` also times matching at a list of descriptor counts and
  writes the crossover in descriptor pairs to the same calibration file.
- `le_gpu.SwitchedMatcher` is the Python binding.
- A Google Benchmark target times the matcher in each mode at 1000, 4000 and
  10000 descriptors.

Non-goals:

- No descriptor computation on the GPU, and no device-resident input or output:
  headers name no CUDA type.
- No binary (Hamming) descriptors, and no per-pair `FeatureFilter`: the stereo
  and motion filters are a later change.
- No matcher of `libs/lfd` is switched to this class.
- No ratio test or cross check: `FmBruteForce` has neither.

## Capabilities

### New Capabilities

- `gpu-matcher`: brute-force descriptor matching that follows the backend
  policy, its equivalence to the CPU matcher, and its calibration.

### Modified Capabilities

None. `gpu-gradient`'s requirements on the calibration command stay true; the
command writes more operations into the file.

## Impact

- Code: `libs/gpu` (`include/gpu/matcher.hpp`, sources, tests, benchmark,
  `calibrate.hpp`, `BUILD.bazel`, `README.md`), `libs/gpu/python`,
  `tools/bazel/registry/modules/opencv_contrib/4.12.0` (overlay and
  `source.json` digest), `libs/lfd/BUILD.bazel` (the target
  `lib_lfd_matching`).
- Dependencies: `lib_gpu` depends on `lib_lfd_matching`, the headers of the
  brute-force matcher split out of `lib_lfd`; under the CUDA flag also on
  `@opencv_contrib//:cudafeatures2d`, which builds `cudawarping` and
  `@opencv//:features2d`. These are parts of opencv_contrib and OpenCV that the
  license ledger already covers (Apache-2.0).
- Hard stop: the overlay is under `tools/bazel/registry/`, the `local-registry`
  stop, grant `toolchain`.
- Documents made stale: `libs/gpu/README.md`, `libs/gpu/python/README.md`,
  `docs/BAZEL.md` (the CUDA modules the flag builds),
  `tools/bazel/features/README.md`. `README.md`'s row for `gpu/` stays accurate
  unless it lists the stages; `openspec/specs/gpu-gradient/spec.md` stays
  accurate. `evaluation/performance/README.md` gains the measured times.
  Lister terms: `--path libs/gpu --path
  tools/bazel/registry/modules/opencv_contrib --term SwitchedGradient --term
  cudafilters --term lsfm_gpu_calibrate`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path; the device cases skip
  without a device and run on the owner's GPU machines.

## Sequence

This is change 1 of 4 of the CUDA plan's M5: matching, then the LBD descriptor,
then the generic descriptors, then the stereo and motion filters on the GPU.

## Decisions

- The matcher lives in `lib_gpu` and depends on `lib_lfd_matching`, as the
  gradient lives there and depends on `lib_imgproc`: `lib_lfd` stays free of the
  switch and of CUDA, and `lib_gpu` does not link the ARPACK, LAPACK and BLAS
  that `lib_lfd` needs for its pairwise matcher.
- The result is `FmBruteForce`'s `Graph`, so a caller of the CPU matcher reads
  the GPU's answer the same way.
- The CPU path is `FmBruteForce` itself, not a second brute-force loop.
- The GPU selects candidates and the host recomputes their `k` distances, then
  applies the maximum distance and the order: the recomputation is `queries * k`
  distances, against the `queries * candidates` of the search, and leaves the
  selection among near-equal distances as the only difference.
- The policy's size is the number of descriptor pairs, so `min_pixels` (and
  `LSFM_MIN_PIXELS`) is read as a number of pairs until a calibration holds
  `match.l2.<size>`.
- A request for every candidate (`k` = 0) runs on the CPU: its result is as
  large as the search itself, so the copy and the host sort dominate.
- A device error, running out of device memory included, falls back to the CPU
  and says so in the reason.
- The benchmark is a Google Benchmark target of `libs/gpu`, not a task of
  `evaluation/performance`, whose tasks time images.
- Profile balanced: a new operation across a registry overlay, a library, a
  command and Python, with device code that needs a GPU to prove.
