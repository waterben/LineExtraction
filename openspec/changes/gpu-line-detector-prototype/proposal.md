# Proposal

## Why

The line detectors get their gradient, their suppression and their seeds from the
GPU, but every one of them then follows the edges on the CPU, one pixel after
the other. A detector that stays on the device has to replace that walk by
something parallel, which finds other chains and so other segments. Before the
full detector is built, this change designs the parallel version and measures
whether its segments are as good as `LsdCC`'s and whether it is faster.

## What Changes

- A design for a detector that runs on the device from the image to the segments,
  in `docs/adr/`: how edge pixels are linked into chains, how the chains are
  ordered, split and fitted, what `LsdCC` and `LsdCP` need from it, and what a
  build of it still has to decide.
- A prototype of it in `libs/gpu`, private to the package: the same rules as a
  sequential reference on the CPU and as CUDA kernels.
- A program, `//evaluation/performance:compare_line_chains`, that compares the
  prototype with `LsdCC` on an annotated dataset and times both.
- Measured results in `evaluation/performance/README.md`, and the full detector as
  ordered items in `docs/internal/backlog.md`.

Non-goals:

- No public class, no backend policy, no calibration row and no Python binding: the
  detector a program can use is a later change.
- No change to `LsdCC`, `LsdCP` or any other detector.
- No prototype of `LsdCP`'s patterns, of `LsdCC`'s flags (complex search, corner
  rule, thick pixels) or of its gap search: the design covers them.
- No prototype of a false-alarm test (NFA): neither `LsdCC` nor `LsdCP` has one.
- No use of the union-find labels of the open pull request on hysteresis linking.
  Chains give the hysteresis of their own pixels; the design says where labels fit.

## Question

Can a detector that links edge pixels in parallel replace `LsdCC`'s walk without
losing accuracy, and is it faster from image to segments, the copies included?

It can when all of these hold, set before the first measurement:

1. **Accuracy.** On the 102 images of York Urban, matched at 10 pixels as in
   `evaluation/python/results.md`, the prototype's pooled F1 is at most 0.005 below
   `LsdCC`'s and its pooled recall at most 0.02 below, once with `LsdCC`'s default
   parameters and once with the adaptive ones of `DetectorProfile`.
2. **Repeatability.** The device gives the reference's points, chains and split
   positions exactly, and its line parameters within 1e-3 pixels and 1e-4 radians.
3. **Speed.** On the GTX 1060 a 1920x1080 image takes less time on the device, the
   upload and the one download included, than `LsdCC` takes on that machine's CPU.

A miss is an answer too, and is reported with the stage that caused it.

## Impact

- Code: `libs/gpu` (`include/gpu/detail/line_chains.hpp`, `src/line_rules.hpp`,
  `src/line_chains.cpp`, `src/line_chains_cuda.cpp`, `src/chain_kernel.hpp`,
  `src/chain_kernel.cu`, `src/segment_kernel.hpp`, `src/segment_kernel.cu`,
  `src/device_block.cuh`, `src/compaction_kernel.cu`, `src/chain_edges.hpp`,
  `src/index_steps.cuh`, `include/gpu/detail/chain_types.hpp`,
  `include/gpu/detail/device_line_chains.hpp`,
  `tests/test_line_chains.cpp`), `evaluation/performance`
  (`tools/compare_line_chains.cpp`, `BUILD.bazel`).
- Dependencies: none new.
- Documents made stale: `libs/gpu/README.md` (it lists the package's parts),
  `evaluation/performance/README.md` (it lists the programs and results),
  `docs/internal/backlog.md` (it has no item for the detector),
  `docs/adr/README.md` (its index).
- Staying accurate: `libs/lsd/README.md`, `libs/algorithm/README.md`,
  `libs/gpu/python/README.md`, `docs/BAZEL.md`, `docs/LICENSES.md`,
  `evaluation/python/README.md`, `evaluation/python/results.md` and every spec
  under `openspec/specs/`.
  Lister terms: `LsdCC`, `LsdCP`, `lsd_cc`, `gpu_kernels`.
- Other work: the open pull request that adds hysteresis linking changes
  `src/nms_kernel.hpp`, `src/edge_stage_cuda.cpp` and `README.md` of the same
  package. This change edits none of the two sources, and lines of its own in the
  README.
- CI: `cuda.yml` compiles the kernels. The device cases and the timings run by hand
  on a machine with a GPU.

## Decisions

- Chains, not components: a segment needs its pixels in order, which a component
  label does not give. Every edge pixel picks at most one successor and keeps at
  most one predecessor, by local rules alone, so the links form simple paths and
  cycles whatever order the pixels are visited in.
- Ordering by pointer jumping, in a number of rounds logarithmic in the number of
  edge pixels, instead of a walk per chain, which would take as long as the longest
  one.
- Splitting level by level over all chains at once, with the farthest point of a
  range found by an atomic maximum over its inner points; a range's end points have
  distance 0, so each point counts for one range only.
- Fitting from prefix sums of the coordinates in 64-bit integers, which are exact
  and serve ranges that share an end point.
- The rules live in one header that the CPU reference and the kernels both compile,
  so what a machine without a GPU tests is what the device runs.
- The reference is compared with `LsdCC` in two steps: the split and the fit on
  `LsdCC`'s own chains, where they must agree, and the whole on images, where only
  the linking can differ.
- Private to `lib_gpu` (`gpu/detail/`): a prototype promises no interface.
- The architecture decision record is written by a task here, since it binds the
  detector built later.
- Profile balanced: intricate parallel kernels whose result a test compares exactly.
