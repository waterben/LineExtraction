# Proposal

## Why

The line detectors `LsdEL`, `LsdEP`, `LsdHoughP` and, through `LdHough`, `LsdLd`
start from an edge source: a gradient, non-maximum suppression (NMS) and the list of
seed pixels. `SwitchedGradient` moved the gradient to the GPU, but its result
goes back to the CPU for the suppression, and its `float` L2 magnitude is not
the squared `int` magnitude the detectors use, so none of them can take it. This
change runs the whole edge source on the device and hands the detectors what
they read today.

## What Changes

- `lsfm::SwitchedEdgeSource<CPU>` (header `gpu/edge_source.hpp`) derives from a
  CPU edge source, `EdgeSourceGRAD` of a `DerivativeGradient<uchar, short, int,
  ...>` with the quadratic magnitude and `FastNMS8` or `FastNMS4`, and follows
  the backend policy per image. On the CPU it is that source. On the device it
  filters, squares, suppresses and compacts there, and gives the same `gx`, `gy`,
  magnitude, direction, direction map, seeds and maximum.
- It keeps the options, constructors, constants and types of the CPU source, so
  it replaces the edge source type of a detector's template and nothing else
  changes. `SwitchedSobelEdgeSource<FT>` names the one the detectors default to.
- A private kernel computes the squared magnitude, the direction map and the
  seed mask from the device's `short` derivatives.
- The code that decides whether a gradient's kernel and image can run on the
  device, and the device filters, become private pieces that `SwitchedGradient`
  and the edge source share. `SwitchedGradient` does not change.
- `DerivativeGradient` returns its derivative operator, whose kernels the device
  applies.

Non-goals:

- No Otsu threshold and no hysteresis on the GPU, no zero crossing and no
  Laplace, quadrature or phase-congruency source: later changes.
- No calibration row, benchmark row or Python binding: a later change. Until then
  mode `auto` uses `min_pixels`.
- No interpolating NMS (`PreciseNMS`), no NMS from the direction image
  (`es_use_dir`) and no threshold images on the device; the first is refused at
  compile time, the second runs on the CPU.
- `LsdLdES` is left out: it does not compile with any edge source, its default
  included, since its `const` `imageData()` changes a member. The backlog says so.
- No default of a detector changes, and `lib_edge` and `lib_lsd` do not depend on
  `lib_gpu`.

## Capabilities

### New Capabilities

- `gpu-edge-source`: an edge source that follows the backend policy, and the
  equality of its device results with the CPU edge source's.

### Modified Capabilities

## Impact

- Code: `libs/gpu` (`include/gpu/edge_source.hpp`,
  `include/gpu/detail/edge_stage.hpp`, `src/edge_stage.cpp`,
  `src/edge_stage_cuda.cpp`, `src/device_edges.hpp`, `src/nms_kernel.hpp`,
  `src/nms_kernel.cu`, `src/device_derivatives.{hpp,cpp}`,
  `src/device_support.{hpp,cpp}`, `src/compaction_kernel.cu`,
  `src/current_device.cuh`, `src/gradient.cpp`, `src/gradient_cuda.cpp`, a test,
  `BUILD.bazel`), `libs/imgproc/include/imgproc/derivative_gradient.hpp`.
- Dependencies: `lib_gpu` gains `//libs/edge:lib_edge`; its tests gain
  `//libs/lsd:lib_lsd`. Neither library depends on `lib_gpu`. No external one.
- Documents made stale: `libs/gpu/README.md` (it names the gradient as the only
  switched stage), `docs/internal/backlog.md` (the item this executes,
  one for `LsdLdES` and one for the suppression's border).
- Staying accurate: `docs/LICENSES.md`, `docs/BAZEL.md`,
  `evaluation/performance/README.md`, `libs/edge/README.md`,
  `libs/imgproc/README.md`, `libs/lsd/README.md`, `libs/gpu/python/README.md`,
  `openspec/specs/gpu-gradient/spec.md`,
  `openspec/specs/gpu-backend-policy/spec.md` and
  `openspec/specs/tooling-cuda-build-ci/spec.md`.
  Lister terms: `EdgeSourceI`, `EdgeSourceGRAD`, `SwitchedGradient`, `lib_gpu`,
  `DerivativeGradient`.
- Other work: the GPU frequency filters, merged into `cuda` meanwhile, and the GPU
  matcher in an open pull request add stages to `libs/gpu/BUILD.bazel` and
  `libs/gpu/README.md`; the edits here are lines beside theirs.
- CI: `cuda.yml` compiles the kernel. The device cases run by hand on a machine
  with a GPU.

## Decisions

- Deriving from the CPU source, not implementing `EdgeSourceI` anew: the
  detectors use the source as a template argument and read its options, its
  `NUM_DIR` and its filter's types, which a derived class has without a copy.
- `SwitchedEdgeSource`, after `SwitchedGradient`, rather than `GpuEdgeSource`:
  it runs on the CPU as often as on the GPU.
- The results are equal, not close: derivatives are `short` and already equal on
  the device, and the magnitude and the comparisons of the NMS are `int`.
- A kernel whose response to an 8-bit image can exceed 27 145 runs on the CPU:
  above it the `int` products of `lib_edge`'s NMS overflow, which has no defined
  result to equal. Sobel 3 and 5 and Scharr stay below; Sobel 7 does not.
- The seeds and the direction map are downloaded in `process`, where an error can
  still fall back to the CPU, and every detector reads them. The magnitude and the
  derivatives are downloaded when first read; the direction is computed from the
  derivatives by the CPU's operator, so it is equal as well.
- The maximum magnitude is taken on the CPU from the downloaded magnitude when it
  is asked for: only one detector's option reads it.
- Profile balanced, from the tier: one package, a kernel whose result a test
  compares exactly.
