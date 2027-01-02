# Proposal

## Why

`SwitchedEdgeSource` finds an image's edges on the device, but what reads them next
still runs on the CPU. `LsdHough` links the weak edges to the strong ones
(hysteresis) from the downloaded direction map, and an Otsu threshold or the
maximum magnitude needs the whole `int` magnitude downloaded, four bytes per
pixel, to end in one number. All three can be computed where the data is.

## What Changes

- `EdgeSourceI::hysteresis` and `hysteresis_binary` become virtual. Their results
  do not change.
- `SwitchedEdgeSource` overrides `hysteresis` and `hysteresis_binary`: after an
  image on the device it links there, by labeling the connected edge pixels, and
  downloads the linked map. The results equal the CPU's.
- `SwitchedEdgeSource::threshold(estimator)` gives what
  `estimator.process(magnitude())` gives for a `ThresholdOtsu<int, N, FT>`, from a
  histogram the device counts. `magnitudeMax` takes the maximum on the device.
- `ThresholdOtsu` gives its bin scale and finds the threshold of a histogram that
  is already counted; `process` uses the same code.
- Where the device fails in one of these, the CPU computes the result from what
  is on the host or can still be downloaded, and the context's warner says so once.

Non-goals:

- `hysteresis_edgels` stays on the CPU: its order is the order of the CPU's search,
  which a device does not reproduce.
- No option that thresholds an image with Otsu inside `process`: the CPU source has
  none, so there is nothing to equal.
- No `LocalThreshold`, `LocalThresholdTiles` or `DynamicThreshold` on the device: no
  detector uses them.
- No change to what `hysteresis_binary` links: it does not follow edge pixels of
  direction 0, which `hysteresis` does. The device does the same, and the backlog
  records the difference.
- No calibration or benchmark row and no Python binding: a later change.

## Capabilities

### New Capabilities

### Modified Capabilities

- `gpu-edge-source`: hysteresis, the Otsu threshold and the maximum magnitude on
  the device, equal to the CPU's.

## Impact

- Code: `libs/gpu` (`include/gpu/edge_source.hpp`,
  `include/gpu/detail/edge_stage.hpp`, `src/edge_stage.cpp`,
  `src/edge_stage_cuda.cpp`, `src/device_edges.hpp`, `src/linking_kernel.{hpp,cu}`,
  `src/magnitude_kernel.{hpp,cu}`, `src/device_image.{hpp,cuh}`, `src/nms_kernel.{hpp,cu}`,
  a test), `libs/edge/include/edge/edge_source.hpp`,
  `libs/edge/include/edge/threshold_estimator.hpp` and a test for the latter.
- Dependencies: none.
- Documents made stale: `libs/gpu/README.md`, `docs/internal/backlog.md` (the item
  this executes, and one for the direction 0).
- Staying accurate: `libs/edge/README.md`, `libs/lsd/README.md`,
  `docs/BAZEL.md`, `docs/LICENSES.md`, `evaluation/performance/README.md`.
  Lister terms: `hysteresis`, `ThresholdOtsu`, `SwitchedEdgeSource`.
- Other work: the GPU line descriptor, in an open pull request, moves a helper out
  of `libs/gpu/src/compaction_kernel.cu`; this change does not touch that file.
- CI: `cuda.yml` compiles the kernels. The device cases run by hand on a machine
  with a GPU.

## Decisions

- Virtual functions, not hiding ones: a caller that holds an `EdgeSourceI&` gets
  the device path too.
- Labeling with a union-find, not repeated dilation: the number of passes does not
  grow with the length of an edge, and no pass waits for a flag from the device.
- The labels take the buffer the seed indices used, which is free after `process`,
  so linking adds only the linked map, one byte per pixel, to the device memory.
- The estimator is the argument of `threshold`, so its range, bins and precision are
  the caller's, as on the CPU; more than 4096 bins do not fit a block's shared
  memory and run on the CPU.
- The histogram is counted on the device and the threshold found by
  `ThresholdOtsu` on the host, so there is one copy of the floating-point part.
- Profile balanced, from the tier: two kernels whose results tests compare exactly.
