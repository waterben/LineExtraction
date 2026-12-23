# Proposal

## Why

The switched edge source finds and links edges on a GPU, but nothing measures it:
no calibration names its operations, so mode `auto` decides by the default
threshold; no benchmark says what a line detector gains from it; and Python cannot
use it.

## What Changes

- `lsfm_gpu_calibrate` and a new `calibrate_edges` time the edge sources of the
  Sobel, the Scharr and the Laplace kind and write `edges.sobel.3`,
  `edges.scharr.3` and `edges.sobel.3.laplace.3` beside the other operations.
- `eval_performance` gets a test `GPU Lsd`: `LsdEL`, `LsdEP`, `LsdHoughP` and
  `LsdHough` from the image to the line segments, on one CPU thread, on all of
  them, and on the switched edge source in each mode.
- `le_gpu` exposes the switched edge sources as `EdgeSourceI` of `le_edge`, and
  `calibrate_edges`. `le_edge` gets its edge segment detectors for the `int` squared
  magnitudes these sources give, and refuses a source of another magnitude type.
- The results on the GTX 1060, and what they say about the default threshold.

Non-goals:

- No new default threshold: that is a person's choice, with these numbers.
- No switched line detector in `le_lsd`, which would make it depend on `le_gpu`.
- No multi-threaded edge source in the library. The benchmark's is a baseline.
- No change to the detectors or to what the edge source computes.

## Capabilities

### New Capabilities

### Modified Capabilities

- `gpu-edge-source`: the calibration of its operations and its Python classes.
- `evaluation-gpu-benchmark`: the line detectors, end to end.

## Impact

- Code: `libs/gpu` (`include/gpu/edge_source.hpp`, `include/gpu/detail/edge_stage.hpp`,
  `src/edge_stage.cpp`, `include/gpu/calibrate.hpp`, `src/calibrate.cpp`, `apps/gpu_calibrate.cpp`, `python/`,
  tests), `libs/edge/python`, `evaluation/performance` (`src/gpuLsd.cpp`,
  `src/gpuFrequency.cpp`, `support/device_task.hpp`, `support/parallel_edges.hpp`, two
  tests, a calibration file).
- Dependencies: none.
- Documents made stale: `README.md`, `libs/gpu/README.md`, `libs/gpu/python/README.md`,
  `libs/edge/python/README.md`, `evaluation/performance/README.md`,
  `docs/BAZEL.md` (what `le_gpu` holds), `docs/internal/backlog.md` (the item this
  executes).
- Staying accurate: `libs/edge/README.md`, `libs/lsd/README.md`, `docs/JUPYTER.md`,
  `docs/LICENSES.md`. Lister terms: `SwitchedEdgeSource`,
  `lsfm_gpu_calibrate`, `EsdLinking`.
- CI: the CPU build runs the calibration, binding and baseline tests; `cuda.yml`
  compiles `GPU Lsd`. The device cases and the measurement run by hand on a machine
  with a GPU.

## Decisions

- The calibration times what a line detector needs: the direction map, the seeds and
  the magnitude. The derivatives stay on the device, though `LsdHough` reads them, and
  the direction, through `LsdLd` without using them; the backlog gets that defect.
- It runs on the noise image of the other operations. The CPU's time depends on the
  share of edge pixels, and with the default thresholds noise is close to a photo
  there (37 % against 31 to 36 % in five photos of BSDS500), while a smooth random
  texture has 11 % and no zero crossings.
- Three sources, those the detectors can use by an alias or by the default taps. The
  operation name does not say 4 or 8 directions, whose cost is the same.
- The multi-threaded baseline spreads the edge source over all cores, in bands of
  rows, and leaves the rest of the detector on one thread, as the switched detector
  does. Its results equal the CPU source's.
- `LsdHough` is `LsdLd` over `LdHough`, so the four rows cover `lsd_el`, `lsd_ep`,
  `lsd_hcv` and `lsd_ld`.
- Profile balanced, from the tier.
