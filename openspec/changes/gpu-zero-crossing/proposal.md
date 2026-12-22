# Proposal

## Why

`SwitchedEdgeSource` stands for the gradient edge source with non-maximum
suppression. The other way `lib_edge` finds edges, the sign changes of a Laplacian
(`EdgeSourceLAPLACE`), still runs on the CPU only, although its filter and its
per-pixel test suit a device as well.

## What Changes

- `SwitchedEdgeSource` accepts an `EdgeSourceLAPLACE` whose Laplacian is
  `LaplaceSimple`, `LoG` or `LaplaceCV` from `uchar` to `short`, whose gradient is
  one it accepts already, and whose detector is `ZeroCrossing` with `FastZC`. The
  Laplacian, the zero crossings and the seed list are computed on the device; every
  result equals the CPU source's. Linking, `threshold` and `magnitudeMax` work on
  the device as for the gradient source.
- `EdgeSourceLAPLACE` gives access to its Laplacian filter, `laplaceFilter()`, and
  its default constructor registers the options `es_dir_ops` and those of the
  Laplacian, which only the constructors with options did.
- `LaplaceSimple` and `LaplaceCV` give their kernel, as `LoG` does.

Non-goals:

- No Laplacian in `float` or `double`. OpenCV adds its products in an order, and
  with or without fused operations, that depend on the CPU, so a device cannot
  equal it.
- No `PreciseZC`, and no zero crossing along the direction image (`es_dir_ops` 2,
  which runs on the CPU), for the same reason: they interpolate or turn an angle
  into a vector.
- No quadrature source (`EdgeSourceQUAD`, `EdgeSourceQUADZC`): its filters on the
  device agree with the CPU's within a tolerance only.
- No change to what `zc_base` finds, although one of its zero tests reads the
  pixel it already has. The device does the same, and the backlog records it.
- No calibration or benchmark row and no Python binding: a later change.

## Capabilities

### New Capabilities

### Modified Capabilities

- `gpu-edge-source`: the Laplace edge source on the device, equal to the CPU's.

## Impact

- Code: `libs/gpu` (`include/gpu/edge_source.hpp`,
  `include/gpu/detail/edge_stage.hpp`, `src/edge_stage.cpp`,
  `src/edge_stage_cuda.cpp`, `src/device_edges.hpp`, `src/device_support.{hpp,cpp}`,
  `src/laplace_kernel.{hpp,cu}`, `src/crossing_kernel.{hpp,cu}`,
  `src/magnitude_kernel.{hpp,cu}`, `src/nms_kernel.{hpp,cu}`, a test),
  `libs/edge/include/edge/edge_source.hpp`, `libs/imgproc/include/imgproc/laplace.hpp`
  and a test for each.
- Dependencies: none.
- Documents made stale: `libs/gpu/README.md`, `libs/edge/README.md`,
  `docs/internal/backlog.md` (the item this executes, and one for the zero test).
- Staying accurate: `libs/imgproc/README.md`, `libs/lsd/README.md`,
  `docs/BAZEL.md`, `docs/LICENSES.md`, `evaluation/performance/README.md`.
  Lister terms: `EdgeSourceLAPLACE`, `ZeroCrossing`, `SwitchedEdgeSource`.
- CI: `cuda.yml` compiles the kernels. The device cases run by hand on a machine
  with a GPU.

## Decisions

- One class template for both sources, not a second switched class: the policy, the
  lazy downloads, the linking and the thresholds are the same.
- A kernel of the package's own for the Laplacian, in `int`: the kernels are small,
  not separable in general, and `int` leaves no question of rounding. It takes up to
  11x11 weights, passed with the launch.
- `zc_base` decides pixel by pixel in reading order, and a crossing takes the pixel
  it shares with its right or lower neighbor. The device finds each pixel's
  crossing first, independently, and then settles which of them count: a pixel is
  decided once the pixel above and the one to the left are. This repeats until none
  waits, a few rounds on an image and at most rows plus columns.
- The derivatives and the magnitude are computed with every image, as on the CPU, not
  when first read: the line detectors read them.
- Profile balanced, from the tier: kernels whose results tests compare exactly.
