# Proposal

## Why

The CPU's zero crossing search and its suppression were fixed: the search tests both
pixels to the right for a zero, the suppression chooses the direction without an
overflow, the squared magnitude stops at `INT_MAX`, and a border outside the valid range
is bounded. `SwitchedEdgeSource` promises the CPU's results on the device, and its
kernels still compute the old ones. The overflow was also the reason why a Sobel of 7 taps
stayed on the CPU, and that reason is gone.

## What Changes

- The zero crossing kernel looks at the second pixel to the right, and searches from
  border 1 above and to the left.
- The suppression kernel chooses the direction without an overflow and counts the first
  of several equal pixels across a saturated diagonal edge. The squared magnitude stops
  at `INT_MAX`.
- Derivatives run on the device up to a response of 2^24, up to which the filters'
  `float` sums are exact. A Sobel of 7 or 9 taps now does; one of 11 taps does not.
- An `nms_border` below 1 runs on the device and acts as 1.

Non-goals:

- No device path for `es_use_dir`, for `es_dir_ops` 2 or for a border that leaves no
  pixel.
- No larger Sobel kernels for the line chains of `libs/gpu`.
- No change to CPU code.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `gpu-edge-source`: which derivatives and borders run on the device, and equal results
  for saturated derivatives and for zeros in a Laplacian.

## Impact

- Code: `libs/gpu/src/crossing_kernel.cu`, `crossing_kernel.hpp`, `nms_kernel.cu`,
  `nms_kernel.hpp`, `magnitude_kernel.cu`, `edge_stage.cpp`,
  `libs/gpu/include/gpu/edge_source.hpp`, `detail/edge_stage.hpp` and
  `libs/gpu/tests/test_switched_edge_source.cpp`.
- Dependencies: none.
- Documents: `libs/gpu/README.md` lists what stays on the CPU and is updated.
  Lister terms: `--path libs/gpu/src/crossing_kernel.cu --path libs/gpu/src/nms_kernel.cu
  --path libs/gpu/src/edge_stage.cpp --term SwitchedEdgeSource --term nms_border`.
- CI: the cases that compare the GPU with the CPU skip without a device. They are
  run by hand on a machine with a device, on Linux and on Windows.

## Decisions

- One limit for every filter, 2^24, instead of one for each reason: one of the two
  backends sums the products in `float`, the device for a derivative and OpenCV for a
  Laplacian, and with integral weights that is exact up to there.
- The direction is chosen in 32 unsigned bits, which hold the largest value,
  32768 * (13573 + 65536), and cost a GPU less than the 64 bits of the CPU.
- Borders below 1 go to the device because the CPU gives them a meaning now.
- Profile balanced: the workflow's own; the change is small but alters a specified
  behavior.
