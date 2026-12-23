# Proposal

## Why

`main` repaired several CPU classes whose results the GPU code of `libs/gpu` promises to
give: the motion line filter now applies its largest distance and compares directions
across 0 degrees, a response that only touches zero is no zero crossing, a crossing's step
no longer wraps in `short`, and a Sobel kernel of 7 taps or more from 8-bit images to
`short` is scaled to fit. The copies of these rules in the kernels still give the old
results.

## What Changes

- `SwitchedMotionLineFilter` takes a largest distance, 200 pixels by default as
  `MotionLineFilter` does, and compares directions modulo a full turn, on both backends.
- The zero crossing kernels ignore a zero between two values of the same sign, and take
  the step of a crossing in `int`.
- A Sobel of 7 taps runs on the device with its scaled weights. One of 9 taps or more runs
  on the CPU in every mode, for `SwitchedEdgeSource` and `SwitchedGradient`: its responses
  can lie halfway between two whole numbers.
- `SwitchedGradient` leaves a derivative whose response can exceed 2^24 to the CPU, as
  `SwitchedEdgeSource` does: the device's `float` sums are not exact there.
- The left-right descriptor's shared code holds a variance at 0 or above, and the kernel
  finds a pixel by rounding down as the interpolators do.

Non-goals:

- No device path that reproduces the order of the CPU's `float` sums.
- No larger Sobel kernels for the line chains.
- No repair of the lines `MotionLineFilter` has no result for.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `gpu-edge-source`: which Sobel kernels run on the device, and which zeros and steps of a
  Laplacian are crossings.
- `gpu-gradient`: which Sobel kernels run on the device.
- `gpu-line-filters`: the largest distance and the comparison of directions of the motion
  filter.

## Impact

- Code: `libs/gpu/src/crossing_kernel.cu`, `lr_kernel.cu`, `device_support.cpp`,
  `edge_stage.cpp`, `gradient.cpp`, `line_pairs.cpp`, `line_filter.cpp`,
  `libs/gpu/include/gpu/line_filter.hpp`, `detail/line_pairs.hpp`, `gradient.hpp`,
  `edge_source.hpp`, `libs/gpu/python/src/gpu_binding.cpp` and the tests of these.
- API: `MotionFilterSpec::max_distance` and the Python argument `max_distance` are new.
- Dependencies: none.
- Documents: `libs/gpu/README.md` and `libs/gpu/python/README.md` are updated, and
  `evaluation/performance/README.md` where its measurements predate the change.
  Lister terms: `--path libs/gpu/src/crossing_kernel.cu --path libs/gpu/src/line_pairs.cpp
  --path libs/gpu/src/device_support.cpp --term SwitchedMotionLineFilter --term
  MotionFilterSpec`.
- CI: the cases that compare the GPU with the CPU skip without a device. They are run by
  hand on a machine with a device, on Linux and on Windows.

## Decisions

- Whether both backends round a derivative alike is computed from its weights, not from a
  list of sizes: every response is a multiple of the smallest weight, 1/5 for a Sobel of 7
  taps, which stays 0.1 away from the middle of two whole numbers, and 1/70 for one of 9
  taps, which can lie on it. The CPU's own result there depends on the order in which
  OpenCV sums on that processor, so no device code can match it.
- The default of `max_distance` is the CPU class's own, so a caller of either class gets
  the same pairs. Pairs farther apart than 200 pixels, which the switched filter kept
  before, are gone unless it is set to 0.
- `max_distance` is the last member of `MotionFilterSpec`, so an initialization by position
  keeps its meaning.
- Profile balanced: the workflow's own; the change alters specified behavior in small
  places.
