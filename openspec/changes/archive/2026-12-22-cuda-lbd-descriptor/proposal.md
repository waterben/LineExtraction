# Proposal

## Why

After matching, computing the LBD descriptor is the costly part of the
line-feature stage: per line it samples the gradient at every pixel of a region
as long as the line and 63 rows high, on one CPU thread. The lines are
independent of each other, which suits a GPU. `libs/gpu` already decides per
piece of work between the CPU and CUDA and matches descriptors there; this
change adds the descriptor, with `FdcLBD` of `lib_lfd` as the reference.

## What Changes

- `lsfm::SwitchedLbd` (header `gpu/lbd.hpp`, in `lib_gpu`) computes the LBD
  descriptors of a set of line segments from the two gradient images, `short`
  or `float`, into one matrix with a descriptor per row, the form
  `SwitchedMatcher` takes. Per call it reports which backend ran and why.
- Per call it asks `choose_backend` with the operation `lbd.<bands>x<width>` and
  the number of pixels the descriptors sample.
- On the GPU a kernel of this package (`src/lbd_kernel.cu`) sums the gradients
  of each region row and of each band, in the order and precision of `FdcLBD`,
  and the host turns the band sums into descriptors with the code `FdcLBD` runs,
  so the descriptors are the CPU's to the last bit.
- That shared code, the band weights and the step from band sums to descriptor,
  moves from inside `FdcLBD` to a class of its own in `lib_lfd`. The results of
  `FdcLBD` do not change.
- `//libs/lfd:lib_lfd_lbd` is a target of the LBD headers alone, so `lib_gpu`
  still links no ARPACK, LAPACK or BLAS.
- `lsfm_gpu_calibrate` also times the descriptor at its descriptor counts.
- `le_gpu.SwitchedLbd` is the Python binding.
- A Google Benchmark target times the descriptor in each mode at 1000, 4000 and
  10000 lines.

Non-goals:

- No device-resident gradient or descriptor: input and output are host matrices,
  and headers name no CUDA type.
- No other descriptor (`GenericDescriptor.hpp`, the binary OpenCV LBD), and no
  `double` descriptors.
- No caller of `FdcLBD` is switched to this class, and `FdcLBD` gets no faster.

## Capabilities

### New Capabilities

- `gpu-lbd`: the LBD descriptor of line segments that follows the backend
  policy, its equality with the CPU descriptor, and its calibration.

### Modified Capabilities

None. The calibration requirements of `gpu-gradient`, `gpu-frequency-filters`
and `gpu-matcher` stay true; the command writes one more operation.

## Impact

- Code: `libs/gpu` (`include/gpu/lbd.hpp`, sources, a kernel, tests, benchmark,
  `calibrate.hpp`, `BUILD.bazel`, `README.md`), `libs/gpu/python`, `libs/lfd`
  (`FeatureDescriptorLBD.hpp`, `detail/lbd_bands.hpp`, `BUILD.bazel`, a test).
- Dependencies: `lib_gpu` depends on `lib_lfd_lbd`, `le_gpu` imports
  `le_geometry` for the line segment type. No third-party dependency is added.
- License: the kernel and `detail/lbd_bands.hpp` carry over the algorithm of
  `FeatureDescriptorLBD.hpp`, whose origin `docs/LICENSES.md` lists as open; its
  row names the new files too.
- Documents made stale: `libs/gpu/README.md`, `libs/gpu/python/README.md`,
  `docs/BAZEL.md` (the benchmark table, the calibration paragraph, the module
  table), `docs/LICENSES.md`, `libs/lfd/README.md` (the LBD entry names the
  target), `docs/internal/backlog.md` (its LBD item).
  `evaluation/performance/README.md` gains the measured times. `README.md`,
  `docs/development/ci.md`, `libs/lfd/python/README.md`,
  `tools/bazel/features/README.md` and the specs stay accurate.
  Lister terms: `--path libs/gpu --path libs/lfd/BUILD.bazel --path
  libs/lfd/include/lfd/FeatureDescriptorLBD.hpp --term FdcLBD --term
  SwitchedMatcher --term lsfm_gpu_calibrate --term lib_lfd_matching`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path; the device cases skip
  without a device and run on the owner's GPU machines.

## Sequence

This is change 2 of 4 of the CUDA plan's M5: matching, then this one, then the
generic descriptors, then the stereo and motion filters on the GPU.

## Decisions

- The device computes the band sums and the host the descriptor from them. The
  sums are where the time goes (thousands of samples per line); the rest is 72
  values per line and ends in an OpenCV norm whose summation order a kernel
  could not promise to repeat. The step then exists once, in `lib_lfd`.
- Equality is exact rather than within a tolerance. Every row sum and every band
  sum is serial on the CPU, so a kernel with one thread per region row and one
  per band repeats it operation by operation, with separate multiplications and
  additions where the compiler would otherwise fuse them.
- The policy's size is the number of sampled pixels, over all lines the length
  in pixels times the region's height. It follows the CPU's time, which the
  number of lines alone does not. The upload of the two gradient images depends
  on the image size and is not in it; the calibration measures it at 1920x1080.
- A line that is not finite, or whose region reaches beyond 2^24 pixels from the
  origin, is refused: `FdcLBD` converts such a coordinate to `int` or stops
  advancing along the line, neither of which has a defined result.
- A call without a line, or whose lines are all shorter than a pixel, runs on
  the CPU: there is nothing to sample.
- A device error, running out of device memory included, falls back to the CPU
  and says so in the reason.
- `--counts` of the calibration command sets the counts of matching and of the
  descriptors: one line gives one descriptor, so one sweep covers both.
- Profile balanced: a kernel, a library class, a command and Python, with device
  code that needs a GPU to prove.
