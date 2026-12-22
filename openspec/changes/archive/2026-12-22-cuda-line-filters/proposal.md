# Proposal

## Why

The stereo and motion matchers first choose which pairs of lines to compare:
`StereoLineFilter::create` and `MotionLineFilter::create` test every pair whose
lines share a bin, on one CPU thread. Measured with `-c opt` on a 4-core cloud
machine, with lines of 20 to 180 pixels in a 1920x1080 image:

| Lines per side | Stereo | Motion | Stereo, every pair without bins |
|---|---|---|---|
| 1000 | 1.4 ms | 3.6 ms | 14 ms |
| 4000 | 25 ms | 20 ms | 211 ms |
| 10000 | 158 ms | 91 ms | 1486 ms |

The tests of two pairs do not depend on each other, which suits a GPU, and with
the descriptors computed there the filter becomes a large part of what is left.

## What Changes

- `lsfm::SwitchedStereoLineFilter` and `lsfm::SwitchedMotionLineFilter` (header
  `gpu/line_filter.hpp`, in `lib_gpu`) give the candidate pairs of two sets of
  lines, those `StereoLineFilter::create` and `MotionLineFilter::create` give, on
  the CPU or on a CUDA device. Per call they report which backend ran and why.
- The result is a list of `DescriptorMatch<float>` sorted by the first line and
  then by the second, which `FmBruteForce::trainMatches` takes.
- Per call they ask `choose_backend` with the operation `filter.stereo` or
  `filter.motion` and the number of pairs.
- On the GPU a kernel of this package (`src/pair_kernel.cu`) tests every pair and
  returns the kept ones. The host prepares each line once: its bins, its angle
  and the values of it that the test compares.
- `//libs/lfd:lib_lfd_filters` is a target of the two line filters alone, so
  `lib_gpu` still links no ARPACK, LAPACK or BLAS.
- `lsfm_gpu_calibrate` also times both filters at its descriptor counts.
- `le_gpu.SwitchedStereoLineFilter` and `le_gpu.SwitchedMotionLineFilter` are the
  Python bindings.
- A Google Benchmark target times both filters in each mode at 1000, 4000 and
  10000 lines.

Non-goals:

- No change to `StereoLineFilter` or `MotionLineFilter`.
- No test of every pair without bins, which `FmBruteForce::train` runs with a
  filter. It keeps about 2 % more pairs in the measurement above.
- No distances on the GPU: the kept pairs are few, and
  `FmBruteForce::trainMatches` computes their distances.
- No filter of points, no `GlobalRotationFilter`, which tests each pair against a
  rotation trained on all lines, and no `double` lines.
- `StereoLineMatcher` and `MotionLineMatcher` keep their own filters. A stereo
  matcher built from the switched descriptor and this filter goes to the backlog.

## Capabilities

### New Capabilities

- `gpu-line-filters`: the candidate pairs of the stereo and the motion line
  filter that follow the backend policy, their equality with the CPU filters, and
  their calibration.

### Modified Capabilities

None. The calibration requirements of the other operations stay true; the
command writes two more.

## Impact

- Code: `libs/gpu` (`include/gpu/line_filter.hpp`, sources, a kernel, tests,
  benchmark, `calibrate.hpp`, `README.md`, `BUILD.bazel`), `libs/gpu/python`,
  `libs/lfd/BUILD.bazel`.
- Dependencies: `lib_gpu` depends on `lib_lfd_filters`. No third-party dependency
  is added.
- License: none to record; both filters are the project's own MIT code.
- Documents made stale: `libs/gpu/README.md`, `libs/gpu/python/README.md`,
  `docs/BAZEL.md` (the benchmark table, the calibration paragraph, the module
  table), `libs/lfd/README.md` (the filters' entries name the target),
  `docs/internal/backlog.md` (its filter item), `README.md` (the module table's
  `le_gpu` row). `evaluation/performance/README.md` gains the measured times.
  `docs/LICENSES.md`, `docs/development/ci.md`, `libs/lfd/python/README.md` and
  the specs stay accurate.
  Lister terms: `--path libs/gpu --path libs/lfd/BUILD.bazel --term
  StereoLineFilter --term MotionLineFilter --term SwitchedLrDescriptor --term
  lsfm_gpu_calibrate --term lib_lfd_lr`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path; the device cases skip
  without a device and run on the owner's GPU machines.

## Sequence

This is change 4 of 4 of the CUDA plan's M5. It builds on the left-right
descriptor's change, whose kernel support header and calibration it extends.

## Decisions

- The result is the set `create` gives, bins included, because the matchers call
  `create`. A device needs no bins to be fast, but without them the result would
  differ from the CPU's.
- The order is by the first and then the second line, not the bin order of
  `create`. `trainMatches` needs the first only and sorts by distance; one order
  on both backends makes the results comparable.
- Where the two overloads of `StereoLineFilter::create` round the bins
  differently, the one with match counts is followed, which the matcher calls
  with its own descriptors.
- The kernel only compares and subtracts, so the kept pairs are the CPU's exactly,
  given a CPU build that fuses no multiplication and addition, the default on
  x86-64.
- Two passes over the pairs, one to count and one to write, need no memory beyond
  the result.
- The policy's size is the number of pairs, the product of the two counts.
- The shared default threshold stays, though on a GTX 1060 the GPU wins only from
  1000 lines per side for motion and 4000 for stereo. A calibration corrects it.
- Lines the CPU code cannot take are refused on both backends: a line that is not
  finite or reaches beyond 2^24 pixels, for the motion filter also a line of the
  new frame beyond 4096 bins, from where on `MotionLineFilter` can loop forever,
  and a moved line of the previous frame that leaves the grid of bins, where
  `MotionLineFilter` stops the program or throws. The caller removes them; the error names the line.
- The motion filter compares angles without the step from 360 to 0 degrees, so it
  loses pairs of nearly horizontal lines. The switched filter does the same, since
  it promises the CPU's result; the backlog gains an item.
- A device error, running out of device memory included, falls back to the CPU
  and says so in the reason.
- Profile balanced: a kernel, library classes, a command and Python, with device
  code that needs a GPU to prove.
