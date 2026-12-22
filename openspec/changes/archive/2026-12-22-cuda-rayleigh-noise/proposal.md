# Proposal

## Why

`SwitchedPhaseCongruency` refuses noise method -2, the Rayleigh noise estimate of
`PCLgf` and `PCSqf`, because the CPU's `rayleighMode` wrote past an array for some
images and threw for a black one. That function is fixed, so the refusal has lost
its reason. The same fix gave `PCSqf` a defined odd filter for every image size and
a filter bank for a first image of 128x128, so the code that works around both, and
the documents that warn of them, are out of date.

## What Changes

- `SwitchedPhaseCongruency` takes noise method -2 for both kinds and on both
  backends. On the device the amplitude of the first scale is downloaded, as for
  the median, and the CPU operators' own `rayleighMode` runs on it.
- `le_gpu.SwitchedPhaseCongruency` takes `noise_method=-2`.
- `hist` in `libs/utility`, which `rayleighMode` uses, finds the bin of a value from
  its size instead of comparing it with all 50 bins. The counts stay the same.
- `pc_sqf` gives finite results for an image whose DFT size has two odd sides, on
  both backends. This comes with the CPU fix; the change tests and documents it.
- The first small image that `SwitchedPhaseCongruency` and the benchmark ran
  through `PCSqf` to build its bank is gone, and the benchmark times `PCSqf` on
  images with two odd DFT sides, which it skipped.

Non-goals:

- No histogram on the device: the estimate stays on the host, like the median.
- No change to the results of the CPU operators and no new noise method.
- No new benchmark or calibration row for noise method -2.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `gpu-frequency-filters`: noise method -2 is accepted instead of refused, the
  agreement of the backends says what holds for it, and covers an image whose DFT
  size has two odd sides.

## Impact

- Code: `libs/gpu` (`frequency.hpp`, `detail/frequency_bank.hpp`,
  `frequency.cpp`, tests), `libs/gpu/python` (binding text, tests),
  `evaluation/performance/src/gpuFrequency.cpp`,
  `libs/utility/include/utility/matlab_helpers.hpp` and its test.
- Dependencies: none.
- Documents: `libs/gpu/README.md`, `libs/gpu/python/README.md` and
  `evaluation/performance/README.md` are made stale and are updated by tasks.
  `openspec/specs/evaluation-gpu-benchmark/spec.md` stays accurate.
  Lister terms: `--path libs/gpu/src/frequency.cpp
  --path libs/gpu/include/gpu/frequency.hpp
  --path libs/gpu/python/src/gpu_binding.cpp
  --path evaluation/performance/src/gpuFrequency.cpp
  --term SwitchedPhaseCongruency --term noise_method --term rayleighMode
  --term PCSqf`.
- CI: the cases that compare the GPU with the CPU skip without a device. They are
  run by hand on a machine with a device, on Linux and on Windows.

## Decisions

- The estimate runs on the host with the CPU's own function, so there is one
  definition of it and the device path differs only by the rounding of the
  amplitude. The plane it downloads is the one the median already downloads.
- The mode of a histogram is not continuous: rounding can move the maximum between
  two bins that are almost equally full, and the noise threshold moves with it. The
  spec limits the bound on phase congruency to equal bins for this method.
- Profile balanced: the workflow's own; the change is small but alters a
  specified behavior on two backends.
