# Proposal

## Why

The frequency-domain operators (the Log-Gabor quadrature filter and the two
phase congruency operators built on filter banks) run three transforms per
scale on the CPU, and they are the slowest operators on large images. The GPU
benchmark shows the FFT itself winning on the card. `libs/gpu` already decides
per image between the CPU and CUDA; these operators are the next ones to ask it.

## What Changes

- `lsfm::SwitchedQuadratureLgf` (header `gpu/frequency.hpp`, in `lib_gpu`) is a
  `Quadrature<uchar, float, float, float, float>` that runs the Log-Gabor
  quadrature filter of `QuadratureLGF<uchar, float>` on the CPU or the GPU.
- `lsfm::SwitchedPhaseCongruency` (same header) is a
  `PhaseCongruency<uchar, float, float, float, float>` for the two filter-bank
  operators, `PCLgf` (Log-Gabor) and `PCSqf` (difference of Poisson).
- On the GPU the filter bank is built once per image size with the CPU classes'
  own filter functions, uploaded and kept; the image goes through cuFFT
  (`cv::cuda::DFT`) with the padding the CPU uses, and every result is computed
  on the card and downloaded when first read. The one exception is the noise
  estimate, which reads one downloaded plane on the host.
- `lsfm_gpu_calibrate` also times these operators and writes their crossovers,
  so mode `auto` decides them from measurements.
- `le_gpu` exposes both classes.
- `evaluation/performance` gets benchmark rows for both classes in each mode,
  beside a single-threaded and a multi-threaded CPU row. The CPU classes run on
  one thread, so the multi-threaded row is a parallel version of the same
  computation that lives with the benchmark.

Non-goals:

- No device-resident input or output: headers name no CUDA type. A chained
  pipeline that keeps results on the card is a later step.
- Not `PCLSqf`, `PCLSq`, `PCMatlab`, `QuadratureSF` on its own, `QuadratureG2`
  or `QuadratureS`, and no pixel type other than 8-bit input and `float` output.
- No change to any detector or edge source.
- No change to the CPU operators' results.
- No speedup is promised here: the numbers come from a run on a machine with a
  GPU and are recorded in `evaluation/performance/README.md`.

## Sequence

This is M2 of the CUDA plan. It builds on the backend policy (M1) and is
independent of the GPU edge source (M3) and of matching (M5).

## Capabilities

### New Capabilities

- `gpu-frequency-filters`: quadrature and phase congruency operators that follow
  the backend policy, their agreement with the CPU operators, their calibration
  and their Python binding.

### Modified Capabilities

- `evaluation-gpu-benchmark`: the results of the frequency-domain operators may
  be recorded over 10 runs instead of 50, because one run of a CPU class takes
  up to 15 s on a 24 MP image, and their multi-threaded rows have bounds of
  their own.

## Impact

- Code: `libs/gpu` (new header, sources, tests, `BUILD.bazel`, `README.md`,
  `calibrate.hpp`/`calibrate.cpp`), `libs/gpu/python`,
  `evaluation/performance` (benchmark rows).
- Dependencies: under the CUDA flag `lib_gpu` also uses
  `@opencv_contrib//:cudaarithm`'s DFT, already linked. No new third-party
  dependency.
- Memory: the device keeps two complex filters per scale at the DFT size, about
  35 MB per scale at 1080p and 140 MB per scale at 4K.
- Documents: `libs/gpu/README.md`, `libs/gpu/python/README.md` and
  `evaluation/performance/README.md` are made stale and are updated by tasks.
  `docs/BAZEL.md` names the calibration command and is checked by the same
  task. `README.md`, `docs/LICENSES.md`, `docs/development/ci.md`,
  `openspec/specs/gpu-gradient/spec.md` and
  `openspec/specs/tooling-cuda-build-ci/spec.md` stay accurate.
  Lister terms: `--path libs/gpu --path evaluation/performance
  --term SwitchedQuadratureLgf --term SwitchedPhaseCongruency
  --term calibrate_frequency --term lsfm_gpu_calibrate`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path. The cases that compare
  the GPU with the CPU skip without a device and no job of this branch runs
  them; they are run by hand on a machine with a device, and the tasks record it.

## Decisions

- One class for quadrature and one for phase congruency, not one per CPU class:
  `PCLgf` and `PCSqf` differ only in their filter bank and in which part of the
  odd transform is the x component.
- The switched classes hold the CPU operator and take the CPU path, the value
  ranges and the thresholds from it, so CPU mode is the CPU class bit for bit.
- The device filters come from the CPU classes' public static functions
  (`createFilter`, `logGaborFilter`, `createFilterC`), so there is one
  definition of each filter.
- The transforms are complex to complex, as the CPU's `fft2` is: the odd filter
  is not Hermitian, so a real-to-complex shortcut would not give both odd
  components. A half-spectrum variant is a later optimization.
- The noise estimate (the median of the first scale's amplitude) runs on the host
  with the CPU's own function. The CPU classes' other estimate, the Rayleigh
  mode, is refused, because its function writes out of bounds for some images. A device median would be a
  second definition of the estimate; the cost is one plane downloaded per image.
- A phase congruency bank of fewer than two scales runs on the CPU in every
  mode, because the frequency spread divides by `nscale - 1`.
- Operation names carry the number of scales (`frequency.quadrature_lgf.1`,
  `frequency.pc_lgf.4`, `frequency.pc_sqf.4`), so each has its own crossover.
- Agreement is stated as a tolerance, not bit equality: cuFFT and OpenCV's CPU
  DFT round differently.
- Profile balanced: new behavior across one package with numeric equivalence
  that needs a careful hand and cannot be run on a GPU in the cloud session.
