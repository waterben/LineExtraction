# Tasks

## 1. WP-001 The switched quadrature filter

Depends: none
Covers: The switched frequency operators follow the backend policy; The GPU results agree with the CPU results
Touches: `libs/gpu/**`

- [x] 1.1 Run the CPU quadrature filter through `SwitchedQuadratureLgf` with the policy and report the choice
  - Test: `libs/gpu/tests/test_frequency.cpp::QuadratureCpuPath` -- fails today because `gpu/frequency.hpp` does not exist
  - Change: `libs/gpu/include/gpu/frequency.hpp`, `libs/gpu/src/frequency.cpp`, `libs/gpu/tests/test_frequency.cpp`, `libs/gpu/BUILD.bazel`
  - Validate: `bazel test //libs/gpu:test_frequency`
  - Outcome: 2026-12-21: red: `test_frequency` did not build, no `gpu/frequency.hpp`; green: `bazel test //libs/gpu:test_frequency` passes (in mode cpu every result equals `QuadratureLGF<uchar, float>` bit for bit for a DFT-size and a padded image and two parameter sets, ranges and names, a build or machine without a device on the CPU in every mode, a size below the threshold on the CPU, changing sizes, a region, refused images and parameters). `libs/gpu/BUILD.bazel` needed no change: its globs pick the new files up.
- [x] 1.2 Run the filter on the GPU with a filter bank kept on the card
  - Test: `libs/gpu/tests/test_frequency.cpp::QuadratureDeviceMatchesCpu` -- skips without a device
  - Change: `libs/gpu/src/device_frequency.hpp`, `libs/gpu/src/frequency_cuda.cpp`, `libs/gpu/src/frequency.cpp`, `libs/gpu/tests/test_frequency.cpp`, `libs/gpu/BUILD.bazel`
  - Validate: `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`
  - Outcome: 2026-12-21: red: no `gpu/detail/frequency_bank.hpp`, and in the CUDA build `ADeviceFailureFallsBackToTheCpu` failed with `this build has no CUDA frequency filter`; green: the CUDA 12.6 build of `//libs/gpu/...` compiles and links, `//libs/gpu:all` passes with and without the CUDA flag, a device that fails falls back to the CPU with the reason, and `TheFilterBankReproducesTheCpuResponses` applies the device's bank with `cv::dft` and `cv::mulSpectrums` and gets the CPU class's even and odd responses within 1e-3. The bank is declared in `include/gpu/detail/frequency_bank.hpp`, where a test can reach it, not in `src/device_frequency.hpp`. On a device: 2026-12-21, `bazel test -c opt --//tools/bazel/features:cuda=true //libs/gpu:test_frequency` at 3630fdf on a GTX 1060 (driver 561.17, CUDA 12.6, Linux) passes all 12 cases, none skipped.

## 2. WP-002 The switched phase congruency operators

Depends: 1.2
Covers: The switched frequency operators follow the backend policy; The GPU results agree with the CPU results
Touches: `libs/gpu/**`

- [x] 2.1 Run `PCLgf` and `PCSqf` through `SwitchedPhaseCongruency` on the CPU
  - Test: `libs/gpu/tests/test_frequency.cpp::PhaseCongruencyCpuPath` -- fails today because the class does not exist
  - Change: `libs/gpu/include/gpu/frequency.hpp`, `libs/gpu/src/frequency.cpp`, `libs/gpu/tests/test_frequency.cpp`
  - Validate: `bazel test //libs/gpu:test_frequency`
  - Outcome: 2026-12-21: red: `test_frequency` did not build, no `SwitchedPhaseCongruency`; green: `bazel test //libs/gpu:test_frequency` passes (in mode cpu every result, phase congruency included, equals `PCLgf` or `PCSqf<uchar, float>` bit for bit for a padded and two unpadded images, the median estimate and a fixed threshold, changing sizes and a region; kind and operation names, ranges, one scale on the CPU in every mode, refused images and parameters). Two defects of the CPU classes, left unchanged: a `PCSqf` that has processed nothing reads past its empty bank on a first image of 128 x 128, so the switched operator builds the bank with a probe image of another size; `rayleighMode` indexes past its edges for some amplitudes, so the switched operator refuses that estimate (D-001).
- [x] 2.2 Accumulate the scales, estimate the noise and compute phase congruency on the GPU
  - Test: `libs/gpu/tests/test_frequency.cpp::PhaseCongruencyDeviceMatchesCpu` -- skips without a device
  - Change: `libs/gpu/src/device_frequency.hpp`, `libs/gpu/src/frequency_cuda.cpp`, `libs/gpu/src/frequency.cpp`, `libs/gpu/tests/test_frequency.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`, `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: 2026-12-21: red: no `make_phase_congruency_bank` or `noise_threshold`; green: `bazel test //libs/gpu/...` passes, the CUDA 12.6 build of `//libs/gpu/...` compiles and links, `//libs/gpu:all` passes with the CUDA flag and `doc-check-cpp` passes. `TheFilterBankReproducesTheCpuResults` applies each bank with `cv::dft`, accumulates and computes phase congruency with OpenCV's CPU calls and the device's noise estimate, and reaches `PCLgf` and `PCSqf` within the bounds (largest phase congruency difference 4.2e-5, no pixel off by 0.01). On a device: 2026-12-21, `bazel test -c opt --//tools/bazel/features:cuda=true //libs/gpu:test_frequency` at 482efd1 on a GTX 1060 (driver 561.17, CUDA 12.6, Linux) passes all 25 cases, none skipped; phase congruency differs by at most 5.7e-5 over 22 comparisons and no pixel is off by 0.01.

## 3. WP-003 Calibration of the frequency operators

Depends: 2.2
Covers: The calibration covers the frequency operators
Touches: `libs/gpu/**`, `docs/BAZEL.md`

- [x] 3.1 Time the frequency operators and write their crossovers with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateFrequency` -- fails today because the calibration knows only gradients
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu/...`
  - Outcome: 2026-12-21: red: `test_calibrate` did not build, no `FrequencyCalibrationSpec` or `CalibrationHost::time_frequency`; green: `bazel test //libs/gpu/...` passes, `//libs/gpu:all` passes with the CUDA 12.6 flag, and `doc-check-cpp`, `format-check-cpp`, `lint-cpp` and clang-tidy on the changed sources pass. `frequency_operation`, now in `gpu/frequency.hpp`, is the one definition of the operation names; `libs/gpu/include/gpu/frequency.hpp`, `libs/gpu/src/frequency.cpp`, `libs/gpu/apps/gpu_calibrate.cpp` and `libs/gpu/BUILD.bazel` (a comment) changed beside the planned files. A host without a timer is refused before anything is timed; an operator the device cannot run is reported and the others are written. The nine default sizes are their own DFT sizes, none with two odd sides. On a device: 2026-12-22, at 67b542e on a GTX 1060 (driver 561.17, CUDA 12.6, Linux, `-c opt`), `//libs/gpu:test_calibrate` passes all 21 cases, none skipped, and `lsfm_gpu_calibrate` exits 0 with all seven operations in its file: the GPU wins from 19,200 pixels for the quadrature filter and from 76,800 for both phase congruency operators; a run at 6048x4032 exits 0 too.

## 4. WP-004 Python and benchmark rows

Depends: 2.2
Covers: The switched frequency operators are available from Python; Measured results are recorded with their setup; Every CPU task in the GPU comparison has a single-threaded and a multi-threaded variant
Touches: `libs/gpu/python/**`, `evaluation/performance/**`

- [x] 4.1 Expose both operators in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_phase_congruency_cpu_mode` -- fails today because `le_gpu` has no such class
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`
  - Validate: `bazel test //libs/gpu/python/...`
  - Outcome: 2026-12-22: red: `le_gpu` had no `SwitchedQuadratureLgf`, `SwitchedPhaseCongruency` or `calibrate_frequency`; green: `bazel test //libs/gpu/python/...` passes (also with the CUDA 12.6 flag: in mode cpu the quadrature results equal `le_imgproc.QuadratureLGF` bit for bit, phase congruency peaks on a step edge, results a later image does not change, bad input and parameters refused). The test file had no `__main__` block, so the Bazel target had run no case before; it does now. `calibrate_frequency` is bound too, `parameters` reads the parameters back, which pins every keyword, and `docs/BAZEL.md` names the operators. `bindings-env`, `typecheck-py`, `ruff` and clang-tidy pass. Not run: the wheel build.
- [x] 4.2 Add benchmark rows for both operators in each mode
  - Test: none -- a benchmark row has no assertion; the build is its check
  - Change: `evaluation/performance/src/gpuFrequency.cpp`, `evaluation/performance/src/main.cpp`, `evaluation/performance/README.md`
  - Validate: `bazel build //evaluation/performance/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //evaluation/performance/...`
  - Outcome: 2026-12-22: `bazel build //evaluation/performance/...` passes, with and without the CUDA 12.6 flag. `GPU Frequency` has `CPU ST`, `CPU MT` and switched cpu, cuda and auto rows for `QuadratureLGF`, `PCLgf` and `PCSqf`. The CPU classes run on one thread (CPU time equals wall time on 4 cores), so the multi-threaded rows are a baseline of their own, `evaluation/performance/support/parallel_frequency.hpp`, with the same filters, a parallel FFT and banded per-pixel work; `//evaluation/performance:test_parallel_frequency` holds it to the CPU classes. It, its test, `support/parallel_bands.hpp` (the inverse transform) and both `BUILD.bazel` files changed beside the planned files. `main.cpp` needed no change. Run without a device on the two synthetic frames: the cuda rows record no time. On a device: 2026-12-22, at 67b542e on the same machine, `GPU Frequency` with `-r 10` on five BSDS500 images, both synthetic frames and two synthetic 6048x4032 images leaves no cell empty; the GPU is faster than `CPU MT` at every size, by 4.9 to 5.4 times at 6048x4032. The table is in `evaluation/performance/README.md`. `test_le_gpu` (45 passed, 3 skipped because they need a machine without a GPU), `test_parallel_frequency` and `test_cuda` pass there.
