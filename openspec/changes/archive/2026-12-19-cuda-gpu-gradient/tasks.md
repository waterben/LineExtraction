# Tasks

## 1. WP-001 The kernels and the CPU path of the switched gradient

Depends: none
Covers: The derivative classes expose their kernels; The switched gradient follows the backend policy
Touches: `libs/imgproc/**`, `libs/gpu/**`

- [x] 1.1 Return the two separable kernels of the Sobel, Scharr and Gaussian derivatives
  - Test: `libs/imgproc/tests/test_derivative.cpp::KernelAccessors` -- fails today because the derivative classes have no kernel accessors
  - Change: `libs/imgproc/include/imgproc/derivative.hpp`, `libs/imgproc/tests/test_derivative.cpp`
  - Validate: `bazel test //libs/imgproc:test_derivative`, `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: 2026-12-19: red: `derivativeKernel` and `smoothingKernel` did not exist; green: `test_derivative` passes, three new cases apply the exposed kernels with `cv::sepFilter2D` and get `process`'s output exactly, for Sobel 3 and 5, Scharr and Gaussian (`short` and `float`). The accessors are named for what the kernels do, not `kernelX`/`kernelY`, since `gy` swaps them.
- [x] 1.2 Run the CPU gradient through `SwitchedGradient` and report the backend and the reason
  - Test: `libs/gpu/tests/test_switched_gradient.cpp::CpuPath` -- fails today because `gpu/gradient.hpp` does not exist
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/gradient.hpp`, `libs/gpu/src/gradient.cpp`, `libs/gpu/tests/test_switched_gradient.cpp`
  - Validate: `bazel test //libs/gpu:test_switched_gradient`, `python3 -m tools.ci.targets run lint-cpp`
  - Outcome: 2026-12-19: red: no `gpu/gradient.hpp`; green: `test_switched_gradient` passes (kind names, operation names with the real tap count, CPU path equal to `DerivativeGradient` bit for bit for Sobel 5, Scharr and Gaussian 7, ranges, a build or machine without a device on the CPU in every mode, a size below the threshold on the CPU, a rejected image, results following the last image). The Gaussian default scale is 100 because a `short` kernel at the CPU class's scale 1 rounds to zero. Lint: `format-check-cpp`, `lint-cpp` pass; clang-tidy on the three new sources found one thing (enum base type), fixed.
- [x] 1.3 Keep a Gaussian derivative with more than 31 taps on the CPU in every mode
  - Test: `libs/gpu/tests/test_switched_gradient.cpp::LargeKernelStaysOnCpu` -- fails today because the gradient has no such rule
  - Change: `libs/gpu/src/gradient.cpp`, `libs/gpu/include/gpu/gradient.hpp`, `libs/gpu/tests/test_switched_gradient.cpp`
  - Validate: `bazel test //libs/gpu:test_switched_gradient`
  - Outcome: 2026-12-19: red: no such rule; green: `LargeKernelStaysOnCpu` passes (a 33-tap Gaussian in mode cuda with a usable device context runs on the CPU, the reason names `33 taps`). The rule covers any kernel of more than 31 taps, not only a Gaussian, since the limit is the filter's.

## 2. WP-002 The GPU path

Depends: 1.2
Covers: The GPU gradient equals the CPU gradient
Touches: `libs/gpu/**`

- [x] 2.1 Filter on the GPU with the CPU kernels and compute magnitude and direction there
  - Test: `libs/gpu/tests/test_switched_gradient.cpp::DeviceMatchesCpu` -- fails today because the CUDA path does not exist; skips without a device
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/src/gradient_cuda.cpp`, `libs/gpu/src/gradient.cpp`, `libs/gpu/tests/test_switched_gradient.cpp`
  - Validate: `bazel test //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_gradient`
  - Outcome: 2026-12-19: red: no CUDA path; green: compiles and links with CUDA 12.6 (`--//tools/bazel/features:cuda=true`, `test_switched_gradient` passes, the device case skips: no GPU in this session). `DeviceMatchesCpu` checks Sobel 3 and 7, Scharr, Gaussian 7 and 31 on a 200x311 image: `gx` and `gy` equal, magnitude within 1e-5 relative, direction within 1e-4 radians modulo a full turn. NOT PROVEN on a device: that test has not run.
    Deferred: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_gradient` on a machine with a CUDA device -- this session has no GPU, so `DeviceMatchesCpu` skips

## 3. WP-003 The calibration command

Depends: 1.2
Covers: The calibration command measures the crossover
Touches: `libs/gpu/**`, `docs/BAZEL.md`

- [x] 3.1 Time the CPU and GPU paths over a list of sizes and return a calibration
  - Test: `libs/gpu/tests/test_calibrate.cpp::Calibrate` -- fails today because `gpu/calibrate.hpp` does not exist
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`
  - Validate: `bazel test //libs/gpu:test_calibrate`
  - Outcome: 2026-12-19: red: no `gpu/calibrate.hpp`; green: `test_calibrate` passes the `Calibrate` cases (stub timings become one operation per gradient with the crossover `find_crossover` gives, a request names its own gradients, a missing device throws before anything is timed, bad requests are refused). The real timer times `SwitchedGradient` in mode cpu and mode cuda from `process` to the last download, with two warm-up passes and the median of the repetitions; it is unrun without a GPU.
- [x] 3.2 Write the calibration with `lsfm_gpu_calibrate` to the file the policy reads
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateCommand` -- fails today because the command does not exist
  - Change: `libs/gpu/src/calibrate_main.cpp`, `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel build //libs/gpu:lsfm_gpu_calibrate`, `python3 -m tools.ci.targets run doc-check-cpp`
  - Outcome: 2026-12-19: red: no command; green: the `CalibrateCommand` cases pass (the file the policy reads, `--out` over the environment, no device writes no file, eight usage errors). `//libs/gpu:lsfm_gpu_calibrate` builds and, run here, prints `no usable CUDA device 0 to calibrate` and exits 1.

## 4. WP-004 Python and benchmark rows

Depends: 2.1
Covers: The switched gradient is available from Python
Touches: `libs/gpu/python/**`, `evaluation/performance/**`

- [x] 4.1 Expose `SwitchedGradient` and `calibrate_gradient` in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_gradient_cpu_mode` -- fails today because `le_gpu` has no gradient
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/gpu_binding.hpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `libs/gpu/python/BUILD.bazel`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
  - Outcome: 2026-12-19: red: `le_gpu` had no gradient; green: `//libs/gpu/python:test_le_gpu` passes, with the new cases (CPU mode against a NumPy 3x3 Sobel with a mirrored border, results that later images do not change, bad input and kind refused, `calibrate_gradient` raises without a device). The binding returns clones, because the CPU gradient reuses its buffers and a held array would change under the next image. `bindings-env`, `typecheck-py` (mypy strict, 138 files), `ruff check` and `ruff format` pass. Left to CI: the wheel build.
- [x] 4.2 Add benchmark rows for the switched gradient in each mode
  - Test: none -- a benchmark row has no assertion; the existing `evaluation/performance` build is its check
  - Change: `evaluation/performance/src/gpuGradient.cpp`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/README.md`
  - Validate: `bazel build //evaluation/performance/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //evaluation/performance/...`
  - Outcome: 2026-12-19: no test, as planned. Three rows (`Gradient Switched CPU`, `Cuda`, `Auto`) join the GPU gradient benchmark, inside the CUDA-only block like its siblings; `bazel build //evaluation/performance/...` and the same with `--//tools/bazel/features:cuda=true` (CUDA 12.6) pass. Not run: no GPU here, so no numbers; the README row says what they time.
