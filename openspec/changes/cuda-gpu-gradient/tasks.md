# Tasks

## 1. WP-001 The kernels and the CPU path of the switched gradient

Depends: none
Covers: The derivative classes expose their kernels; The switched gradient follows the backend policy
Touches: `libs/imgproc/**`, `libs/gpu/**`

- [ ] 1.1 Return the two separable kernels of the Sobel, Scharr and Gaussian derivatives
  - Test: `libs/imgproc/tests/test_derivative.cpp::KernelAccessors` -- fails today because the derivative classes have no kernel accessors
  - Change: `libs/imgproc/include/imgproc/derivative.hpp`, `libs/imgproc/tests/test_derivative.cpp`
  - Validate: `bazel test //libs/imgproc:test_derivative`, `python3 -m tools.ci.targets run doc-check-cpp`
- [ ] 1.2 Run the CPU gradient through `SwitchedGradient` and report the backend and the reason
  - Test: `libs/gpu/tests/test_switched_gradient.cpp::CpuPath` -- fails today because `gpu/gradient.hpp` does not exist
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/gradient.hpp`, `libs/gpu/src/gradient.cpp`, `libs/gpu/tests/test_switched_gradient.cpp`
  - Validate: `bazel test //libs/gpu:test_switched_gradient`, `python3 -m tools.ci.targets run lint-cpp`
- [ ] 1.3 Keep a Gaussian derivative with more than 31 taps on the CPU in every mode
  - Test: `libs/gpu/tests/test_switched_gradient.cpp::LargeKernelStaysOnCpu` -- fails today because the gradient has no such rule
  - Change: `libs/gpu/src/gradient.cpp`, `libs/gpu/include/gpu/gradient.hpp`, `libs/gpu/tests/test_switched_gradient.cpp`
  - Validate: `bazel test //libs/gpu:test_switched_gradient`

## 2. WP-002 The GPU path

Depends: 1.2
Covers: The GPU gradient equals the CPU gradient
Touches: `libs/gpu/**`

- [ ] 2.1 Filter on the GPU with the CPU kernels and compute magnitude and direction there
  - Test: `libs/gpu/tests/test_switched_gradient.cpp::DeviceMatchesCpu` -- fails today because the CUDA path does not exist; skips without a device
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/src/gradient_cuda.cpp`, `libs/gpu/src/gradient.cpp`, `libs/gpu/tests/test_switched_gradient.cpp`
  - Validate: `bazel test //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_gradient`

## 3. WP-003 The calibration command

Depends: 1.2
Covers: The calibration command measures the crossover
Touches: `libs/gpu/**`, `docs/BAZEL.md`

- [ ] 3.1 Time the CPU and GPU paths over a list of sizes and return a calibration
  - Test: `libs/gpu/tests/test_calibrate.cpp::Calibrate` -- fails today because `gpu/calibrate.hpp` does not exist
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`
  - Validate: `bazel test //libs/gpu:test_calibrate`
- [ ] 3.2 Write the calibration with `lsfm_gpu_calibrate` to the file the policy reads
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateCommand` -- fails today because the command does not exist
  - Change: `libs/gpu/src/calibrate_main.cpp`, `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel build //libs/gpu:lsfm_gpu_calibrate`, `python3 -m tools.ci.targets run doc-check-cpp`

## 4. WP-004 Python and benchmark rows

Depends: 2.1
Covers: The switched gradient is available from Python
Touches: `libs/gpu/python/**`, `evaluation/performance/**`

- [ ] 4.1 Expose `SwitchedGradient` and `calibrate_gradient` in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_gradient_cpu_mode` -- fails today because `le_gpu` has no gradient
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/gpu_binding.hpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `libs/gpu/python/BUILD.bazel`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
- [ ] 4.2 Add benchmark rows for the switched gradient in each mode
  - Test: none -- a benchmark row has no assertion; the existing `evaluation/performance` build is its check
  - Change: `evaluation/performance/src/gpuGradient.cpp`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/README.md`
  - Validate: `bazel build //evaluation/performance/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //evaluation/performance/...`
