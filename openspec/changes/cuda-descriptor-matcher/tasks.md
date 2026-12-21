# Tasks

## 1. WP-001 The CPU path of the switched matcher

Depends: none
Covers: The switched matcher follows the backend policy; The CPU path is the CPU matcher
Touches: `libs/gpu/**`

- [ ] 1.1 Match on the CPU through `SwitchedMatcher` and report the backend and the reason
  - Test: `libs/gpu/tests/test_switched_matcher.cpp::CpuPath` -- fails today because `gpu/matcher.hpp` does not exist
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/matcher.hpp`, `libs/gpu/src/matcher.cpp`, `libs/gpu/tests/test_switched_matcher.cpp`
  - Validate: `bazel test //libs/gpu:test_switched_matcher`, `python3 -m tools.ci.targets run lint-cpp`

## 2. WP-002 The GPU path

Depends: WP-001
Covers: The GPU matches equal the CPU matches
Touches: `tools/bazel/registry/modules/opencv_contrib/**`, `MODULE.bazel.lock`, `libs/gpu/**`, `docs/BAZEL.md`, `tools/bazel/features/README.md`

- [ ] 2.1 Build `cudawarping` and `cudafeatures2d` with the CUDA flag
  - Test: none -- a build rule has no assertion; the CUDA build of the target is its check
  - Change: `tools/bazel/registry/modules/opencv_contrib/4.12.0/overlay/BUILD.bazel`, `tools/bazel/registry/modules/opencv_contrib/4.12.0/source.json`, `tools/bazel/registry/modules/opencv_contrib/4.12.0/MODULE.bazel`, `MODULE.bazel.lock`, `docs/BAZEL.md`, `tools/bazel/features/README.md`
  - Validate: `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 @opencv_contrib//:cudafeatures2d`
- [ ] 2.2 Match on the device and return the CPU path's distances
  - Test: `libs/gpu/tests/test_switched_matcher.cpp::DeviceMatchesCpu` -- fails today because there is no CUDA path; skips without a device
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/src/device_matcher.hpp`, `libs/gpu/src/matcher_cuda.cpp`, `libs/gpu/src/matcher.cpp`, `libs/gpu/tests/test_switched_matcher.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_matcher`

## 3. WP-003 Calibration and benchmark

Depends: WP-002
Covers: The calibration command measures matching
Touches: `libs/gpu/**`

- [ ] 3.1 Time matching and write its crossover with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateMatching` -- fails today because the calibration has no matching operation
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:lsfm_gpu_calibrate`
- [ ] 3.2 Add a Google Benchmark of the matcher in each mode
  - Test: none -- a benchmark row has no assertion; building and listing it is its check
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/benchmarks/bench_matcher.cpp`, `libs/gpu/README.md`
  - Validate: `bazel build //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`

## 4. WP-004 Python

Depends: WP-001
Covers: The switched matcher is available from Python
Touches: `libs/gpu/python/**`

- [ ] 4.1 Expose `SwitchedMatcher` in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_matcher_cpu_mode` -- fails today because `le_gpu` has no matcher
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
