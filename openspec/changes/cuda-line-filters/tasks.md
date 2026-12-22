# Tasks

## 1. WP-001 The CPU path of the switched line filters

Depends: none
Covers: The switched line filters follow the backend policy; The CPU path gives the pairs of the CPU filters
Touches: `libs/gpu/**`, `libs/lfd/**`, `docs/internal/backlog.md`

- [ ] 1.1 Give the candidate pairs of both filters on the CPU and report the backend and the reason
  - Test: `libs/gpu/tests/test_switched_line_filter.cpp::CpuPath` -- fails today because `gpu/line_filter.hpp` does not exist
  - Change: `libs/lfd/BUILD.bazel`, `libs/lfd/README.md`, `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/line_filter.hpp`, `libs/gpu/src/line_filter.cpp`, `libs/gpu/tests/test_switched_line_filter.cpp`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/include/gpu/calibration.hpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_switched_line_filter`, `bazel build //libs/lfd/...`, `python3 -m tools.ci.targets run lint-cpp`, `python3 -m tools.ci.targets run license-check`

## 2. WP-002 The GPU path

Depends: WP-001
Covers: The GPU pairs equal the CPU pairs
Touches: `libs/gpu/**`

- [ ] 2.1 Test the pairs on the device and return the CPU path's list
  - Test: `libs/gpu/tests/test_switched_line_filter.cpp::DeviceMatchesCpu` -- fails today because there is no CUDA path; skips without a device
  - Change: `libs/gpu/src/pair_kernel.hpp`, `libs/gpu/src/pair_kernel.cu`, `libs/gpu/src/pair_test.hpp`, `libs/gpu/src/kernel_support.cuh`, `libs/gpu/src/line_filter.cpp`, `libs/gpu/include/gpu/line_filter.hpp`, `libs/gpu/tests/test_switched_line_filter.cpp`, `libs/gpu/tests/test_pair_test.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_line_filter`

## 3. WP-003 Calibration and benchmark

Depends: WP-002
Covers: The calibration command measures the line filters
Touches: `libs/gpu/**`, `docs/BAZEL.md`, `evaluation/performance/**`

- [ ] 3.1 Time both filters and write their crossovers with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateLineFilters` -- fails today because the calibration has no such operations
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/apps/gpu_calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:lsfm_gpu_calibrate`
- [ ] 3.2 Add a Google Benchmark of both filters in each mode
  - Test: none -- a benchmark row has no assertion; building and listing it is its check
  - Change: `libs/gpu/benchmarks/bench_line_filter.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`, `evaluation/performance/README.md`, `evaluation/performance/calibration/oxygen-gtx1060-filters.json`
  - Validate: `bazel build //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`

## 4. WP-004 Python

Depends: WP-001
Covers: The switched line filters are available from Python
Touches: `libs/gpu/python/**`, `docs/BAZEL.md`, `README.md`

- [ ] 4.1 Expose both filters in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_stereo_line_filter_cpu_mode` -- fails today because `le_gpu` has no such class
  - Change: `libs/gpu/python/BUILD.bazel`, `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `docs/BAZEL.md`, `README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
