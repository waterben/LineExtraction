# Tasks

## 1. WP-001 The detector class

Depends: none
Covers: The line chain detector follows the backend policy; The line chain detector is a line segment detector with the settings of `LsdCC`; The device finds the segments of the CPU
Touches: `libs/gpu/**`, `docs/**`, `evaluation/performance/**`

- [x] 1.1 Detect line segments through `LsdChains` on the backend the policy chooses
  - Test: `libs/gpu/tests/test_lsd_chains.cpp` -- fails today because `gpu/lsd_chains.hpp` does not exist; its device cases skip without a device
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/lsd_chains.hpp`, `libs/gpu/include/gpu/detail/chain_switch.hpp`, `libs/gpu/include/gpu/detail/chain_types.hpp`, `libs/gpu/include/gpu/detail/line_chains.hpp`, `libs/gpu/include/gpu/detail/device_line_chains.hpp`, `libs/gpu/src/chain_switch.cpp`, `libs/gpu/tests/test_lsd_chains.cpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`, `docs/adr/0100-link-edge-pixels-in-parallel.md`, `evaluation/performance/README.md`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/tools/compare_line_chains.cpp`
  - Validate: `bazel test //libs/gpu:test_lsd_chains //libs/gpu:test_line_chains`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_lsd_chains`, `python3 -m tools.ci.targets run lint-cpp`, `python3 -m tools.ci.targets run license-check`
  - Outcome: the test could not be built before, since the header did not exist. Now 13 CPU cases pass and the device cases skip for want of a device; the CUDA build compiles and passes the same way, and both `tools.ci.targets` checks pass

## 2. WP-002 Calibration and benchmarks

Depends: WP-001
Covers: The calibration command measures the line chain detector
Touches: `libs/gpu/**`, `docs/BAZEL.md`, `evaluation/performance/**`

- [x] 2.1 Time the detector and write its crossover with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateLsdChains` -- fails today because the calibration has no such operation
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/include/gpu/detail/stroke_image.hpp`, `libs/gpu/src/stroke_image.cpp`, `libs/gpu/apps/gpu_calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:lsfm_gpu_calibrate`
  - Outcome: `CalibrateLsdChains` failed before, since the operation did not exist; it passes now, and the command builds
- [x] 2.2 Add the benchmark rows and the times on the GTX 1060
  - Test: none -- a benchmark row has no assertion; building and listing it is its check
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/benchmarks/bench_lsd_chains.cpp`, `evaluation/performance/src/lsd.cpp`, `evaluation/performance/README.md`, `evaluation/performance/calibration/oxygen-gtx1060-lsd-chains.json`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel build //libs/gpu/... //evaluation/performance:eval_performance`
  - Outcome: the command passed. On oxygen (GTX 1060) the GPU takes 7.75 ms at 1920x1080 on Linux and 6.35 on Windows, `LsdCC` 58.0 and 52.5. A first calibration put the crossover at 1920x1080 because its image had no noise and the CPU form took less than a third of the time; with the benchmark's noise two runs put it at 640x480. The device cases of 1.1 and 2.1 and the Python tests of 3.1 pass there at 947c88b: 330 C++ cases on Linux and on Windows, 88 Python cases on Linux

## 3. WP-003 Python

Depends: WP-001
Covers: The line chain detector is available from Python
Touches: `libs/gpu/python/**`, `README.md`, `docs/BAZEL.md`

- [x] 3.1 Expose `LsdChains` in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_lsd_chains_cpu_mode` -- fails today because `le_gpu` has no such class
  - Change: `libs/gpu/python/BUILD.bazel`, `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
  - Outcome: the test failed before, since `le_gpu` had no such class; `//libs/gpu/python/...` and the type check pass now
