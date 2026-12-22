# Tasks

## 1. WP-001 The CPU path of the switched line filters

Depends: none
Covers: The switched line filters follow the backend policy; The CPU path gives the pairs of the CPU filters
Touches: `libs/gpu/**`, `libs/lfd/**`, `docs/internal/backlog.md`

- [x] 1.1 Give the candidate pairs of both filters on the CPU and report the backend and the reason
  - Test: `libs/gpu/tests/test_switched_line_filter.cpp::CpuPath` -- fails today because `gpu/line_filter.hpp` does not exist
  - Change: `libs/lfd/BUILD.bazel`, `libs/lfd/README.md`, `libs/lfd/include/lfd/detail/grad_img_rows.hpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/line_filter.hpp`, `libs/gpu/include/gpu/detail/line_pairs.hpp`, `libs/gpu/include/gpu/detail/line_pair_inputs.hpp`, `libs/gpu/src/line_pairs.cpp`, `libs/gpu/src/line_filter.cpp`, `libs/gpu/src/line_reach.hpp`, `libs/gpu/src/line_reach.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/tests/test_switched_line_filter.cpp`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/include/gpu/calibration.hpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_switched_line_filter`, `bazel build //libs/lfd/...`, `python3 -m tools.ci.targets run lint-cpp`, `python3 -m tools.ci.targets run license-check`
  - Outcome: 2026-12-22: red: `gpu/line_filter.hpp` did not exist, so the test did not build; green: `bazel test //libs/gpu:test_switched_line_filter` passes, 13 `CpuPath` cases, also with `--//tools/bazel/features:cuda=true` on this machine without a GPU. `//libs/lfd/...` builds. Found on the way: `MotionLineFilter::create` stops or throws for a few lines inside the image, which the switched filter refuses by name; the backlog has it.

## 2. WP-002 The GPU path

Depends: WP-001
Covers: The GPU pairs equal the CPU pairs
Touches: `libs/gpu/**`

- [x] 2.1 Test the pairs on the device and return the CPU path's list
  - Test: `libs/gpu/tests/test_switched_line_filter.cpp::DeviceMatchesCpu` -- fails today because there is no CUDA path; skips without a device
  - Change: `libs/gpu/src/pair_kernel.hpp`, `libs/gpu/src/pair_kernel.cu`, `libs/gpu/src/kernel_support.cuh`, `libs/gpu/src/line_filter.cpp`, `libs/gpu/include/gpu/line_filter.hpp`, `libs/gpu/tests/test_switched_line_filter.cpp`, `libs/gpu/tests/test_line_pairs.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu:test_line_pairs`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_line_filter`
  - Outcome: 2026-12-22: red: `is_pair` and its inputs did not exist; green: `bazel test //libs/gpu:test_line_pairs` passes, which runs the device's test of a pair on the host over 500 to 1000 lines on a raster and on the edges of the direction bins and finds the pairs of `lib_lfd` for 12 stereo and 18 motion settings. With the CUDA flags `//libs/gpu:all` compiles and passes, 16 of 16 targets; the cases that need a device skip here. On a GTX 1060 with CUDA 12.6 at 4820603, with `--test_env=LSFM_REQUIRE_CUDA_DEVICE=1 --cache_test_results=no`, `//evaluation/performance:test_cuda //libs/gpu:all //libs/lfd:test_grad_img_rows //libs/lfd:test_lbd_bands` pass, 20 of 20 targets on Windows, and 21 of 21 on Linux with `//libs/gpu/python:test_le_gpu`; all 19 cases of `test_switched_line_filter` run on both, `StereoDeviceMatchesCpu` and `MotionDeviceMatchesCpu` included, and none skips.

## 3. WP-003 Calibration and benchmark

Depends: WP-002
Covers: The calibration command measures the line filters
Touches: `libs/gpu/**`, `docs/BAZEL.md`, `evaluation/performance/**`

- [x] 3.1 Time both filters and write their crossovers with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateLineFilters` -- fails today because the calibration has no such operations
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/apps/gpu_calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:lsfm_gpu_calibrate`
  - Outcome: 2026-12-22: red: `calibrate.hpp` had no timer for a line filter, so the cases did not build; green: `bazel test //libs/gpu:test_calibrate` passes with 6 `CalibrateLineFilters` cases. On a GTX 1060 at 4820603 `lsfm_gpu_calibrate` wrote `filter.motion` with a crossover of 1000000 pairs and `filter.stereo` with 16000000 next to the other ten operations.
- [x] 3.2 Add a Google Benchmark of both filters in each mode
  - Test: none -- a benchmark row has no assertion; building and listing it is its check
  - Change: `libs/gpu/benchmarks/bench_line_filter.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`, `evaluation/performance/README.md`, `evaluation/performance/calibration/oxygen-gtx1060-filters.json`
  - Validate: `bazel build //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`
  - Outcome: 2026-12-22: `bench_line_filter` builds and lists 18 rows; the `cpu` and `auto` rows run here, the `cuda` rows say that there is no device. With the CUDA flags `//libs/gpu:all` builds and passes, 16 of 16 targets. On a GTX 1060 at 4820603 all rows run: at 10000 lines per side stereo takes 101 ms on the CPU and 18.1 ms on the GPU, motion 38.2 and 10.2 ms; at 1000 the stereo filter is faster on the CPU. Table and calibration are in `evaluation/performance/`.

## 4. WP-004 Python

Depends: WP-001
Covers: The switched line filters are available from Python
Touches: `libs/gpu/python/**`, `docs/BAZEL.md`, `README.md`

- [x] 4.1 Expose both filters in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_stereo_line_filter_cpu_mode` -- fails today because `le_gpu` has no such class
  - Change: `libs/gpu/python/BUILD.bazel`, `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `docs/BAZEL.md`, `README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
  - Outcome: 2026-12-22: red: `le_gpu` had no line filter; green: `bazel test //libs/gpu/python/...` passes with 4 new cases, and `typecheck-py` and ruff report nothing.
