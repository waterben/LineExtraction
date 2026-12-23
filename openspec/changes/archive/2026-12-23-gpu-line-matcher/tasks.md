# Tasks

## 1. WP-001 Faster line filters and a threshold of their own

Depends: none
Covers: An operation can have a default threshold of its own; The switched line filters follow the backend policy

- [x] 1.1 Give an operation a default threshold of its own, and the line filters one
  - Test: `libs/gpu/tests/test_backend.cpp::AnOperationsOwnThreshold`, `libs/gpu/tests/test_switched_line_filter.cpp::FewLinesStayOnTheCpuWithoutACalibration` -- fails today because there is no `default_min_pixels` and 300 lines per side choose CUDA
  - Change: `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/include/gpu/calibration.hpp`, `libs/gpu/src/backend.cpp`, `libs/gpu/tests/test_backend.cpp`, `libs/gpu/tests/test_switched_line_filter.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu:test_backend //libs/gpu:test_switched_line_filter`
  - Outcome: both cases pass; the matchers' rows are part of the table and of the first case
- [x] 1.2 Split the second lines among the threads and test every pair once
  - Test: `libs/gpu/tests/test_switched_line_filter.cpp::StereoDeviceMatchesCpu`, `MotionDeviceMatchesCpu` -- will pass on arrival, since the result does not change; skipped here, on a device leaving the last lines of a tile out makes them fail
  - Change: `libs/gpu/src/pair_kernel.cu`, `libs/gpu/src/pair_kernel.hpp`, `libs/gpu/src/pair_tiles.cuh`, `libs/gpu/src/line_filter.cpp`, `libs/gpu/src/switched_call.hpp`, `libs/gpu/src/cpu_pairs.hpp`, `libs/gpu/src/cpu_pairs.cpp`, `libs/gpu/tests/test_switched_line_filter.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_line_filter`
  - Outcome: the CUDA build compiles; the device cases skip without a device

## 2. WP-002 The matchers on the CPU

Depends: WP-001
Covers: The switched line matchers follow the backend policy; The matches are those of the CPU matchers

- [x] 2.1 Match the lines of two views with a switched stereo and a switched motion matcher
  - Test: `libs/gpu/tests/test_switched_line_matcher.cpp::CpuPath` -- fails today because `gpu/line_matcher.hpp` does not exist
  - Change: `libs/gpu/include/gpu/line_matcher.hpp`, `libs/gpu/include/gpu/detail/line_matches.hpp`, `libs/gpu/src/line_matcher.cpp`, `libs/gpu/src/backend.cpp`, `libs/gpu/src/lr_inputs.hpp`, `libs/gpu/src/lr_inputs.cpp`, `libs/gpu/src/lr_kernel.hpp`, `libs/gpu/src/lr_descriptor.cpp`, `libs/lfd/include/lfd/detail/grad_img_rows.hpp`, `libs/lfd/include/lfd/StereoLineMatcher.hpp`, `libs/lfd/BUILD.bazel`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_switched_line_matcher.cpp`, `libs/gpu/README.md`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/gpu:test_switched_line_matcher //libs/gpu:test_switched_lr_descriptor //libs/gpu:test_switched_line_filter`
  - Outcome: the CPU cases pass, and `bench_line_matcher` shows the CPU path as fast as `StereoLineMatcher` and `MotionLineMatcher`. The comparison needs both from a target without ARPACK, hence `lib_lfd_matchers`

## 3. WP-003 The matchers on the device

Depends: WP-002
Covers: The GPU matches equal the CPU matches

- [x] 3.1 Run the four stages on the device without a copy in between
  - Test: `libs/gpu/tests/test_switched_line_matcher.cpp::DevicePath` -- fails today because there is no device path; skips without a device
  - Change: `libs/gpu/src/match_kernel.cu`, `libs/gpu/src/match_kernel.hpp`, `libs/gpu/src/lr_kernel.cu`, `libs/gpu/src/lr_kernel.hpp`, `libs/gpu/src/line_matcher.cpp`, `libs/gpu/tests/test_switched_line_matcher.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_line_matcher //libs/gpu:test_switched_lr_descriptor`
  - Outcome: the CUDA build compiles; the device cases skip without a device

## 4. WP-004 Calibration, benchmark and Python

Depends: WP-002
Covers: The calibration command measures the line matchers; The switched line matchers are available from Python

- [x] 4.1 Time both matchers and write their crossovers with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateLineMatchers` -- fails today because the calibration has no such operations
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/apps/gpu_calibrate.cpp`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/benchmarks/bench_line_matcher.cpp`, `libs/gpu/benchmarks/bench_line_filter.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:all`
  - Outcome: the cases pass on the CPU, and both benchmarks run there
- [x] 4.2 Expose both matchers in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_stereo_line_matcher_cpu_mode` -- fails today because `le_gpu` has no such class
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `docs/BAZEL.md`, `README.md`
  - Validate: `bazel test //libs/gpu/python/...`
  - Outcome: `test_le_gpu` passes on the CPU

## 5. WP-005 Measurements on a device

Depends: WP-003, WP-004
Covers: An operation can have a default threshold of its own

- [x] 5.1 Run the device cases on a GTX 1060, on Linux and on Windows
  - Test: none -- records the run of the device cases, which no CI job of this repository has
  - Change: `openspec/changes/gpu-line-matcher/tasks.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --test_env=LSFM_REQUIRE_CUDA_DEVICE=1 //evaluation/performance:test_cuda //libs/gpu:all`
  - Outcome: at 10cd872 on a GTX 1060 with CUDA 12.6, 21 of 21 targets pass on Linux and on Windows (405 cases pass; the one skipped is for a machine without a device). Every device case of the matchers and filters ran
- [x] 5.2 Set the default thresholds from the times on the GTX 1060 and record them
  - Test: none -- the thresholds are measured values; the cases of 1.1 hold with any of them
  - Change: `libs/gpu/src/backend.cpp`, `evaluation/performance/README.md`, `evaluation/performance/calibration/oxygen-gtx1060-matchers.json`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_backend //libs/gpu:test_switched_line_filter`
  - Outcome: line pairs from which `auto` takes the GPU: `filter.stereo` 250000, `filter.motion`, `match.stereo` and `match.motion` 62500. The filters' calibration file is measured again, since the pair kernel changed
