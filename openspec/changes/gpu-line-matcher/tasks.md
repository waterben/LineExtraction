# Tasks

## 1. WP-001 Faster line filters and a threshold of their own

Depends: none
Covers: An operation can have a default threshold of its own; The switched line filters follow the backend policy

- [ ] 1.1 Let an operation name its default threshold, and give the line filters one
  - Test: `libs/gpu/tests/test_backend.cpp::AnOperationsOwnThreshold`, `libs/gpu/tests/test_switched_line_filter.cpp::FewLinesStayOnTheCpuWithoutACalibration` -- fails today because `Workload` has no such member and 300 lines per side choose CUDA
  - Change: `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/src/backend.cpp`, `libs/gpu/include/gpu/line_filter.hpp`, `libs/gpu/src/line_filter.cpp`, `libs/gpu/src/switched_call.hpp`, `libs/gpu/tests/test_backend.cpp`, `libs/gpu/tests/test_switched_line_filter.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu:test_backend //libs/gpu:test_switched_line_filter`
- [ ] 1.2 Split the second lines among the threads and test every pair once
  - Test: `libs/gpu/tests/test_switched_line_filter.cpp::StereoDeviceMatchesCpu`, `MotionDeviceMatchesCpu` -- will pass on arrival, since the result does not change; skipped here, on a device leaving the last lines of a tile out makes them fail
  - Change: `libs/gpu/src/pair_kernel.cu`, `libs/gpu/src/pair_kernel.hpp`, `libs/gpu/src/pair_tiles.cuh`, `libs/gpu/src/line_filter.cpp`, `libs/gpu/tests/test_switched_line_filter.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_line_filter`

## 2. WP-002 The matchers on the CPU

Depends: WP-001
Covers: The switched line matchers follow the backend policy; The matches are those of the CPU matchers

- [ ] 2.1 Match the lines of two views with a switched stereo and a switched motion matcher
  - Test: `libs/gpu/tests/test_switched_line_matcher.cpp::CpuPath` -- fails today because `gpu/line_matcher.hpp` does not exist
  - Change: `libs/gpu/include/gpu/line_matcher.hpp`, `libs/gpu/include/gpu/detail/line_matches.hpp`, `libs/gpu/src/line_matcher.cpp`, `libs/gpu/src/line_matches.cpp`, `libs/gpu/src/cpu_pairs.hpp`, `libs/gpu/src/lr_inputs.hpp`, `libs/gpu/src/lr_inputs.cpp`, `libs/gpu/src/lr_descriptor.cpp`, `libs/gpu/src/line_filter.cpp`, `libs/gpu/tests/test_switched_line_matcher.cpp`, `libs/gpu/README.md`, `libs/lfd/README.md`
  - Validate: `bazel test //libs/gpu:test_switched_line_matcher //libs/gpu:test_switched_lr_descriptor //libs/gpu:test_switched_line_filter`

## 3. WP-003 The matchers on the device

Depends: WP-002
Covers: The GPU matches equal the CPU matches

- [ ] 3.1 Run the four stages on the device without a copy in between
  - Test: `libs/gpu/tests/test_switched_line_matcher.cpp::DevicePath` -- fails today because there is no device path; skips without a device
  - Change: `libs/gpu/src/match_kernel.cu`, `libs/gpu/src/match_kernel.hpp`, `libs/gpu/src/lr_kernel.cu`, `libs/gpu/src/lr_kernel.hpp`, `libs/lfd/include/lfd/detail/grad_img_rows.hpp`, `libs/gpu/src/line_matcher.cpp`, `libs/gpu/tests/test_switched_line_matcher.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_line_matcher //libs/gpu:test_switched_lr_descriptor`

## 4. WP-004 Calibration, benchmark and Python

Depends: WP-002
Covers: The calibration command measures the line matchers; The switched line matchers are available from Python

- [ ] 4.1 Time both matchers and write their crossovers with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateLineMatchers` -- fails today because the calibration has no such operations
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/apps/gpu_calibrate.cpp`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/benchmarks/bench_line_matcher.cpp`, `libs/gpu/benchmarks/bench_line_filter.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:all`
- [ ] 4.2 Expose both matchers in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_stereo_line_matcher_cpu_mode` -- fails today because `le_gpu` has no such class
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `docs/BAZEL.md`, `README.md`
  - Validate: `bazel test //libs/gpu/python/...`

## 5. WP-005 Measurements on a device

Depends: WP-003, WP-004
Covers: An operation can have a default threshold of its own

- [ ] 5.1 Run the device cases on a GTX 1060, on Linux and on Windows
  - Test: none -- records the run of the device cases, which no CI job of this repository has
  - Change: `openspec/changes/gpu-line-matcher/tasks.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --test_env=LSFM_REQUIRE_CUDA_DEVICE=1 //evaluation/performance:test_cuda //libs/gpu:all`
- [ ] 5.2 Set the default thresholds from the times on the GTX 1060 and record them
  - Test: none -- the thresholds are measured values; the cases of 1.1 hold with any of them
  - Change: `libs/gpu/src/line_filter.cpp`, `libs/gpu/src/line_matcher.cpp`, `evaluation/performance/README.md`, `evaluation/performance/calibration/oxygen-gtx1060-matchers.json`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_switched_line_filter //libs/gpu:test_switched_line_matcher`
