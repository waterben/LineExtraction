# Tasks

## 1. WP-001 The CPU path of the switched left-right descriptor

Depends: none
Covers: The switched left-right descriptor follows the backend policy; The CPU path is the CPU descriptor
Touches: `libs/gpu/**`, `libs/lfd/**`, `docs/internal/backlog.md`

- [x] 1.1 Compute descriptors on the CPU through `SwitchedLrDescriptor` and report the backend and the reason
  - Test: `libs/gpu/tests/test_switched_lr_descriptor.cpp::CpuPath` -- fails today because `gpu/lr_descriptor.hpp` does not exist
  - Change: `libs/lfd/BUILD.bazel`, `libs/lfd/README.md`, `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/lr_descriptor.hpp`, `libs/gpu/src/lr_descriptor.cpp`, `libs/gpu/src/line_reach.hpp`, `libs/gpu/src/line_reach.cpp`, `libs/gpu/src/lbd.cpp`, `libs/gpu/tests/test_switched_lr_descriptor.cpp`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/include/gpu/calibration.hpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_switched_lr_descriptor //libs/gpu:test_switched_lbd`, `bazel build //libs/lfd/...`, `python3 -m tools.ci.targets run lint-cpp`, `python3 -m tools.ci.targets run license-check`
  - Outcome: 2026-12-22: red: `bazel test //libs/gpu:test_switched_lr_descriptor` failed to build, `gpu/lr_descriptor.hpp` did not exist; green: the same command passes, 16 `CpuPath` cases, and so does `test_switched_lbd`, whose line check moved to `line_reach.cpp`. Both also pass with `--//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6` on a machine without a GPU. `bazel test //libs/gpu/... //libs/lfd/...` passes, 20 of 20 targets; `lint-cpp`, `format-check-cpp` and `license-check` pass through `python3 -m tools.ci.targets run <target>`, and `tools.cpp.doc_comments` on the changed public headers and `tools.cpp.api_docs` report nothing.

## 2. WP-002 The GPU path

Depends: WP-001
Covers: The GPU descriptors equal the CPU descriptors
Touches: `libs/gpu/**`, `libs/lfd/**`

- [x] 2.1 Give the rows of a line and the step from row sums to values a class of their own
  - Test: `libs/lfd/tests/test_grad_img_rows.cpp::GradImgRows` -- fails today because `lfd/detail/grad_img_rows.hpp` does not exist
  - Change: `libs/lfd/include/lfd/detail/grad_img_rows.hpp`, `libs/lfd/include/lfd/GenericDescriptor.hpp`, `libs/lfd/BUILD.bazel`, `libs/lfd/tests/test_grad_img_rows.cpp`
  - Validate: `bazel test //libs/lfd/... //libs/gpu:test_switched_lr_descriptor`
  - Outcome: 2026-12-22: red: `lfd/detail/grad_img_rows.hpp` did not exist; green: `bazel test //libs/lfd/... //libs/gpu:test_switched_lr_descriptor` passes, 7 `GradImgRows` cases, one of which compares 500 slanted lines value by value with the descriptor written out in the test. `FdcGenericLR` gives the same bytes before and after the move with `-c opt` in six configurations (`float` and `double`, `short` with `uchar` and floating-point images, four row layouts), each with 3000 lines and 36 combinations of offset, direction and step.
- [x] 2.2 Sum the rows on the device and return the CPU path's descriptors
  - Test: `libs/gpu/tests/test_switched_lr_descriptor.cpp::DeviceMatchesCpu` -- fails today because there is no CUDA path; skips without a device
  - Change: `libs/gpu/src/lr_kernel.hpp`, `libs/gpu/src/lr_kernel.cu`, `libs/gpu/src/host_image.hpp`, `libs/gpu/src/kernel_support.cuh`, `libs/gpu/src/lbd_kernel.hpp`, `libs/gpu/src/lbd_kernel.cu`, `libs/gpu/src/lr_descriptor.cpp`, `libs/gpu/include/gpu/lr_descriptor.hpp`, `libs/gpu/tests/test_switched_lr_descriptor.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_lr_descriptor //libs/gpu:test_switched_lbd`
  - Outcome: 2026-12-22: red: with the CUDA flags a build of the CPU path alone has no device path to run; it was written together with 1.1, so no failing run was recorded. green: `bazel test //libs/gpu/...` passes, and with the CUDA flags `//libs/gpu:all` compiles and passes, 14 of 14 targets; the cases that need a device skip on this machine without a GPU.
    2026-12-22: at f438ca2 on a GTX 1060 (CUDA 12.6), with a missing device a failure, `//evaluation/performance:test_cuda`, `//libs/gpu:all`, `//libs/lfd:test_grad_img_rows` and `//libs/lfd:test_lbd_bands` pass on Windows (17 of 17 targets) and Linux (18 of 18, with `//libs/gpu/python:test_le_gpu`). All 22 cases of `test_switched_lr_descriptor` run and pass on both, none skipped: `DeviceMatchesCpu` finds every value equal.

## 3. WP-003 Calibration and benchmark

Depends: WP-002
Covers: The calibration command measures the left-right descriptor
Touches: `libs/gpu/**`, `docs/BAZEL.md`, `evaluation/performance/**`

- [x] 3.1 Time the left-right descriptor and write its crossover with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateLrDescriptor` -- fails today because the calibration has no such operation
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/apps/gpu_calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:lsfm_gpu_calibrate`
  - Outcome: 2026-12-22: red: `bazel test //libs/gpu:test_calibrate` would not build, `CalibrationHost` had no member `time_lr`; green: the same command passes, 7 `CalibrateLrDescriptor` cases among it, and the command builds. `random_gradient` was split off the LBD timer, whose images stay the same.
- [x] 3.2 Add a Google Benchmark of the left-right descriptor in each mode
  - Test: none -- a benchmark row has no assertion; building and listing it is its check
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/benchmarks/bench_lr_descriptor.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`, `evaluation/performance/README.md`, `evaluation/performance/calibration/oxygen-gtx1060-lr.json`
  - Validate: `bazel build //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`
  - Outcome: 2026-12-22: both builds pass and `bench_lr_descriptor` lists its 9 rows. On a GTX 1060 (Linux, CUDA 12.6, `-c opt`) at f438ca2 it and `lsfm_gpu_calibrate` exit 0: 1000, 4000 and 10000 lines take 6.87, 27.4 and 71.0 ms on the CPU and 1.54, 2.86 and 5.25 ms on the GPU; the crossover is 97132 sampled positions, 250 lines.

## 4. WP-004 Python

Depends: WP-001
Covers: The switched left-right descriptor is available from Python
Touches: `libs/gpu/python/**`, `docs/BAZEL.md`, `README.md`

- [x] 4.1 Expose `SwitchedLrDescriptor` in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_lr_descriptor_cpu_mode` -- fails today because `le_gpu` has no such class
  - Change: `libs/gpu/python/BUILD.bazel`, `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `docs/BAZEL.md`, `README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
  - Outcome: 2026-12-22: red: `le_gpu` had no attribute `SwitchedLrDescriptor`; green: `bazel test //libs/gpu/python/...` passes, 7 `test_switched_lr_descriptor_*` cases, which compare with `le_lfd.FdcGenericLR` value by value; `typecheck-py` and ruff pass.
