# Tasks

## 1. WP-001 The CPU path of the switched left-right descriptor

Depends: none
Covers: The switched left-right descriptor follows the backend policy; The CPU path is the CPU descriptor
Touches: `libs/gpu/**`, `libs/lfd/**`, `docs/internal/backlog.md`

- [ ] 1.1 Compute descriptors on the CPU through `SwitchedLrDescriptor` and report the backend and the reason
  - Test: `libs/gpu/tests/test_switched_lr_descriptor.cpp::CpuPath` -- fails today because `gpu/lr_descriptor.hpp` does not exist
  - Change: `libs/lfd/BUILD.bazel`, `libs/lfd/README.md`, `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/lr_descriptor.hpp`, `libs/gpu/src/lr_descriptor.cpp`, `libs/gpu/src/line_reach.hpp`, `libs/gpu/src/lbd.cpp`, `libs/gpu/tests/test_switched_lr_descriptor.cpp`, `libs/gpu/include/gpu/backend.hpp`, `libs/gpu/include/gpu/calibration.hpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_switched_lr_descriptor //libs/gpu:test_switched_lbd`, `bazel build //libs/lfd/...`, `python3 -m tools.ci.targets run lint-cpp`, `python3 -m tools.ci.targets run license-check`

## 2. WP-002 The GPU path

Depends: WP-001
Covers: The GPU descriptors equal the CPU descriptors
Touches: `libs/gpu/**`, `libs/lfd/**`

- [ ] 2.1 Give the rows of a line and the step from row sums to values a class of their own
  - Test: `libs/lfd/tests/test_grad_img_rows.cpp::GradImgRows` -- fails today because `lfd/detail/grad_img_rows.hpp` does not exist
  - Change: `libs/lfd/include/lfd/detail/grad_img_rows.hpp`, `libs/lfd/include/lfd/GenericDescriptor.hpp`, `libs/lfd/BUILD.bazel`, `libs/lfd/tests/test_grad_img_rows.cpp`
  - Validate: `bazel test //libs/lfd/... //libs/gpu:test_switched_lr_descriptor`
- [ ] 2.2 Sum the rows on the device and return the CPU path's descriptors
  - Test: `libs/gpu/tests/test_switched_lr_descriptor.cpp::DeviceMatchesCpu` -- fails today because there is no CUDA path; skips without a device
  - Change: `libs/gpu/src/lr_kernel.hpp`, `libs/gpu/src/lr_kernel.cu`, `libs/gpu/src/host_image.hpp`, `libs/gpu/src/kernel_support.cuh`, `libs/gpu/src/lbd_kernel.hpp`, `libs/gpu/src/lbd_kernel.cu`, `libs/gpu/src/lr_descriptor.cpp`, `libs/gpu/include/gpu/lr_descriptor.hpp`, `libs/gpu/tests/test_switched_lr_descriptor.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_lr_descriptor //libs/gpu:test_switched_lbd`

## 3. WP-003 Calibration and benchmark

Depends: WP-002
Covers: The calibration command measures the left-right descriptor
Touches: `libs/gpu/**`, `docs/BAZEL.md`, `evaluation/performance/**`

- [ ] 3.1 Time the left-right descriptor and write its crossover with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateLrDescriptor` -- fails today because the calibration has no such operation
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/apps/gpu_calibrate.cpp`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:lsfm_gpu_calibrate`
- [ ] 3.2 Add a Google Benchmark of the left-right descriptor in each mode
  - Test: none -- a benchmark row has no assertion; building and listing it is its check
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/benchmarks/bench_lr_descriptor.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel build //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`

## 4. WP-004 Python

Depends: WP-001
Covers: The switched left-right descriptor is available from Python
Touches: `libs/gpu/python/**`, `docs/BAZEL.md`, `README.md`

- [ ] 4.1 Expose `SwitchedLrDescriptor` in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_lr_descriptor_cpu_mode` -- fails today because `le_gpu` has no such class
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `docs/BAZEL.md`, `README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
