# Tasks

## 1. WP-001 A GPU test fails without a device when the job requires one

Depends: none
Covers: A GPU test that finds no device fails on a runner that requires one
Touches: `libs/gpu/tests/**`, `evaluation/performance/tests/**`

- [ ] 1.1 Fail the two `libs/gpu` device tests without a device when `LSFM_REQUIRE_CUDA_DEVICE` is set
  - Test: `libs/gpu/tests/test_switched_gradient.cpp::DeviceMatchesCpu` and `libs/gpu/tests/test_cuda_device.cpp::ADeviceHasANameAndACapability` -- fail today, with the variable set on a machine without a device, because they skip and a skip passes
  - Change: `libs/gpu/tests/test_switched_gradient.cpp`, `libs/gpu/tests/test_cuda_device.cpp`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_gradient //libs/gpu:test_cuda_device`, `python3 -m tools.ci.targets run format-check-cpp`
- [ ] 1.2 Fail `test_cuda`'s fixture without a device when `LSFM_REQUIRE_CUDA_DEVICE` is set
  - Test: `evaluation/performance/tests/test_cuda.cpp::CudaTest` -- fails today, with the variable set on a machine without a device, because `SetUp` skips every case
  - Change: `evaluation/performance/tests/test_cuda.cpp`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //evaluation/performance:test_cuda`, `python3 -m tools.ci.targets run format-check-cpp`

## 2. WP-002 The GPU jobs run the `libs/gpu` tests and require a device

Depends: 1.1, 1.2
Covers: A GPU job runs the CUDA tests on the project's own runners; A GPU test that finds no device fails on a runner that requires one
Touches: `.github/workflows/cuda-gpu.yml`, `docs/development/ci.md`, `docs/BAZEL.md`

- [ ] 2.1 Run `//libs/gpu:all` besides `test_cuda` in the `gpu` and `windows` jobs, with `LSFM_REQUIRE_CUDA_DEVICE=1`
  - Test: none -- a workflow has no test runner; the workflow checks and the first run of a labeled pull request cover it
  - Change: `.github/workflows/cuda-gpu.yml`
  - Validate: `python3 -m tools.ci.targets run lint-actions`, `python3 -m tools.ci.targets run workflow-check`, `python3 -m tools.ci.targets run lint-yaml`
- [ ] 2.2 State in the documents what the GPU runners run and that a missing device fails
  - Test: none -- documentation that changes no behavior
  - Change: `docs/development/ci.md`, `docs/BAZEL.md`
  - Validate: `python3 -m tools.ci.targets run lint-spell`
