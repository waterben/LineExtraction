# Tasks

## 1. WP-001 A GPU test fails without a device when the job requires one

Depends: none
Covers: A GPU test that finds no device fails on a runner that requires one
Touches: `libs/gpu/**`, `evaluation/performance/**`

- [x] 1.1 Fail the two `libs/gpu` device tests without a device when `LSFM_REQUIRE_CUDA_DEVICE` is set
  - Test: `libs/gpu/tests/test_switched_gradient.cpp::DeviceMatchesCpu` and `libs/gpu/tests/test_cuda_device.cpp::ADeviceHasANameAndACapability` -- fail today, with the variable set on a machine without a device, because they skip and a skip passes
  - Change: `libs/gpu/tests/test_switched_gradient.cpp`, `libs/gpu/tests/test_cuda_device.cpp`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_gradient //libs/gpu:test_cuda_device`, `python3 -m tools.ci.targets run format-check-cpp`
  - Outcome: 2026-12-21, CUDA 12.6 on a machine without a GPU: red: with `--test_env=LSFM_REQUIRE_CUDA_DEVICE=1` the old tests report both cases as `SKIPPED` and both targets pass; green: with the variable both cases fail with a message that names `LSFM_REQUIRE_CUDA_DEVICE`, and without it `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_gradient //libs/gpu:test_cuda_device` passes with both skipped. `format-check-cpp` passes. After the review the two tests read the variable through `lsfm::process_environment()`, and both runs gave the same results. Not run: either case on a GPU; clang-tidy, which CI's gate runs.
- [x] 1.2 Fail `test_cuda`'s fixture without a device when `LSFM_REQUIRE_CUDA_DEVICE` is set
  - Test: `evaluation/performance/tests/test_cuda.cpp::CudaTest` -- fails today, with the variable set on a machine without a device, because `SetUp` skips every case
  - Change: `evaluation/performance/tests/test_cuda.cpp`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //evaluation/performance:test_cuda`, `python3 -m tools.ci.targets run format-check-cpp`
  - Outcome: 2026-12-21, same build: red: with the variable the old fixture skips all 5 cases and `test_cuda` passes; green: with it all 5 fail with the same message, and without it `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //evaluation/performance:test_cuda` passes with all 5 skipped. `format-check-cpp` passes.

## 2. WP-002 The GPU jobs run the `libs/gpu` tests and require a device

Depends: 1.1, 1.2
Covers: A GPU job runs the CUDA tests on the project's own runners; A GPU test that finds no device fails on a runner that requires one
Touches: `.github/workflows/cuda-gpu.yml`, `docs/development/ci.md`, `docs/BAZEL.md`

- [x] 2.1 Run `//libs/gpu:all` besides `test_cuda` in the `gpu` and `windows` jobs, with `LSFM_REQUIRE_CUDA_DEVICE=1`
  - Test: none -- a workflow has no test runner; the workflow checks and the first run of a labeled pull request cover it
  - Change: `.github/workflows/cuda-gpu.yml`
  - Validate: `python3 -m tools.ci.targets run lint-actions`, `python3 -m tools.ci.targets run workflow-check`, `python3 -m tools.ci.targets run lint-yaml`
  - Outcome: 2026-12-21: `lint-actions`, `workflow-check` and `lint-yaml` pass. The step's own command, with the CUDA path added, builds `//evaluation/performance:test_cuda //libs/gpu:all` with CUDA 12.6 and, on a machine without a GPU, fails the three targets that need a device and passes the other five, as intended. After the review the step also passes `--cache_test_results=no` and `--test_timeout=300`; the run was repeated with both, with the same result. Not run: the job on a GPU runner, Linux or Windows.
- [x] 2.2 State in the documents what the GPU runners run and that a missing device fails
  - Test: none -- documentation that changes no behavior
  - Change: `docs/development/ci.md`, `docs/BAZEL.md`
  - Validate: `python3 -m tools.ci.targets run lint-spell`
  - Outcome: 2026-12-21: both documents say that the runners run the `//libs/gpu` tests and that a missing device fails there; `lint-spell` passes.
