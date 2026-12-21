# Spec Delta

## MODIFIED Requirements

### Requirement: A GPU job runs the CUDA tests on the project's own runners

A second CI workflow SHALL run `//evaluation/performance:test_cuda` and the
tests of `//libs/gpu` with `--//tools/bazel/features:cuda=true` on a
self-hosted runner whose labels name
a GPU and its CUDA version, for each runner set the repository variable
`CUDA_RUNNERS` lists. It MUST run only on a pull request labeled `ci:gpu`
whose head branch is in this repository, and when started by hand, and it
MUST NOT install a system package or a CUDA toolkit on the runner. The same
workflow SHALL run those tests on Windows runners the repository variable
`CUDA_WINDOWS_RUNNERS` lists, under the same rules. A pull request labeled
`ci:self-hosted` MUST NOT start it.

#### Scenario: A labeled pull request runs the CUDA tests on a GPU runner

- **WHEN** a pull request from this repository is labeled `ci:gpu` and changes
  a file under `evaluation/performance/`
- **THEN** the GPU job runs `test_cuda` and the `//libs/gpu` tests once on each
  runner set in `CUDA_RUNNERS`

#### Scenario: A fork's pull request never reaches a self-hosted runner

- **WHEN** a pull request whose head repository is a fork carries the
  `ci:gpu` label
- **THEN** the GPU job does not run

## ADDED Requirements

### Requirement: A GPU test that finds no device fails on a runner that requires one

A test that needs a CUDA device SHALL fail, instead of skipping, when the
environment variable `LSFM_REQUIRE_CUDA_DEVICE` is set to a non-empty value and
no usable device is found. The GPU jobs MUST set it, so a runner whose driver
works but whose build has no usable device cannot pass for nothing, and MUST NOT
reuse a cached test result, which would hide a device that is gone. Without the
variable the test MUST skip, as it does on a machine without a GPU.

#### Scenario: A GPU runner without a usable device fails the job

- **WHEN** the GPU job runs on a runner where OpenCV reports no CUDA device,
  even if an earlier run there passed
- **THEN** `SwitchedGradient.DeviceMatchesCpu` and `CudaTest` fail

#### Scenario: A machine without a GPU still skips

- **WHEN** the tests run without `LSFM_REQUIRE_CUDA_DEVICE` on a machine with
  no CUDA device
- **THEN** the device tests are skipped and the run passes
