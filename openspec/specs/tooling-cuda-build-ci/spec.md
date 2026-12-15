# tooling-cuda-build-ci Specification

## Purpose
Keeps the CUDA build of the repository compiling in CI, on hosted runners
without a GPU, and its CUDA tests running on the project's own GPU runners, so a change on `main` or on the `cuda` integration branch
cannot break `--//tools/bazel/features:cuda=true` unnoticed.

## Requirements

### Requirement: CI compiles the CUDA build on pull requests that touch it

A CI workflow SHALL build `//libs/...` and `//evaluation/performance/...` with
`--//tools/bazel/features:cuda=true` against the CUDA toolkit
`containers/packages/toolchain.env` pins on every pull request, whatever its base branch, that changes `libs/`, `evaluation/performance/`,
`tools/bazel/`, `MODULE.bazel`, its lock, `.bazelrc`, `.bazelversion` or the
workflow itself, on every such push to `main` or `cuda`, and when started by hand. It
MUST NOT run any test that needs a GPU, and it MUST NOT be skipped by the
`ci:skip` label.

#### Scenario: A pull request into cuda that changes the benchmark is built with CUDA

- **WHEN** a pull request whose base is `cuda` changes a file under
  `evaluation/performance/`
- **THEN** the CUDA workflow runs and its build step compiles
  `//libs/...` and `//evaluation/performance/...` with the CUDA flag on

#### Scenario: A CUDA compile error fails the check

- **WHEN** a pull request introduces code that compiles without the CUDA flag
  but not with it
- **THEN** the CUDA workflow's check fails

#### Scenario: A pull request that touches nothing it builds starts no CUDA job

- **WHEN** a pull request changes only files under `docs/`
- **THEN** the CUDA workflow does not run

#### Scenario: The CUDA job ignores ci:skip

- **WHEN** a pull request labeled `ci:skip` changes a file under `libs/`
- **THEN** the CUDA workflow still runs

### Requirement: A GPU job runs the CUDA tests on the project's own runners

A second CI workflow SHALL run `//evaluation/performance:test_cuda` with
`--//tools/bazel/features:cuda=true` on a self-hosted runner whose labels name
a GPU and its CUDA version, for each runner set the repository variable
`CUDA_RUNNERS` lists. It MUST run only on a pull request labeled `ci:gpu`
whose head branch is in this repository, and when started by hand, and it
MUST NOT install a system package or a CUDA toolkit on the runner. The same
workflow SHALL run that test on Windows runners the repository variable
`CUDA_WINDOWS_RUNNERS` lists, under the same rules. A pull request labeled
`ci:self-hosted` MUST NOT start it.

#### Scenario: A labeled pull request runs the CUDA tests on a GPU runner

- **WHEN** a pull request from this repository is labeled `ci:gpu` and changes
  a file under `evaluation/performance/`
- **THEN** the GPU job runs `test_cuda` once on each runner set in
  `CUDA_RUNNERS`

#### Scenario: A fork's pull request never reaches a self-hosted runner

- **WHEN** a pull request whose head repository is a fork carries the
  `ci:gpu` label
- **THEN** the GPU job does not run

### Requirement: The CUDA test builds and runs on Windows

The Windows build SHALL give the CUDA compiler the include paths of the
dependencies it builds against, and SHALL let a test find the CUDA toolkit's
libraries, so that `//evaluation/performance:test_cuda` builds with MSVC and
runs on a Windows GPU runner.

#### Scenario: test_cuda passes on a Windows GPU runner

- **WHEN** `//evaluation/performance:test_cuda` is built with
  `--//tools/bazel/features:cuda=true` and run on a Windows machine with an
  NVIDIA GPU
- **THEN** every case passes

### Requirement: The CUDA build follows the compiled architecture

A CUDA build SHALL let the person name the GPU architecture OpenCV is built
for and reports, so that a build with CUDA 13, which cannot compile for
compute capability below 7.5, builds and reports an architecture its device
runs. Without that setting, the build MUST stay as it is today: architecture
52, the default of CUDA 12.

#### Scenario: A CUDA 13 build runs on an Ampere GPU

- **WHEN** the benchmark is built with CUDA 13 and the architecture set to 86,
  and `test_cuda` runs on an RTX A3000
- **THEN** the build succeeds and `CudaTest.DeviceRunsTheBuiltArchitectures`
  passes

#### Scenario: A CUDA 12 build without the setting is unchanged

- **WHEN** the benchmark is built with CUDA 12 and no architecture setting
- **THEN** OpenCV reports architecture 52, as before this change
