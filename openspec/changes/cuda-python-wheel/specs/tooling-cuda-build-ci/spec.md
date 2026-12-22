# tooling-cuda-build-ci Specification

## MODIFIED Requirements

### Requirement: CI compiles the CUDA build on pull requests that touch it

A CI workflow SHALL build `//libs/...` and `//evaluation/performance/...` with
`--//tools/bazel/features:cuda=true` against the CUDA toolkit
`containers/packages/toolchain.env` pins on every pull request, whatever its base branch, that changes `libs/`, `evaluation/performance/`,
`tools/bazel/`, `python/BUILD.bazel`, `tools/release/`, `tools/dev/install-cuda.sh`,
`containers/packages/toolchain.env`, `MODULE.bazel`, its lock, `.bazelrc`,
`.bazelversion` or the workflow itself, on every such push to `main` or `cuda`,
and when started by hand. It SHALL also build the `lsfm` wheel with the flag and
run `tools/release/wheel_check.py` on it, which fails when a module takes an
NVIDIA library from the toolkit instead of the installed packages. It MUST NOT run any test that needs a GPU, and it MUST NOT be skipped by the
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

#### Scenario: A wheel that cannot load its libraries fails the check

- **WHEN** a pull request makes a module link an NVIDIA library no requirement of
  the wheel provides
- **THEN** the CUDA workflow's check fails
