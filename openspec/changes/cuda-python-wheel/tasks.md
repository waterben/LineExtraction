# Tasks

## 1. WP-001 The CUDA wheel and its check

Depends: none
Covers: A CUDA build of the wheel is named after its toolkit; The CUDA wheel installs without a CUDA toolkit
Touches: `tools/release/**`, `tools/bazel/**`, `python/BUILD.bazel`, `docs/BAZEL.md`, `docs/LICENSES.md`, `README.md`, `libs/gpu/README.md`

- [ ] 1.1 Report what is wrong with a CUDA wheel before and after installing it
  - Test: `tools/release/tests/test_wheel_check.py::test_a_wheel_without_the_toolkit_suffix_is_a_finding` -- fails today because `tools/release/wheel_check.py` does not exist; other cases of the file: a missing NVIDIA requirement, a bundled NVIDIA library, a library mapped from outside the environment, and a sound wheel with no finding
  - Change: `tools/release/wheel_check.py`, `tools/release/wheel_smoke.py`, `tools/release/tests/test_wheel_check.py`
  - Validate: `uv run pytest tools/release/tests/test_wheel_check.py`
- [ ] 1.2 Name the CUDA wheel after its toolkit, require NVIDIA's packages and load their libraries
  - Test: none -- the wheel's own check, task 1.1's command, run on the built wheel; on today's CUDA wheel it reports the missing suffix and requirements
  - Change: `python/BUILD.bazel`, `tools/bazel/cuda.bzl`, `tools/bazel/pybind.bzl`, `tools/bazel/features/BUILD.bazel`
  - Validate: `bazel build --config=release --//tools/bazel/features:cuda=true //python:lsfm_wheel`, `python3 -m tools.release.wheel_check bazel-bin/python/lsfm-0.0.0+cu126-cp312-cp312-linux_x86_64.whl --cuda 12.6`, `bazel build //python:lsfm_wheel`, `python3 -m tools.ci.targets run lint-cpp license-check`
- [ ] 1.3 Say in the documents what the CUDA wheel is, needs and may contain
  - Test: none -- documentation
  - Change: `docs/BAZEL.md`, `docs/LICENSES.md`, `README.md`, `libs/gpu/README.md`
  - Validate: `python3 -m tools.ci.targets run lint-spell`

## 2. WP-002 The wheel in CI and in a release

Depends: WP-001
Covers: A release ships both wheels; CI compiles the CUDA build on pull requests that touch it
Touches: `tools/release/build.sh`, `tools/dev/install-cuda.sh`, `tools/quality/shell-scripts.txt`, `.github/workflows/cuda.yml`, `.github/workflows/release.yml`, `docs/development/release.md`, `docs/development/ci.md`, `docs/BAZEL.md`, `openspec/changes/cuda-python-wheel/tasks.md`

- [ ] 2.1 Build the CUDA wheel with `tools/release/build.sh --cuda` and publish files built elsewhere under one `SHA256SUMS`
  - Test: none -- a shell script around Bazel; both modes are run on this tree and their files listed in the outcome
  - Change: `tools/release/build.sh`
  - Validate: `tools/release/build.sh --cuda 2026.01.05.1 build/release-cuda`, `tools/release/build.sh 2026.01.05.1 build/release build/release-cuda`, `python3 -m tools.ci.targets run lint-shell`
- [ ] 2.2 Build and check the CUDA wheel in the CUDA workflow and before a release
  - Test: none -- workflows; actionlint and the contract test read them, and the pull request runs the CUDA one
  - Change: `tools/dev/install-cuda.sh`, `tools/quality/shell-scripts.txt`, `.github/workflows/cuda.yml`, `.github/workflows/release.yml`, `docs/development/release.md`, `docs/development/ci.md`, `docs/BAZEL.md`
  - Validate: `python3 -m tools.ci.targets run lint-actions lint-shell`, `bash tools/quality/lint_contract_test.sh`
- [ ] 2.3 Run the wheel on a GPU without a toolkit on its library path
  - Test: none -- a run on another machine with a GTX 1060; this one has no GPU
  - Change: `openspec/changes/cuda-python-wheel/tasks.md`
  - Validate: `python3 -m tools.release.wheel_check <wheel> --cuda 12.6 --require-device`
