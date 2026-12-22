# Tasks

## 1. WP-001 The CUDA wheel and its check

Depends: none
Covers: A CUDA build of the wheel is named after its toolkit; The CUDA wheel installs without a CUDA toolkit
Touches: `tools/release/**`, `tools/bazel/**`, `python/BUILD.bazel`, `docs/BAZEL.md`, `docs/LICENSES.md`, `README.md`, `libs/gpu/README.md`, `docs/internal/backlog.md`

- [x] 1.1 Report what is wrong with a CUDA wheel before and after installing it
  - Test: `tools/release/tests/test_wheel_check.py::test_a_wheel_without_the_toolkit_suffix_is_a_finding` -- fails today because `tools/release/wheel_check.py` does not exist; other cases of the file: a missing NVIDIA requirement, a bundled NVIDIA library, a library mapped from outside the environment, and a sound wheel with no finding
  - Change: `tools/release/wheel_check.py`, `tools/release/wheel_smoke.py`, `tools/release/tests/test_wheel_check.py`
  - Validate: `uv run pytest tools/release/tests/test_wheel_check.py`
  - Outcome: red: the module did not exist, a collection error. Then 27 of 27 pass in `tools/release/tests`, 14 of them in `test_wheel_check.py`; `ruff` and `mypy tools/release` are clean. The review added a check of the libraries each module names as NEEDED.
- [x] 1.2 Name the CUDA wheel after its toolkit, require NVIDIA's packages and load their libraries
  - Test: none -- the wheel's own check, task 1.1's command, run on the built wheel; on today's CUDA wheel it reports the missing suffix and requirements
  - Change: `python/BUILD.bazel`, `tools/bazel/cuda.bzl`, `tools/bazel/pybind.bzl`, `tools/bazel/features/BUILD.bazel`
  - Validate: `bazel build --config=release --//tools/bazel/features:cuda=true //python:lsfm_wheel`, `python3 -m tools.release.wheel_check bazel-bin/python/lsfm-0.0.0+cu126-cp312-cp312-linux_x86_64.whl --cuda 12.6`, `bazel build //python:lsfm_wheel`, `python3 -m tools.ci.targets run lint-cpp license-check`
  - Outcome: on a machine with CUDA 12.6 and no GPU. The CUDA wheel of the code before this task gave five findings: the suffix and four requirements. The new one, `lsfm-0.0.0+cu126-cp312-cp312-linux_x86_64.whl`, 42 MB, gives none: eight modules import, all 16 NVIDIA libraries come from the environment, `auto` runs on the CPU. It also runs with the oldest packages it allows (cuBLAS 12.6.4.1, runtime 12.6.77, cuFFT 11.3.0.4, NPP 12.3.1.54); the check itself installed the newest (12.9). The wheel without CUDA keeps its version, requires `numpy` alone, and no module has an `nvidia` search path. `lint-cpp` and `license-check` pass.
- [x] 1.3 Say in the documents what the CUDA wheel is, needs and may contain
  - Test: none -- documentation
  - Change: `docs/BAZEL.md`, `docs/LICENSES.md`, `README.md`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run lint-spell`
  - Outcome: passed. The documents also state two needs of both wheels that they denied before: glibc 2.38 and the system's ARPACK.

## 2. WP-002 The wheel in CI and in a release

Depends: WP-001
Covers: A release ships both wheels; CI compiles the CUDA build on pull requests that touch it
Touches: `tools/release/build.sh`, `tools/dev/install-cuda.sh`, `containers/packages/toolchain.env`, `tools/quality/shell-scripts.txt`, `.github/workflows/cuda.yml`, `.github/workflows/release.yml`, `docs/development/release.md`, `docs/development/ci.md`, `docs/BAZEL.md`, `openspec/changes/cuda-python-wheel/tasks.md`

- [x] 2.1 Build the CUDA wheel with `tools/release/build.sh --cuda` and publish files built elsewhere under one `SHA256SUMS`
  - Test: none -- a shell script around Bazel; both modes are run on this tree and their files listed in the outcome
  - Change: `tools/release/build.sh`
  - Validate: `tools/release/build.sh --cuda 2026.01.05.1 build/release-cuda`, `tools/release/build.sh 2026.01.05.1 build/release build/release-cuda`, `python3 -m tools.ci.targets run lint-shell`
  - Outcome: both modes ran, and `SHA256SUMS` lists both wheels. An empty `<prebuilt>` and a wheel of another version stop the script. `lint-shell` passes.
- [x] 2.2 Build and check the CUDA wheel in the CUDA workflow and before a release
  - Test: none -- workflows; actionlint and the contract test read them, and the pull request runs the CUDA one
  - Change: `tools/dev/install-cuda.sh`, `containers/packages/toolchain.env`, `tools/quality/shell-scripts.txt`, `.github/workflows/cuda.yml`, `.github/workflows/release.yml`, `docs/development/release.md`, `docs/development/ci.md`, `docs/BAZEL.md`
  - Validate: `python3 -m tools.ci.targets run lint-actions lint-shell`, `bash tools/quality/lint_contract_test.sh`
  - Outcome: both pass. `tools/dev/install-cuda.sh` was not run: this session's toolkit came from the same packages by hand. Neither workflow has run yet; the pull request runs `cuda.yml`, and only a release runs `release.yml`.
- [x] 2.3 Run the wheel on a GPU without a toolkit on its library path
  - Test: none -- a run on another machine with a GTX 1060; this one has no GPU
  - Change: `openspec/changes/cuda-python-wheel/tasks.md`
  - Validate: `python3 -m tools.release.wheel_check <wheel> --cuda 12.6 --require-device`
  - Outcome: passed on 2026-12-22 on a GTX 1060 6GB (driver 561.17), with the wheel built from dec25de, in a plain Ubuntu 24.04 container without a toolkit. Exit 0: the policy `auto` chose the device, the gradient and the filter ran there and match the CPU, and all 16 NVIDIA libraries came from the environment. With `CUDA_VISIBLE_DEVICES=-1` the check passes on the CPU, and with `--require-device` added it fails, as it must. Beside the check, `SwitchedQuadratureLgf` differs from the CPU by at most 9.2e-5 at values up to 160, and `SwitchedMatcher` and `SwitchedLbd` do not differ. Without `libarpack2t64` only `le_lfd` fails to import. The packages an install downloads are 1,157 MiB.
