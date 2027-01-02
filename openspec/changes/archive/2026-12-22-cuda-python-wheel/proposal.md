# Proposal

## Why

The release ships one Python wheel, built without CUDA, so a Python user never
gets the GPU paths `le_gpu` offers. A wheel built with
`--//tools/bazel/features:cuda=true` exists today by accident: it carries the
CPU wheel's name and version, says nothing of the NVIDIA libraries it links, and
fails to import on a machine that has no CUDA toolkit on its library path.

## What Changes

- `//python:lsfm_wheel` built with CUDA says so: its version ends in the
  toolkit it was built with, `+cu126` for CUDA 12.6, and it requires NVIDIA's
  own runtime packages from PyPI. The wheel holds no NVIDIA library. Without
  the flag the wheel is what it was.
- The extension modules of a CUDA build on Linux look for those libraries where
  NVIDIA's packages install them, so the CUDA wheel asks a machine for nothing the
  CPU wheel does not, the driver aside.
- A release builds that wheel in a job of its own, against the toolkit
  `containers/packages/toolchain.env` pins, and publishes it beside the CPU
  wheel, in the same `SHA256SUMS`.
- `tools/release/wheel_check.py` installs a built CUDA wheel into an empty
  environment and runs it: every module imports, every NVIDIA library comes
  from the installed packages, and the gradient falls back to the CPU without a
  device or matches it on one. The CUDA workflow and the release run it.
- The license ledger names the NVIDIA packages and what may use them.

Non-goals:

- No streaming API, and no change to other repositories.
- No CUDA 13 wheel, no Windows wheel and no aarch64 CUDA wheel. A build with
  another toolkit than the pinned one carries that toolkit's suffix, requires no
  NVIDIA package and needs the toolkit's libraries on the machine.
- No upload to PyPI, and no release: a person starts one from `main`.
- No GPU architecture beyond what a CUDA build compiles for today.

## Capabilities

### New Capabilities

- `python-cuda-wheel`: what the CUDA wheel is called, requires and contains, and
  how a release builds and checks it.

### Modified Capabilities

- `tooling-cuda-build-ci`: the CUDA build job also builds and checks the wheel.

## Impact

- Code: `python/BUILD.bazel`, `tools/bazel/cuda.bzl`, `tools/bazel/pybind.bzl`,
  `tools/bazel/features/BUILD.bazel`, `tools/release/build.sh`,
  `tools/release/wheel_check.py` and `tools/release/wheel_smoke.py` (new).
- Workflows: `.github/workflows/release.yml` (two jobs before `release`),
  `.github/workflows/cuda.yml` (one step, four paths),
  `tools/dev/install-cuda.sh` (new, the toolkit install both share).
- Dependencies: NVIDIA's `nvidia-cublas-cu12`, `nvidia-cuda-runtime-cu12`,
  `nvidia-cufft-cu12` and `nvidia-npp-cu12` become requirements of the CUDA wheel only. They are
  proprietary; the CPU wheel and the development environment do not change.
- Documents made stale: `docs/LICENSES.md`, `docs/BAZEL.md`,
  `docs/development/release.md`, `docs/development/ci.md`, `README.md`,
  `libs/gpu/README.md`. `libs/imgproc/python/README.md`,
  `docs/development/local-setup.md`, `docs/RERUN.md`, `AGENTS.md` and
  `.agents/skills/bazel-patterns/SKILL.md` stay accurate.
  Lister terms: `lsfm_wheel`, `release-files`, `wheel`.

## Decisions

- One wheel target, not two. The flag already decides what the wheel links, so
  the name and the requirements follow the same flag and cannot disagree with it.
- A local version, `+cu126`, and not a second distribution name. Both wheels
  install the same modules, so two names would overwrite each other's files; with
  one name pip replaces one with the other. PyTorch names its wheels this way.
- NVIDIA's libraries come from NVIDIA's PyPI packages and are not bundled:
  cuBLAS, cuFFT and NPP are about 1.1 GB, and this way the project redistributes no
  proprietary file.
- The requirements are lower bounds, not pins, so the wheel installs next to a
  PyTorch of the same CUDA major version.
- The release builds it on a hosted runner in a job of its own, since installing
  the toolkit must never touch someone's own machine.
- Profile balanced, from the tier.
