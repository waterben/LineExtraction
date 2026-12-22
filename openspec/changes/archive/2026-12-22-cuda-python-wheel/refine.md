# Refine

## 2026-12-22 -- architecture

Baseline: `//python:lsfm_wheel` (`python/BUILD.bazel`) packages the eight extension
modules under one name whatever `--//tools/bazel/features:cuda` says, and
`docs/BAZEL.md` tells a person to build wheels with the flag off. OpenCV's core
links `@cuda//:npp`, `cudaarithm` adds cuFFT and cuBLAS, so every module of a CUDA
build may need NVIDIA's shared libraries, found through the toolkit's path only.

- No boundary moves. The CPU wheel's name, requirements and search path stay.
- `docs/LICENSES.md` says the toolkit is never in a released wheel. That stays true
  of the files, and the ledger gains the packages the CUDA wheel requires.
- Installing the toolkit moves from `cuda.yml` into a script the release shares, at
  the version `toolchain.env` already pins: no toolchain change.

## 2026-12-22 -- readiness

- Checks: CUDA 12.6 without a GPU is installed in this session, so both builds and
  the check run here. Task 2.3 needs a GPU and runs on the owner's GTX 1060.
- Unknown: which NVIDIA libraries the modules link. The first CUDA build of the
  unchanged wheel answers it before task 1.2.
- Grants: none (workflow standard). Testing: tdd.

Verdict: ready: unattended
