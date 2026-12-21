# Proposal

## Why

`cuda-gpu.yml` runs only `//evaluation/performance:test_cuda` on the GPU
runners. The GPU gradient's one test that needs a device,
`SwitchedGradient.DeviceMatchesCpu` in `libs/gpu/tests/test_switched_gradient.cpp`,
skips without one, and `libs/gpu/README.md` says it runs on the GPU runners:
it does not, so the GPU path has never been compared with the CPU path on a
GPU. A GPU job that finds a CUDA build with no usable device also passes for
nothing, because a skipped test is a pass to Bazel and `nvidia-smi` alone does
not show that the build can use the device.

## What Changes

- The `gpu` and `windows` jobs of `cuda-gpu.yml` test `//libs/gpu:all` besides
  `//evaluation/performance:test_cuda`.
- The jobs pass `--test_env=LSFM_REQUIRE_CUDA_DEVICE=1`. A test that needs a
  CUDA device fails, instead of skipping, when that variable is set and the
  device is missing: `test_cuda`'s fixture, `SwitchedGradient.DeviceMatchesCpu`
  and `CudaDevice.ADeviceHasANameAndACapability`.
- The jobs reuse no cached test result and give each test 300 seconds.
- The documents that say what the GPU runners run are updated.

Non-goals: no new runner, no change to who may start the job, no change to
`CUDA_RUNNERS`, no GPU test of the calibration command.

## Capabilities

### New Capabilities

### Modified Capabilities

- `tooling-cuda-build-ci`: the GPU job runs the `libs/gpu` tests too, and a GPU
  test that finds no device fails when the job requires one.

## Impact

- `.github/workflows/cuda-gpu.yml`
- `libs/gpu/tests/test_switched_gradient.cpp`, `libs/gpu/tests/test_cuda_device.cpp`,
  `evaluation/performance/tests/test_cuda.cpp`
- Made stale and updated: `docs/development/ci.md` (the table row, the label
  row and the GPU runners section), `docs/BAZEL.md` (the CUDA section),
  `openspec/specs/tooling-cuda-build-ci/spec.md` (by the delta)
- Also updated: `libs/gpu/README.md` and the comment on `test_cuda` in
  `evaluation/performance/BUILD.bazel`, which said only that the tests skip
- Staying accurate: `evaluation/performance/README.md`, `tools/bazel/features/README.md`
- Lister terms: paths `.github/workflows/cuda-gpu.yml`,
  `libs/gpu/tests/test_switched_gradient.cpp`, `libs/gpu/tests/test_cuda_device.cpp`,
  `evaluation/performance/tests/test_cuda.cpp`; terms `LSFM_REQUIRE_CUDA_DEVICE`,
  `test_cuda`, `cuda-gpu.yml`, `ci:gpu`

## Decisions

- A skip becomes a failure through an environment variable the job sets, read by
  the three device-gated tests, rather than by scanning test logs for `SKIPPED`:
  the test itself says what it needs, and the variable is passed with
  `--test_env`, so a local run without a GPU still skips.
- The jobs test `//libs/gpu:all`, not named tests, so a later GPU test in the
  package runs without an edit of the workflow; the package's CPU-only tests are
  cheap.
- Profile balanced: a workflow, three small test edits and documents across the CI
  and spec documents; the standard tier's profile stands.
