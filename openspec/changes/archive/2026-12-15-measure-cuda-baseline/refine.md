# Refine

## 2026-12-13 -- architecture

Baseline:

- The GPU benchmark is `evaluation/performance/src/gpuConv.cpp` and
  `gpuFFT.cpp`; the CUDA FFT calls `cv::cuda::dft` per run
  (`gpuFFT.cpp:128`, `:135`, `:159`, `:163`). `test_cuda` holds the CUDA
  calls to the CPU's and skips without a device
  (`evaluation/performance/tests/test_cuda.cpp:18`).
- The OpenCV overlay states the CUDA architecture as `52` for
  `${OPENCV_CUDA_ARCH_BIN}`, `_FEATURES` and `_PTX`, nvcc's CUDA 12 default
  (`tools/bazel/registry/modules/opencv/4.12.0.bcr.1-LE/overlay/BUILD.bazel:225-234`).
  The kernels are compute 5.2 PTX that the driver compiles on each card.
- OpenCV is built with the pthreads parallel backend on Linux
  (`overlay/BUILD.bazel:213-216`), so `cv::parallel_for_` runs on all cores.

Findings, each decided by the person:

1. CUDA 13 cannot compile for compute capability below 7.5, and the overlay
   hard-codes 52. Recommended dropping CUDA 13 from the change; the person
   chose to keep it. Added WP-006: task 6.1 makes the architecture settable
   (a planned toolchain change with its expected diff in the proposal's
   Decisions), 6.2 measures CUDA 13. Added the requirement "The CUDA build
   follows the compiled architecture" to `tooling-cuda-build-ci`. The
   change's `grants:` line is `[toolchain]`, which the `local-registry`
   stop accepts. (D-001)
2. Every GPU result came from PTX for compute 5.2. Accepted: tasks 5.1 and
   5.2 record a default and a native build per machine. (D-002)

## 2026-12-13 -- readiness

- Dry red: the tests named in existing files are in
  `evaluation/performance/tests/test_cuda.cpp`, which needs a CUDA build
  and a GPU; neither is in this session, so they were read, not run. The
  new test files do not exist yet.
- Checks that cannot run: `bazel` is not installed here (every `bazel`
  Validate and `make lint-cpp` report 77); `make lint-actions`,
  `make lint-yaml`, `make lint-spell` and `make openspec-validate` run.
  The apply run starts in a session whose environment can download Bazel.
  The CUDA `Validate:` commands of 2.2, 3.5 and 6.1 are planned
  deferrals, first run at oxygen and the ZBook (D-003).
- Planned, not stumbled on: the overlay change is task 6.1, granted.
  The CI workflow installs CUDA on the runner only, task 1.1.
- Questions: answered in one round, recorded as D-001 to D-004.
- Grants: `toolchain`, the change's own line, agreed by the person when
  keeping CUDA 13.
- Dependencies: `tools.planning.waves deps` reported WP-005 on WP-001 as
  disjoint; removed (D-004). The others share files and stay.
- Size: each task names one behavior and a few paths in one package.
- Unknown: whether `--@rules_cuda//cuda:archs` reaches OpenCV's kernels is
  settled in tasks 5.1 and 6.1 at the machines, with a stated fallback,
  rather than by a spike: no session without a GPU can answer it.
- Testing mode: `tdd` stays.

Validated again: `openspec validate measure-cuda-baseline --strict` and
`make task-format-check` pass.

Verdict: ready: workpackage -- WP-005 and WP-006 need a person at oxygen and the ZBook to run the benchmark and the CUDA tests
