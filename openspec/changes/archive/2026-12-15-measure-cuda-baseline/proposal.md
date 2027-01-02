# Proposal

## Why

Every later step that moves work to the GPU has to say what it gained, and
the runtime switch that picks the GPU only for large images needs the image
size where the GPU starts to win. Today the only CUDA timings come from one
481x321 image on a GTX 1060, where the GPU loses, and they are skewed twice:
the CUDA FFT builds a new FFT plan on every call, and the CPU side runs on a
single thread. Nothing in CI compiles the CUDA build either, so it can break
on `main` or on the `cuda` integration branch without anyone noticing.

## What Changes

- A CI workflow builds the benchmark and the C++ libraries with
  `--//tools/bazel/features:cuda=true` against a CUDA 12.9 toolkit on a
  hosted runner, on pull requests that change the C++ build or the
  benchmark, and by hand. It runs nothing on a GPU.
- The CUDA FFT tasks keep one `cv::cuda::DFT` from `cv::cuda::createDFT`
  between runs instead of calling `cv::cuda::dft`, which plans the
  transform again on every call.
- New benchmark tasks: a Sobel gradient on the GPU (with and without the
  memory transfer) beside the same gradient on the CPU.
- Every CPU task in the GPU comparison (blur, FFT, gradient) runs twice: on
  one thread, pinned with `cv::setNumThreads(1)`, and on all cores through
  `cv::parallel_for_` over horizontal bands of the image. Both results are
  the same image as the whole-image call.
- New data sets in the benchmark's provider list: synthetic 1920x1080 and
  3840x2160 frames generated at run time, and ETH3D's high-resolution
  images when `tools/scripts/setup_eth3d.sh` has downloaded them.
- A CUDA build can name the GPU architecture OpenCV is built for and
  reports, so CUDA 13, which no longer compiles for compute capability
  below 7.5, builds at all; without the setting the build stays at
  architecture 52, CUDA 12's default.
- Measured results from oxygen (GTX 1060, CUDA 12.9) and the ZBook 15 Fury
  G8 (RTX A3000 laptop GPU, CUDA 12.9 and 13), each from the default PTX
  build and a native build for the card, recorded in
  `evaluation/performance/README.md` with the crossover size per task, the
  machine, the driver and the CUDA version.

Non-goals:

- No GPU code in `libs/`. The runtime switch and a GPU gradient behind
  `GradientI` come in the next change on the `cuda` branch.
- No self-hosted GPU runner; the CI job only compiles. A GPU runner is
  decided before the GPU edge source is ported.
- No OpenCL, HIP or other GPU backend.
- No change to any library's behavior, recorded contract or golden file.
  The OpenCV overlay in the local registry changes only by the architecture
  setting, with its default unchanged.

This change is the first on the `cuda` integration branch; it depends on no
other change, and its pull request targets `cuda`, not `main`.

## Capabilities

### New Capabilities

- `evaluation-gpu-benchmark`: what the GPU benchmark measures and how its
  CPU baseline, its data sets and its recorded results are defined. It is the
  first capability of the evaluation code, so the change adds the
  `evaluation-` prefix to the spec naming rule in `openspec/config.yaml`.
- `tooling-cuda-build-ci`: CI keeping the CUDA build of the repository
  compiling.

### Modified Capabilities

None. No capability is specified under `openspec/specs/` yet.

## Impact

- Code: `evaluation/performance/src/gpuFFT.cpp`,
  `evaluation/performance/src/gpuConv.cpp`, a new
  `evaluation/performance/src/gpuGradient.cpp`,
  `evaluation/performance/src/main.cpp`, a new support library under
  `evaluation/performance/support/`, `evaluation/performance/BUILD.bazel`,
  `evaluation/performance/tests/`, `resources/datasets/BUILD.bazel`,
  `openspec/config.yaml` (the `evaluation-` spec prefix).
- CI: a new `.github/workflows/cuda.yml`.
- Toolchain: the OpenCV overlay in the local Bazel registry
  (`tools/bazel/registry/modules/opencv/4.12.0.bcr.1-LE/overlay/BUILD.bazel`,
  its `source.json` integrity and `MODULE.bazel.lock`), planned in WP-006
  and granted as `toolchain` for this change. The CUDA workflow's
  version pin in `containers/packages/toolchain.env`, task 1.3.
- Dependencies: no new library. The CUDA build links `@opencv_contrib//:cudaarithm`
  and `:cudafilters`, already in `docs/LICENSES.md`; the CI job installs
  NVIDIA's CUDA packages on the runner only, never into what a release
  ships.
- Made stale, and updated by the work package whose behavior they describe:
  - `evaluation/performance/README.md` (modules table, data sets, GPU
    section, results) -- WP-002, WP-003, WP-004, WP-005.
  - `docs/BAZEL.md`, CUDA section (what CI builds and with which CUDA
    version) -- WP-001; its "CUDA 13 no longer supports Pascal" note gains
    the architecture setting -- WP-006.
  - `docs/development/ci.md`, the workflow table and the `ci:skip` list --
    WP-001.
  - `resources/README.md`, ETH3D section (the benchmark now reads it) --
    WP-004.
- Staying accurate: `README.md`, `AGENTS.md`, `apps/README.md`,
  `apps/line_analyzer/README.md`, `docs/WSL.md`, `docs/LICENSES.md` (ETH3D
  and the CUDA modules are already listed; only timings are recorded, no
  image), `docs/development/ci-scopes.md`, `evaluation/README.md`,
  `libs/edge/README.md`, `libs/imgproc/README.md`,
  `tools/bazel/features/README.md`,
  `.agents/skills/change-workflow/SKILL.md`.
- Lister terms: `eval_performance`, `test_cuda`,
  `--//tools/bazel/features:cuda`, `ETH3D`.

## Decisions

- Synthetic frames are generated at run time from a fixed seed, not stored:
  a stored 4K frame per format would bloat the repository, and timing does
  not depend on the content as long as it has edges.
- The CI job uses the CUDA release `toolchain.env` pins, 12.6 after the
  walkthrough, the one oxygen's GTX 1060 (compute capability 6.1) runs. CUDA 13 is run by hand on the ZBook.
- CUDA 13 stays in this change (the person's choice in refine). The overlay
  hard-codes `${OPENCV_CUDA_ARCH_BIN}`, `_FEATURES` and `_PTX` as `52`
  (`overlay/BUILD.bazel:225-234`), which CUDA 13 cannot target. Expected
  diff: the overlay gains a string flag, `@opencv//:cuda_arch`, default
  `52`, whose value fills those three strings through a `select` over the
  architectures in use (52, 61, 75, 86); a build passes it together with
  `--@@rules_cuda+//cuda:archs` for the same architecture. `source.json`'s
  overlay integrity is recomputed and `MODULE.bazel.lock` refreshed. This
  is a toolchain change, planned as task 6.1 and granted.
- Every GPU result is recorded from two builds: the default, whose kernels
  are compute 5.2 PTX the driver compiles on the card, and a native build
  for the card through `--@@rules_cuda+//cuda:archs`, each labeled. Where the
  flag does not reach OpenCV's kernels, only the PTX build is recorded,
  with the reason.
- The two CUDA test tasks (2.2, 3.5) are compiled by CI only; they first
  run on a GPU at oxygen, in task 5.1.
- The CI job installs only the CUDA packages the build needs (the compiler,
  the runtime headers, cuFFT and NPP) from NVIDIA's apt repository, in a
  workflow of its own beside `windows.yml`, not a slow job of `ci.yml`: it
  needs its own runner setup, and no local proof covers a CUDA build, so it
  ignores `ci:skip` as `windows.yml` does. No third-party toolkit action.
- The workflow runs on pull requests whatever their base, so pull requests
  into `cuda` are checked; pushes are checked on `main` only, as in every
  other workflow.
- The multi-threaded CPU variants split the image into horizontal bands that
  overlap by the kernel radius, so each band's output equals the whole-image
  call bit for bit. The multi-threaded FFT runs its row pass and its column
  pass (`cv::DFT_ROWS` on bands, with a transpose between) across threads.
- Single-threaded CPU tasks pin `cv::setNumThreads(1)` while they run,
  because OpenCV may already parallelize some calls internally; the thread
  count is part of every recorded result.
- The helpers the tasks share (band splitting, the parallel FFT, the
  synthetic provider) live in a `cc_library` under
  `evaluation/performance/support/`, so tests can reach them; the benchmark
  binary globs `src/` and would otherwise compile them twice.
  `evaluation/` is not a C++ root in `tools/cpp/roots.txt`, so its targets
  keep the plain `rules_cc` rules the package already uses.
- Results live in the tables of `evaluation/performance/README.md`, the
  median of 50 runs per task, as the thesis measured, with the machine,
  driver and CUDA version.
- None of these decisions outlives the change as a constraint on later work,
  so the change writes no ADR.
- Profile guarded: new benchmark behavior over five work packages and two
  capabilities, with every task stating what to build; no migration, no
  boundary move, no recorded contract.

## Revisions

- 2026-12-14 (walkthrough of D-005): the CUDA workflow's version pin moves to
  `containers/packages/toolchain.env`, the single source of every pinned
  toolchain version, instead of living in the workflow alone; task 1.3 added.
- 2026-12-14 (after the walkthrough): the pin is CUDA 12.6, the release
  installed on oxygen, not 12.9; tasks 1.7 and 1.8 added.
- 2026-12-14 (walkthrough of D-006): a second CI job runs `test_cuda` on
  self-hosted GPU runners that Ben registers, selected by CUDA-version and
  GPU labels from a repository variable, only for a pull request from this
  repository labeled `ci:gpu` and by hand; the hosted job stays compile-only.
  Windows is left out. Task 1.4 and a requirement in
  `tooling-cuda-build-ci` added.
- 2026-12-14 (walkthrough of D-007): the CUDA workflow saves its Bazel cache
  on `cuda` as well as `main`, so pull requests into `cuda` restore a warm
  cache; task 1.5 added.
- 2026-12-14 (walkthrough of D-008): the workflow's first run and its failure
  on a CUDA-only compile error, owed by task 1.1, become task 1.6.
- 2026-12-14 (walkthrough of D-009): each ETH3D image is named by its scene and
  file, so scenes with the same file name keep separate result rows; task 4.4
  added. The file providers of `libs/eval` keep naming by file name alone.
- 2026-12-14 (walkthrough of D-010, from the oxygen measurements): the archs
  flag is `--@@rules_cuda+//cuda:archs`, since the root module has no
  `bazel_dep` on rules_cuda; oxygen ran CUDA 12.6, not 12.9, so tasks 5.1 and
  5.3 name the version each machine ran; the benchmark reports means and
  standard deviations per image, not medians, so the spec and task 5.3 ask for
  the mean.
- 2026-12-14 (verify of 7d57590): oxygen ran the CUDA test on Windows with MSVC
  and CUDA 12.6 (two `.bazelrc` lines in 7d57590), so the spec gains a
  Windows requirement and the Windows runner variable; tasks 1.10 and 1.11
  correct the stale documents and document the two settings. The scenario
  that named CUDA 12.9 now says CUDA 12.
- 2026-12-15 (ZBook measured through Remote Control): the ZBook had CUDA 11.5, so
  CUDA 12.9 and 13.0 were installed; 5.2 and 5.3 are done with CUDA 12.9. CUDA 13
  does not compile OpenCV 4.12.0, whose `cuda_info.cpp` reads `cudaDeviceProp`
  members CUDA 13 removed, so the architecture setting of task 6.1 is not the
  first blocker; task 6.3 patches the OpenCV overlay.
