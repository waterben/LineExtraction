# Measure CPU against CUDA before porting anything

Status: draft

## Summary

Before any stage moves to the GPU, measure where the GPU pays: on large
images, against a fair multi-threaded CPU baseline, on an old and a current
NVIDIA card. Along the way, fix the benchmark's CUDA FFT, which sets up a new
FFT plan on every call, and make CI compile the CUDA build so it cannot rot.
This is the first step of the CUDA work, developed on the `cuda` integration
branch, which merges into `main` once the CUDA work is finished.

## Problem

The only GPU timings since the move to Bazel come from one 481x321 image on a
GTX 1060. There the GPU loses: a 3x3 blur takes 0.03 ms on the CPU and 0.62 ms
with CUDA, an FFT 3.38 ms against 4.12 ms. The thesis measured the same
operations up to 3000x2000 on an RTX A3000 laptop GPU, and its CUDA FFT took
0.58 ms at 480x320, seven times faster than on the GTX 1060. Without numbers
for current sizes and hardware, no later step can say what it gained. The
runtime switch that picks the GPU only for large images also needs the size
where the GPU starts to win.

The comparison is also unfair to the CPU: almost nothing in the libraries
runs on more than one thread, so a GPU speedup today partly measures that.

Nothing in CI builds with `cuda=true`, so a change on `main` or `cuda` can
break the CUDA build without anyone noticing.

## What the repository has today

- The benchmark reads BSDS500 and the Middlebury stereo set at quarter, half
  and full size (`evaluation/performance/src/main.cpp:46-55`). ETH3D's
  high-resolution images have a setup script
  (`tools/scripts/setup_eth3d.sh:51`) but are not a benchmark data set.
- The CUDA FFT tasks call `cv::cuda::dft` on every run
  (`evaluation/performance/src/gpuFFT.cpp:128`, `:135`, `:159`, `:163`).
  OpenCV's `cv::cuda::createDFT` returns a `cv::cuda::DFT` that keeps its
  plan between calls. Assumed, not measured: plan creation is most of the
  GTX 1060's gap to the thesis.
- The thesis setup is recorded in `evaluation/performance/setups.md:3-11`:
  `eval_performance -r 50 -nt -ns -np -hp` on MDB-Q/H/F, with `-f GPU`.
- CPU threading: `edge/threshold.hpp:81` uses `cv::parallel_for_`; the
  gradient, NMS and detector code does not. `libs/lsd/README.md:461-469`
  documents one detector instance per thread.
- CUDA build: `--//tools/bazel/features:cuda=true` aliases
  `@opencv//:with_cuda`, and the OpenCV overlay takes the toolkit installed
  on the machine through `rules_cuda`
  (`tools/bazel/registry/modules/opencv/4.12.0.bcr.1-LE/overlay/MODULE.bazel:11`,
  `:23-27`). `.github/workflows/ci.yml` installs no toolkit and never sets
  the flag.
- CI runs on a pull request whatever its base branch
  (`.github/workflows/ci.yml:11-12`), so pull requests into `cuda` are
  checked; pushes are checked only on `main` (`:13-14`).

## Options considered

### Option A: benchmark only

Run the existing benchmark on more data and both machines; change no code.
Cheap, but keeps the FFT plan cost in every CUDA number and compares against
a single-threaded CPU. The numbers would mislead every later step.

### Option B: benchmark, fixes and a CPU baseline (recommended)

Add ETH3D and a synthetic 4K frame as data sets, switch the CUDA FFT to a
reused `cv::cuda::DFT`, add a gradient task (Sobel and Gaussian derivative,
CPU and CUDA), and a multi-threaded CPU variant of each task through
`cv::parallel_for_` over image tiles. Add a CI job that builds `cuda=true`
without running it. Moderate cost, and every later milestone reuses it.

### Option C: Option B plus a GPU runner

Also register oxygen or the ZBook as a self-hosted runner so GPU tests run on
every pull request. Deferred: the person decided to revisit the runner before
the GPU edge source, when there is more GPU code to test.

## Recommendation

Option B. It makes the CUDA numbers honest (plan reuse, multi-threaded CPU)
and the data sets match the target sizes: 1920x1080 for the drone's
low-latency mode, up to 4K for the high-accuracy mode. The CI build job is
the cheapest guard the `cuda` branch can have. If the CUDA toolkit turns out
too heavy for a hosted runner, the CI job moves to a later step and the rest
stands.

## Scope and non-goals

- In scope:
  - data sets: ETH3D high-resolution images and a synthetic 1920x1080 and
    3840x2160 frame in the benchmark's provider list;
  - `cv::cuda::DFT` reused across runs in the CUDA FFT tasks;
  - a gradient task (CPU, CPU multi-threaded, CUDA with and without copies);
  - a multi-threaded CPU variant of the blur and FFT tasks;
  - a CI job that installs a CUDA 12.x toolkit and builds
    `//evaluation/performance/...` and `//libs/...` with `cuda=true`, running
    nothing on a GPU;
  - results from oxygen (GTX 1060, CUDA 12.x) and the ZBook 15 Fury G8 (RTX
    A3000 laptop, CUDA 12.x and 13), recorded in
    `evaluation/performance/README.md` with the crossover size per task.
- Not in scope: any GPU code in `libs/` (the runtime switch and GPU gradient
  come next), a self-hosted GPU runner, OpenCL or HIP.

## Risks

- **CUDA toolkit in CI.** It is several GB and may push the job past a
  hosted runner's disk or time. Shows on the first run; the job then caches
  the toolkit or moves to the dev image.
- **Data licenses.** ETH3D is CC BY-NC-SA 4.0 and asks to check its terms before publishing results
  (`tools/scripts/setup_eth3d.sh:16-22`). Only timings are recorded, no
  images; `docs/LICENSES.md` already covers the data sets.
- **Noise in timings.** Laptop GPUs throttle. Each task runs 50 times, as the
  thesis did, and the README records the median with the machine and driver.
- **No golden or recorded contract is touched.** The benchmark has none.

## Open questions

1. Should the synthetic frames be generated at run time or stored? --
   recommended: generated, because a 4K frame stored per format would bloat
   the repository and the content does not matter for timing.
2. Which CUDA version for the CI build job? -- recommended: 12.9, the newest
   that still compiles for the GTX 1060 (compute capability 6.1); CUDA 13 is
   tested by hand on the ZBook.
3. Where should results live? -- recommended: the tables in
   `evaluation/performance/README.md`, so later steps compare against them.

## Next step

- Shape: one change on branch `cuda-m0-measure`, merged into `cuda` by pull
  request. Order: CI build job first (it guards the rest), then the FFT
  fix, the gradient task and CPU variants, then the runs on both machines.
  The runs need a person at oxygen and the ZBook.
- Size and risk: about 1 to 2 weeks; new benchmark code only, no library
  behavior, no recorded contract or golden. Schema `lean`; the default
  model profile.
