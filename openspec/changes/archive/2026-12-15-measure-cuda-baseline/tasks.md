# Tasks

## 1. WP-001 Compile the CUDA build in CI

Depends: none
Covers: CI compiles the CUDA build on pull requests that touch it; A GPU job runs the CUDA tests on the project's own runners; The CUDA test builds and runs on Windows
Touches: `.bazelrc`, `.github/workflows/cuda.yml`, `.github/workflows/cuda-gpu.yml`, `docs/development/ci.md`, `docs/BAZEL.md`, `containers/packages/toolchain.env`, `openspec/changes/measure-cuda-baseline/specs/tooling-cuda-build-ci/spec.md`

- [x] 1.1 Build the libraries and the benchmark with CUDA 12.9 on a hosted runner for pull requests that touch them
  - Test: none -- a workflow has no unit test; its first run on this change's pull request, which changes `evaluation/performance/`, is the check, and a deliberate CUDA-only compile error pushed and reverted once shows it can fail
  - Change: `.github/workflows/cuda.yml`
  - Validate: `make lint-actions`, `make lint-yaml`
  - Outcome: 2026-12-13: `make lint-actions` passed (actionlint with shellcheck); `make lint-yaml` passed, its only warning in `openspec/schemas/lean/schema.yaml`, untouched; `tools/quality/lint_contract_test.sh` passed. The contract test rejects a dotted version literal in a workflow, so the workflow names CUDA only as NVIDIA's package suffix `12-9` and derives `/usr/local/cuda-12.9` from it, and trusts NVIDIA's repository through its signing key rather than the versioned keyring package (D-005). Not run yet: the workflow's first run and the deliberate compile error, which need this change's pull request.
- [x] 1.2 Document the CUDA workflow where CI and the CUDA flag are described
  - Test: none -- documentation only
  - Change: `docs/development/ci.md`, `docs/BAZEL.md`
  - Validate: `make lint-spell`
  - Outcome: 2026-12-13: `make lint-spell` passed. `docs/development/ci.md` gains the workflow's row and its line in the `ci:skip` list; `docs/BAZEL.md`'s CUDA section says what CI builds and with which CUDA.
- [x] 1.3 Read the CUDA version the CUDA workflow installs from the toolchain file
  - Test: none -- a pin moves to its single source; `tools/quality/lint_contract_test.sh` holds workflows to `containers/packages/toolchain.env`, and the workflow's run on the pull request is the check
  - Change: `containers/packages/toolchain.env`, `.github/workflows/cuda.yml`, `docs/BAZEL.md`, `docs/development/ci.md`
  - Validate: `make lint-actions`, `make lint-yaml`, `bash tools/quality/lint_contract_test.sh`, `make lint-spell`
  - Outcome: 2026-12-14: `containers/packages/toolchain.env` gains `CUDA_VERSION=12.9`; the workflow reads it into the environment and derives the apt package suffix and toolkit path from it, so the version is written once. `make lint-actions`, `make lint-yaml`, `bash tools/quality/lint_contract_test.sh` and `make lint-spell` passed. Not run: the workflow on GitHub.
- [x] 1.4 Run `test_cuda` on the project's own GPU runners, chosen by label
  - Test: none -- a workflow has no unit test; its first run on a runner Ben registers is the check, and a pull request from a fork carrying the label must start no job
  - Change: `.github/workflows/cuda-gpu.yml`, `.github/workflows/cuda.yml`, `docs/development/ci.md`, `docs/BAZEL.md`
  - Validate: `make lint-actions`, `make lint-yaml`, `bash tools/quality/lint_contract_test.sh`, `make lint-spell`
  - Outcome: 2026-12-14: a `gpu` job in its own workflow, `cuda-gpu.yml` (the review found a label event on `cuda.yml` would cancel its build and leave a skipped check), runs `//evaluation/performance:test_cuda` on the runner label lists in the repository variable `CUDA_RUNNERS`, only for a `ci:gpu` pull request or a manual run from this repository, and installs nothing system-wide; it is skipped under `ci:self-hosted` (D-011). `make lint-actions`, `python3 -m tools.ci.workflows check`, `make lint-yaml`, the contract test and `make lint-spell` passed. Not run: the job on a registered runner, and a fork pull request with the label.
- [x] 1.5 Save the CUDA workflow's Bazel cache from the cuda branch as well as main
  - Test: none -- a workflow has no unit test; a second run on a pull request into `cuda`, after one push to `cuda`, restoring the cache is the check
  - Change: `.github/workflows/cuda.yml`, `docs/development/ci.md`
  - Validate: `make lint-actions`, `make lint-yaml`, `make lint-spell`
  - Outcome: 2026-12-14: the cache is saved on `main` and `cuda`; `make lint-actions`, `make lint-yaml` and `make lint-spell` passed. Not run: the restoring second run on GitHub.
- [x] 1.6 Observe the CUDA workflow's first run on the pull request and its failure on a CUDA-only compile error
  - Test: none -- this is the check task 1.1 owes: the workflow starts on this change's pull request into `cuda`, passes, and a deliberate compile error inside `#ifdef ENABLE_CUDA` in `evaluation/performance/src/gpuFFT.cpp` pushed once makes it fail while the build without the flag stays green; the error is then reverted
  - Change: `.github/workflows/cuda.yml`
  - Validate: none -- needs the change's pull request, which only a person's request opens, and Ben or a later run to push and revert the error and read the result on GitHub
  - Outcome: 2026-12-14: the workflow's first run on pull request 54 passed with CUDA 12.6 (hosted `build` job). A deliberate `static_assert(false)` inside `#ifdef ENABLE_CUDA` in `gpuFFT.cpp` (c85405b) made the `build` job fail while the `gate` and the Windows `cpp` job, which compile without the flag, passed; the error was then reverted. The job's annotation read only "Process completed with exit code 1", so that the build step failed on this assert is inferred from the passing runs before and without the flag, not read from the compiler log. Locally the same assert failed a CUDA 12.9 build and not the build without the flag.
- [x] 1.7 Pin the CUDA release the hosted build installs to 12.6, the release oxygen runs
  - Test: none -- a pin moves; NVIDIA's apt repository lists every package the workflow installs at 12.6 (`cuda-nvcc-12-6` 12.6.85, `cuda-cudart-dev-12-6`, `cuda-cccl-12-6`, `libcublas-dev-12-6`, `libcufft-dev-12-6`, `libnpp-dev-12-6`), and the workflow's run on the pull request is the check
  - Change: `containers/packages/toolchain.env`, `.github/workflows/cuda.yml`, `docs/BAZEL.md`, `openspec/changes/measure-cuda-baseline/specs/tooling-cuda-build-ci/spec.md`
  - Validate: `make lint-actions`, `make lint-yaml`, `bash tools/quality/lint_contract_test.sh`, `make lint-spell`
  - Outcome: 2026-12-14: `CUDA_VERSION=12.6`; comments, the spec and `docs/BAZEL.md` no longer name 12.9. Oxygen compiled and ran this change's CUDA build with 12.6.85. Not run here: the CUDA build of CI's command with 12.6 (this session has 12.9 installed), and the workflow on GitHub.
- [x] 1.8 Document what a GPU runner such as oxygen needs
  - Test: none -- documentation only
  - Change: `docs/development/ci.md`
  - Validate: `make lint-spell`
  - Outcome: 2026-12-14: a "Setting up a GPU runner" subsection under GPU runners lists the labels, `nvidia-smi` and `nvcc` on the runner's `PATH`, the C++ toolchain, and the toolkit's GPU support.
- [x] 1.9 Try the CUDA test on Windows GPU runners
  - Test: none -- a workflow has no unit test; its first run on a Windows runner Ben registers is the check, and it may fail where OpenCV's CUDA modules compile
  - Change: `.github/workflows/cuda-gpu.yml`, `docs/development/ci.md`
  - Validate: `make lint-actions`, `python3 -m tools.ci.workflows check`, `bash tools/quality/lint_contract_test.sh`, `make lint-spell`
  - Outcome: 2026-12-14: a `windows` job, run on the labels in the repository variable `CUDA_WINDOWS_RUNNERS` under the same gates as `gpu`; the checks listed under Validate passed. Not run on GitHub: the job on a Windows runner. Later the same day Ben reported, and commit 7d57590 states, that `//evaluation/performance:test_cuda` passes 5 of 5 on oxygen's GTX 1060 with CUDA 12.6 and MSVC, built by hand with the two `.bazelrc` lines that commit adds (task 1.11); the run on a GitHub-started job is not yet seen.
- [x] 1.10 Correct the documents the Windows result and the CUDA 12.6 pin left stale
  - Test: none -- documentation and comments only
  - Change: `docs/BAZEL.md`, `docs/development/ci.md`, `.github/workflows/cuda-gpu.yml`
  - Validate: `make lint-actions`, `make lint-spell`; the text names the CUDA release `CUDA_VERSION` pins without saying why it is the newest, says CUDA was tested on Linux and on Windows with MSVC, and no longer calls the Windows job untried
  - Outcome: 2026-12-14: `docs/BAZEL.md` names the release the GTX 1060 runs without calling it the newest, and says CUDA was tested on Linux and on Windows with MSVC; `docs/development/ci.md` and the `cuda-gpu.yml` comments no longer call the Windows job untried. `make lint-actions`, `make lint-spell`, `python3 -m tools.ci.workflows check` and the contract test passed.
- [x] 1.11 Document the two Windows settings the CUDA build needs, and what they cost every Windows build
  - Test: none -- documentation only; `test_cuda` passing on a Windows runner (task 1.9) is the check for the settings themselves
  - Change: `docs/BAZEL.md`, `.bazelrc`
  - Validate: `make lint-spell`; `.bazelrc`'s comments and `docs/BAZEL.md` say that `--features=-external_include_paths` turns off external-include handling and `--test_env=PATH` passes the caller's whole PATH into every Windows test, and whether Bazel can scope them to a CUDA build
  - Outcome: 2026-12-14: `.bazelrc` comments say what each Windows setting costs, and `docs/BAZEL.md` has a paragraph on both and on the hardware they were checked with. `docs/BAZEL.md` says a separate `--config` could scope them to CUDA builds, at the cost of changing how a CUDA build on Windows is started, and that it is untried; scoping itself was not done, since it cannot be verified without a Windows machine; `make lint-spell` passed.

## 2. WP-002 Reuse the CUDA FFT plan

Depends: none
Covers: The CUDA FFT reuses its plan
Touches: `openspec/config.yaml`, `evaluation/performance/src/gpuFFT.cpp`, `evaluation/performance/tests/test_cuda.cpp`, `evaluation/performance/README.md`

- [x] 2.1 Allow the evaluation- prefix in the capability naming rule
  - Test: none -- a planning rule's wording; no check reads it
  - Change: `openspec/config.yaml`
  - Validate: `make openspec-validate`
  - Outcome: 2026-12-13: `make openspec-validate` passed (1 change, strict). The rule now lists `evaluation-` beside `tooling-`.
- [x] 2.2 Time the CUDA FFT with a plan kept between runs
  - Test: `evaluation/performance/tests/test_cuda.cpp::CudaTest.ReusedDftMatchesCpu` -- fails today because the test does not exist and nothing runs a `cv::cuda::DFT` twice with its plan kept
  - Change: `evaluation/performance/src/gpuFFT.cpp`, `evaluation/performance/tests/test_cuda.cpp`, `evaluation/performance/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //evaluation/performance:test_cuda`, `bazel build --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance`
  - Outcome: 2026-12-13: red not observed: this session has no GPU, so `test_cuda` compiles and skips every case (D-003); the red was the test's absence. Both CUDA FFT tasks now make a `cv::cuda::DFT` with `cv::cuda::createDFT` in `prepareImpl` and call its `compute` on every run; `FFT Cuda NT` waits for the null stream so it times the transform, not its launch. With CUDA 12.9 installed here from NVIDIA's packages: `bazel test --//tools/bazel/features:cuda=true //evaluation/performance:test_cuda` passed, its 4 cases skipped (no CUDA device); `bazel build --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance` passed. The CI workflow's own command, `bazel build --//tools/bazel/features:cuda=true //libs/... //evaluation/performance/...`, passed here too (1414 actions, 11 minutes cold on 4 cores), and failed as it should with a `static_assert(false)` put inside `#ifdef ENABLE_CUDA` in `gpuFFT.cpp`, while the build without the flag passed; the assert was removed again (D-008). After the review's fix (plans made with `cv::DFT_COMPLEX_INPUT`), `test_cuda` passed again with its cases skipped and the CUDA `eval_performance` build passed. `GpuMat` results first run on a GPU in task 5.1.

## 3. WP-003 Compare the GPU with a multi-threaded CPU and add the gradient

Depends: WP-002
Covers: Every CPU task in the GPU comparison has a single-threaded and a multi-threaded variant; The GPU gradient is benchmarked against the CPU's
Touches: `evaluation/performance/support/`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/tests/test_parallel_bands.cpp`, `evaluation/performance/tests/test_cuda.cpp`, `evaluation/performance/src/gpuConv.cpp`, `evaluation/performance/src/gpuFFT.cpp`, `evaluation/performance/src/gpuGradient.cpp`, `evaluation/performance/README.md`

- [x] 3.1 Blur and Sobel an image in parallel bands with the whole-image result
  - Test: `evaluation/performance/tests/test_parallel_bands.cpp::ParallelBands.BlurEqualsWholeImage` and `::ParallelBands.SobelEqualsWholeImage` -- fail today because there is no band-parallel helper and no test target
  - Change: `evaluation/performance/support/parallel_bands.hpp`, `evaluation/performance/support/BUILD.bazel`, `evaluation/performance/tests/test_parallel_bands.cpp`, `evaluation/performance/BUILD.bazel`
  - Validate: `bazel test //evaluation/performance:test_parallel_bands`
  - Outcome: 2026-12-13: red observed: with `support/parallel_bands.hpp` empty, `bazel test //evaluation/performance:test_parallel_bands` failed to compile (`'lsfm' has not been declared`, `'SingleThreadScope' does not name a type`), the reason the task gave, for 3.1 to 3.3 at once. The first green attempt filtered each band as a region of the image; `SobelEqualsWholeImage` passed but `BlurEqualsWholeImage` differed by 1 at about 16% of the pixels, because `cv::GaussianBlur` takes its fixed-point 8-bit path only for a whole image, not a region (`smooth.dispatch.cpp`). Each band is now filtered as the region with a kernel radius of rows above and below, isolated (`cv::BORDER_DEFAULT | cv::BORDER_ISOLATED`, which also takes the fixed-point path), and cropped; both tests then passed, `NORM_INF` 0. After the review the helpers keep their band buffers and the FFT's intermediate spectra between calls (`BandBuffers`, `DftBuffers`), the tests run each helper twice on one set of buffers, and `RejectsAKernelWithoutRadius` holds the new kernel-size checks: it failed with the checks removed (both `EXPECT_THROW`s: throws nothing) and passed with them. The Sobel test compares `CV_32F` derivatives, the depth the gradient tasks of 3.5 time. `bazel test //evaluation/performance:test_parallel_bands` passed (4 threads, 4 bands).
- [x] 3.2 Spread the FFT's row and column passes over threads with the single-threaded spectrum
  - Test: `evaluation/performance/tests/test_parallel_bands.cpp::ParallelBands.DftMatchesSingleThreaded` -- fails today because there is no parallel FFT helper
  - Change: `evaluation/performance/support/parallel_bands.hpp`, `evaluation/performance/tests/test_parallel_bands.cpp`
  - Validate: `bazel test //evaluation/performance:test_parallel_bands`
  - Outcome: 2026-12-13: red observed with 3.1's (no helper). `DftMatchesSingleThreaded` passed once `parallelDft` ran `cv::DFT_ROWS` on bands, transposed, and repeated; `bazel test //evaluation/performance:test_parallel_bands` passed.
- [x] 3.3 Pin OpenCV to one thread for a single-threaded task and restore the count afterwards
  - Test: `evaluation/performance/tests/test_parallel_bands.cpp::ParallelBands.SingleThreadScopeRestoresThreadCount` -- fails today because there is no scope that pins the thread count
  - Change: `evaluation/performance/support/parallel_bands.hpp`, `evaluation/performance/tests/test_parallel_bands.cpp`
  - Validate: `bazel test //evaluation/performance:test_parallel_bands`
  - Outcome: 2026-12-13: red observed with 3.1's (no `SingleThreadScope`). `SingleThreadScopeRestoresThreadCount` passed; `bazel test //evaluation/performance:test_parallel_bands` passed.
- [x] 3.4 Time the CPU blur and FFT single-threaded and multi-threaded
  - Test: none -- registers benchmark tasks over the helpers 3.1 to 3.3 test; the benchmark's task registry has no unit test
  - Change: `evaluation/performance/src/gpuConv.cpp`, `evaluation/performance/src/gpuFFT.cpp`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/README.md`
  - Validate: `bazel build //evaluation/performance:eval_performance`, `bazel build --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance`
  - Outcome: 2026-12-13: the GPU comparison's blur and FFT CPU tasks are now `Conv CPU ST <k>` and `FFT CPU ST`, wrapped in `SingleThreadedTask` (in `performance_test.hpp`), which pins OpenCV to one thread around the warmup and the timed runs, and `Conv CPU MT <k>` and `FFT CPU MT`, over the helpers of 3.1 and 3.2; the CPU tasks were renamed from `Conv CPU <k>` and `FFT CPU`, so their recorded name says how many threads ran. `eval_performance` depends on `//evaluation/performance/support`. `bazel build //evaluation/performance:eval_performance` passed; `bazel build --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance` passed (CUDA 12.9 here); `make lint-cpp` passed; `clang-format --dry-run --Werror` (the pinned one, `uv run`) passed on every changed C++ file. Not run: the benchmark itself, which registers the GPU tests only in a CUDA build, whose CUDA tasks need a device (task 5.1).
- [x] 3.5 Time a CUDA Sobel gradient, with and without transfers, beside the CPU's single- and multi-threaded
  - Test: `evaluation/performance/tests/test_cuda.cpp::CudaTest.SobelMatchesCpu` -- fails today because the test does not exist and no CUDA gradient is timed
  - Change: `evaluation/performance/src/gpuGradient.cpp`, `evaluation/performance/tests/test_cuda.cpp`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true //evaluation/performance:test_cuda`, `bazel build //evaluation/performance:eval_performance`
  - Outcome: 2026-12-13: red not observed: no GPU here, so `SobelMatchesCpu` compiles and skips (D-003); the red was the test's absence. New `src/gpuGradient.cpp`: `Gradient CPU ST` (whole-image `cv::Sobel` x and y to `CV_32F`, pinned to one thread), `Gradient CPU MT` (banded), `Gradient Cuda` (upload, both `cv::cuda::createSobelFilter` filters, both downloads) and `Gradient Cuda NT` (filters only, then a wait on the null stream), registered as the `GPU Gradient` test in a CUDA build. `createSobelFilter` from `CV_8UC1` to `CV_32FC1` is a supported pair in opencv_contrib's `SeparableLinearFilter` (row filter from 8-bit, column filter to float). `bazel test --//tools/bazel/features:cuda=true //evaluation/performance:test_cuda` passed, its 5 cases skipped (no CUDA device); `bazel build //evaluation/performance:eval_performance` passed. The README lists the new module, the `CPU ST`/`CPU MT` pair and `test_parallel_bands`.

## 4. WP-004 Run the benchmark on drone-size frames and ETH3D

Depends: WP-003
Covers: The benchmark runs on the drone's frame sizes
Touches: `evaluation/performance/support/`, `evaluation/performance/tests/test_providers.cpp`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/src/main.cpp`, `resources/datasets/BUILD.bazel`, `evaluation/performance/README.md`, `resources/README.md`

- [x] 4.1 Provide reproducible synthetic 1920x1080 and 3840x2160 frames
  - Test: `evaluation/performance/tests/test_providers.cpp::Providers.SyntheticFramesHaveSizeAndRepeat` -- fails today because there is no synthetic provider
  - Change: `evaluation/performance/support/providers.hpp`, `evaluation/performance/support/BUILD.bazel`, `evaluation/performance/tests/test_providers.cpp`, `evaluation/performance/BUILD.bazel`
  - Validate: `bazel test //evaluation/performance:test_providers`
  - Outcome: 2026-12-13: red observed: with `support/providers.hpp` empty, `bazel test //evaluation/performance:test_providers` failed to compile (`'lsfm' has not been declared`), the reason the task gave, for 4.1 and 4.2 at once. `SyntheticFrameProvider` gives one `syntheticFrame` per provider, drawn from a fixed seed (rectangles, ellipses and lines on a gradient, mild noise), in a new `support:providers` library. `SyntheticFramesHaveSizeAndRepeat` checks both sizes, 8-bit, one frame per pass, the same pixels after a rewind and a non-constant frame; `SyntheticFrameIsTheSameInAnotherProvider` checks another provider of the same size draws the same frame. After the review the frame is drawn with integer operations only and handed out as a copy; `bazel test //evaluation/performance:test_providers` passed again.
- [x] 4.2 Provide the downloaded ETH3D images, and nothing when they are absent
  - Test: `evaluation/performance/tests/test_providers.cpp::Providers.MissingEth3dIsEmpty` -- fails today because there is no ETH3D provider
  - Change: `evaluation/performance/support/providers.hpp`, `evaluation/performance/tests/test_providers.cpp`
  - Validate: `bazel test //evaluation/performance:test_providers`
  - Outcome: 2026-12-13: red observed with 4.1's (no provider). `makeEth3dProvider` parses each `<scene>/images` below the root and returns an empty provider named `ETH3D` when the root is absent; `MissingEth3dIsEmpty` passed. `bazel test //evaluation/performance:test_providers` passed.
- [x] 4.3 List the synthetic and ETH3D providers in the benchmark's defaults
  - Test: none -- `getDefaultProvider` in `main.cpp` has no unit test; the providers it adds are tested by 4.1 and 4.2
  - Change: `evaluation/performance/src/main.cpp`, `evaluation/performance/BUILD.bazel`, `resources/datasets/BUILD.bazel`, `evaluation/performance/README.md`, `resources/README.md`
  - Validate: `bazel build //evaluation/performance:eval_performance`, `make lint-cpp`
  - Outcome: 2026-12-13: `getDefaultProvider` adds the two synthetic providers first, in every run (so a run without any download still has data), and the ETH3D provider beside MDB in both the runfiles and the standalone branch; `//resources/datasets:eth3d` is a new filegroup of each scene's `images/` (the README already named it, but it did not exist), a data dependency of `eval_performance`. `main.cpp` keeps its CRLF line endings. `bazel build //evaluation/performance:eval_performance` passed, and with `--//tools/bazel/features:cuda=true` too; `make lint-cpp` passed; buildifier passed on the three BUILD files; the pinned clang-format passed. The benchmark itself was not run here: its GPU tests need a CUDA device (task 5.1).
- [x] 4.4 Name each ETH3D image by its scene and file, so scenes with the same file name keep separate result rows
  - Test: `evaluation/performance/tests/test_providers.cpp::Providers.Eth3dImagesAreNamedByScene` -- fails today because the provider names every image by its file name alone, so two scenes with an image of the same name give the same name twice
  - Change: `evaluation/performance/support/providers.hpp`, `evaluation/performance/tests/test_providers.cpp`, `evaluation/performance/README.md`
  - Validate: `bazel test //evaluation/performance:test_providers`, `bazel build //evaluation/performance:eval_performance`
  - Outcome: 2026-12-14: red first (`Providers.Eth3dImagesAreNamedByScene` failed on the bare file names), then `Eth3dProvider` in `support/providers.hpp` walks the scenes in name order and names each image `<scene>/<file>`; `bazel test //evaluation/performance:test_providers` and `bazel build //evaluation/performance:eval_performance` passed; README updated. Run without CUDA; the benchmark itself was not run here.

## 5. WP-005 Measure on oxygen and the ZBook

Depends: WP-002, WP-003, WP-004
Covers: Measured results are recorded with their setup
Touches: `evaluation/performance/README.md`

- [x] 5.1 Record the GPU comparison measured on oxygen's GTX 1060 with CUDA 12.6, from the default PTX build and a native sm_61 build, with `test_cuda` passing there
  - Test: `evaluation/performance/tests/test_cuda.cpp` -- `CudaTest.ReusedDftMatchesCpu` and `CudaTest.SobelMatchesCpu` had only been compiled, by CI; they first ran on a GPU at oxygen, where all 5 cases pass in both builds
  - Change: `evaluation/performance/README.md`
  - Validate: `make lint-spell` -- the measurement itself was run by a person at oxygen with `bazel test --//tools/bazel/features:cuda=true //evaluation/performance:test_cuda` and `bazel run -c opt --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance -- -r 50 -hp -co -f GPU`, once as built and once with `--@@rules_cuda+//cuda:archs=sm_61` (the root module does not depend on rules_cuda, so the flag needs its canonical name), and handed over as `m0-oxygen.tar.gz` in the project files; the flag reaches OpenCV's kernels (51 sm_61 objects, no PTX), and oxygen has CUDA 12.6, not 12.9
  - Outcome: 2026-12-14: `evaluation/performance/README.md` gains a Measured results section with oxygen's setup, `test_cuda`'s 5 of 5, and the means of the default and `sm_61` builds at BSDS500, 1920x1080 and 3840x2160, from `m0-oxygen-results.md`; the claim that the native build differs little is that file's, from the 2-run means, not a repeated measurement. `make lint-spell` passed.
- [x] 5.2 Record the GPU comparison measured on the ZBook's RTX A3000 with CUDA 12.9, from the default PTX build and a native sm_86 build
  - Test: none -- a measurement, recorded as documentation
  - Change: `evaluation/performance/README.md`
  - Validate: none -- needs a person at the ZBook to run `test_cuda` and the benchmark as in 5.1, with `--@@rules_cuda+//cuda:archs=sm_86` for the native build, and hand over the output
  - Outcome: 2026-12-15: a Remote Control session on the ZBook (i7-11850H, RTX A3000, driver 580.196.07, Ubuntu 22.04.5) ran `test_cuda` with CUDA 12.9.86: 5 of 5 in the default build and in the `sm_86` build; the benchmark ran in both, and `evaluation/performance/README.md` records the means, the setup, and how much the rows varied between the runs (CPU rows 10 to 30 % apart, with the powersave governor and a virus scanner running). `make lint-spell` passed.
- [x] 5.3 State each task's crossover frame size on both machines, each with the CUDA version it ran
  - Test: none -- derived from the recorded means
  - Change: `evaluation/performance/README.md`
  - Validate: `make lint-spell`
  - Outcome: 2026-12-15: the README states, from the default-build means, where the GPU is ahead of the multi-threaded CPU for each task, on oxygen (CUDA 12.6) and on the ZBook (CUDA 12.9), with and without the transfer; a crossover is only known to lie between measured sizes (0.15, 2.1 and 8.3 MP). `make lint-spell` passed.

## 6. WP-006 Build and measure with CUDA 13

Depends: WP-005
Covers: The CUDA build follows the compiled architecture; Measured results are recorded with their setup
Touches: `tools/bazel/registry/modules/opencv/4.12.0.bcr.1-LE/`, `MODULE.bazel.lock`, `docs/BAZEL.md`, `evaluation/performance/README.md`

- [x] 6.1 Let a build name the CUDA architecture OpenCV reports, so a CUDA 13 build, whose oldest target is compute capability 7.5, passes `DeviceRunsTheBuiltArchitectures`
  - Test: `evaluation/performance/tests/test_cuda.cpp::CudaTest.DeviceRunsTheBuiltArchitectures` -- fails today on a CUDA 13 build, or the build fails, because the overlay hard-codes architecture 52, CUDA 12's default, which CUDA 13 cannot compile for
  - Change: `tools/bazel/registry/modules/opencv/4.12.0.bcr.1-LE/overlay/BUILD.bazel`, `tools/bazel/registry/modules/opencv/4.12.0.bcr.1-LE/source.json`, `MODULE.bazel.lock`, `docs/BAZEL.md`
  - Validate: `bazel build --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance`, `bazel test --//tools/bazel/features:cuda=true //evaluation/performance:test_cuda`
  - Outcome: 2026-12-15: `@opencv//:cuda_arch` (default `52`, so a CUDA 12 build is unchanged) sets the architecture OpenCV is built for and reports; `docs/BAZEL.md` names it beside `--@@rules_cuda+//cuda:archs`. With CUDA 13.0.88 and both flags at 86, `//evaluation/performance:eval_performance` and `:test_cuda` build in this session (no GPU here); with CUDA 12.9 and no flags they build too. On the ZBook, an equivalent local patch made `test_cuda` pass 5 of 5 with CUDA 13.0 and with CUDA 12.9. The committed patch (9c86fbd) then passed `test_cuda` 5 of 5 on the ZBook's A3000 with CUDA 13.0 (`--@opencv//:cuda_arch=86` and `--@@rules_cuda+//cuda:archs=sm_86`) and with CUDA 12.9 and no architecture flags.
- [x] 6.2 Record the GPU comparison measured on the ZBook with CUDA 13 beside its CUDA 12.9 results
  - Test: none -- a measurement, recorded as documentation
  - Change: `evaluation/performance/README.md`
  - Validate: none -- needs a person at the ZBook with CUDA 13 installed to run `test_cuda` and the benchmark as in 5.2 and hand over the output
  - Outcome: 2026-12-15: the ZBook ran the benchmark with CUDA 12.9 and CUDA 13.0, both native `sm_86` builds; `evaluation/performance/README.md` records the two columns and that the kernels differ by 0 to 10 % while the CPU rows, which CUDA cannot affect, moved 10 to 40 % with the laptop. That run used an equivalent local patch; the committed patch passes `test_cuda` on the same machine with both toolkits (task 6.1), and was not benchmarked again.
- [x] 6.3 Let OpenCV's CUDA core module compile with CUDA 13, whose `cudaDeviceProp` no longer has `clockRate`, `memoryClockRate`, `kernelExecTimeoutEnabled`, `computeMode` or `maxTexture1DLinear`
  - Test: `evaluation/performance/tests/test_cuda.cpp::CudaTest.DeviceRunsTheBuiltArchitectures` -- on a CUDA 13 build with architecture 86, the build of `@opencv//:core` fails today in `modules/core/src/cuda_info.cpp` (nine errors), so no test runs
  - Change: `tools/bazel/registry/modules/opencv/4.12.0.bcr.1-LE/source.json`, `tools/bazel/registry/modules/opencv/4.12.0.bcr.1-LE/patches/cuda13_device_prop.patch`, `MODULE.bazel.lock`
  - Validate: `bazel build --//tools/bazel/features:cuda=true @opencv//:core`, `bazel test --//tools/bazel/features:cuda=true //evaluation/performance:test_cuda` with CUDA 13 on the ZBook
  - Outcome: 2026-12-15: `patches/cuda13_device_prop.patch` reads the six removed `cudaDeviceProp` members through `cudaDeviceGetAttribute`, and `source.json` lists it with its hash; the OpenCV core and contrib CUDA modules then compile with CUDA 13.0.88, and with CUDA 12.9 (builds of `eval_performance` and `test_cuda`). The three further reads in `printInfo` were found by the first build, not the ZBook list. After editing the local registry, `bazel shutdown` is needed.
