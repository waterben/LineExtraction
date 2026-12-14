# Review

## 2026-12-13 -- fresh-context reviewer (task loop) -- 912402e.. -- WP-004 Run the benchmark on drone-size frames and ETH3D

Reviewer: Claude Opus (opus, high effort, profile guarded), read-only.

- fix: `evaluation/performance/README.md` (registry list, "auto-downloaded by Bazel") and `evaluation/README.md` still named only BSDS500 and MDB. Fixed.
- fix: the README promised the same pixels on every machine while the frame used anti-aliased drawing, a fractional ellipse angle and `RNG::NORMAL` noise, which also clamped to non-negative values. Fixed: integer-only drawing (`cv::LINE_8`, whole-degree angles) and integer noise in [-4, 4]; the README says "from the same OpenCV".
- fix: the provider handed out data sharing the cached frame's pixels, which a task writing into its input could change for later runs. Fixed: it hands out a copy.
- decide: ETH3D images named by file name alone could collide across scenes and overwrite each other's results. Recorded as D-009.

## 2026-12-13 -- fresh-context reviewer (task loop) -- 40fc5ae.. -- WP-003 Compare the GPU with a multi-threaded CPU and add the gradient

Reviewer: Claude Opus (opus, high effort, profile guarded), read-only.

- fix: a code fence in `evaluation/performance/README.md` had text after its closing backticks, so the rest of the file rendered as code. Fixed.
- fix: `parallelDft` allocated three full spectra on every timed run (about 66 MB each at 4K), and the banded filters a band copy and output per band, costs the single-threaded tasks do not pay, which would move the crossover in CUDA's favor. Fixed: `DftBuffers` and `BandBuffers` are owned by the MT tasks and reused; the band copy is gone, each band filtered as an isolated region (`cv::BORDER_ISOLATED`), which takes the same fixed-point path and keeps the tests at `NORM_INF` 0.
- fix: a kernel size giving a radius of 0 (Sobel 1 or Scharr, a blur size of 0) would silently take the non-bit-exact path. Fixed: both helpers assert their kernel size, held by `RejectsAKernelWithoutRadius`.

## 2026-12-13 -- fresh-context reviewer (task loop) -- 47d704f.. -- WP-002 Reuse the CUDA FFT plan

Reviewer: Claude Opus (opus, high effort, profile guarded), read-only.

- fix: `cv::cuda::createDFT(size, 0)` builds a real-to-complex plan, and its `compute` asserts on the benchmark's 2-channel input; `cv::cuda::dft` added `cv::DFT_COMPLEX_INPUT` itself. On a GPU both CUDA FFT tasks and `ReusedDftMatchesCpu` would have thrown. Fixed: the plan is made with `cv::DFT_COMPLEX_INPUT` at all three sites, the same complex-to-complex transform the old call ran. No GPU here, so the fix is compiled, not run (D-003).
- Noted, not counted: the new `dft_` members had no `{}` initializer, unlike the file's other classes; given one with the fix.

## 2026-12-13 -- fresh-context reviewer (task loop) -- aae5a29.. -- WP-001 Compile the CUDA build in CI

Reviewer: Claude Opus (opus, high effort, profile guarded), read-only.

- fix: the workflow's `run:` steps ran as `bash -e` without `pipefail`, so a failed `grep` or `curl` before a pipe passed. Fixed: `defaults: run: shell: bash`.
- decide: the job keeps a hosted runner and `ci:self-hosted` skips it, against the spec's "every pull request". Recorded as D-006; the comment and `docs/development/ci.md`'s Runners section now give the real reason.
- fix: `docs/development/ci.md` and `docs/BAZEL.md` copied the CUDA version from the workflow. Fixed: both name the workflow's `CUDA_PACKAGE_VERSION` instead.
- fix: the `ci.md` row left out `.bazelversion` from the trigger paths. Fixed.
- decide: the Bazel cache is saved on `main` only, so runs on pull requests into `cuda` build cold. Recorded as D-007.
- decide: task 1.1 is ticked before its workflow run and its deliberate compile error are observed. Recorded as D-008.
- fix (maintainability): the workflow copies two steps of `.github/actions/setup` without saying why. Fixed: a comment states why the action is not used.

## WP-001 second pass (tasks 1.3 to 1.5) -- 2026-12-14

- CRITICAL fixed: a `labeled` trigger on `cuda.yml` would cancel the build in flight and leave a skipped check; the GPU job moved to `cuda-gpu.yml`, the only workflow with the label event, and `cuda.yml` lost `labeled`.
- WARNING fixed: the GPU workflow installs only `bazel`, checks out without persisting credentials, and its doc says Bazel's output base stays in the runner's home.
- WARNING fixed: the spec states the `ci:self-hosted` skip; D-011 stays open for a person to settle.
- WARNING fixed: the docs say the label stays in force for later pushes.
- SUGGESTION taken: the hardcoded CUDA version in the workflow header was removed; `nvcc` on the runner's PATH, and the paths-free `ci:gpu` run, are documented.
- SUGGESTION left: the doubled `ci:self-hosted` row in `ci.md` predates this change; the `CUDA_VERSION` single-dot substitution fits a `major.minor` pin.
