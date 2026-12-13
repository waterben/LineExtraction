# Review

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
