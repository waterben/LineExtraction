# Review

## 2026-12-15 -- openspec-verify -- 2bc4285 -- final pass, re-run on HEAD: no CRITICAL, ready to archive

Mode: final (passes 4, last 1333ee6). Re-run so the section names the current HEAD, as openspec-archive requires: the only change since 1333ee6 is the commit that recorded the previous section (this file). Nothing else was re-checked.

### CRITICAL

None. Tasks all ticked; no open or parked decision; no `Deferred:` line.

### WARNING

Carried forward from 1333ee6, unchanged: the self-hosted GPU and Windows jobs have no passing GitHub run (evidence is the manual oxygen and ZBook runs); no test asserts that a CUDA 12 build reports architecture 52.

### Checks

- `openspec validate measure-cuda-baseline --strict`: valid. `make task-format-check`: holds. `tools.planning.decisions open`: nothing open or parked.

## 2026-12-15 -- openspec-verify -- 1333ee6 -- final pass: no CRITICAL, ready to archive with 2 warnings

Mode: final (passes 3, last ea50040), the cap. Model: opus (claude-opus-5-5), profile guarded, as recommended. Base: `origin/cuda`. Diff since ea50040 outside the change folder: `docs/BAZEL.md`, `evaluation/performance/README.md`, and the OpenCV registry module's `overlay/BUILD.bazel`, `patches/cuda13_device_prop.patch` and `source.json`; inside it: `decisions.md`, `proposal.md`, `review.md`, `tasks.md`.

### CRITICAL

None. The finding the 230377b pass recorded as D-013 is settled: task 1.6 and the ZBook tasks 5.2, 5.3, 6.1 to 6.3 are all ticked, with outcomes, and no decision is `open` or `parked`.

### WARNING

- Unproven on GitHub, carried forward: the self-hosted `gpu` and `windows` jobs have never passed in a workflow run (cancelled on 7d57590, skipped since, the runner variables apparently unset). The scenario "test_cuda passes on a Windows GPU runner" and the GPU-job scenarios rest on Ben's manual runs on oxygen (task 1.9's Outcome, commit 7d57590) and the ZBook's `test_cuda` runs through Remote Control (tasks 5.2, 6.1), not on a CI run. The fork scenario has no evidence beyond the `if:` condition.
- Task 6.1's scenario "A CUDA 12 build without the setting is unchanged": the flag defaults to `52`, the value the overlay hard-coded, and the hosted CUDA 12.6 build and the ZBook's CUDA 12.9 `test_cuda` pass, but no test asserts the architecture OpenCV reports.

### SUGGESTION

- `tools/bazel/features/README.md`'s CUDA section lists what the flag affects but does not name `@opencv//:cuda_arch`; `docs/BAZEL.md` does. Still accurate, so no finding.
- Carried forward: rewrap `specs/tooling-cuda-build-ci/spec.md:6`; a CUDA-only `--config` for the two Windows `.bazelrc` settings is untried; `.bazelrc:61` cites the backlog from a comment (predates this change).
- Code review of the overlay change: the `select` over the generated `cuda_<arch>` groups builds with CUDA 13.0 and 12.9; `CUDA_ARCHS` lists 52 to 90, so a device outside it needs the list extended.

### Checks

- `make openspec ARGS='validate measure-cuda-baseline --strict'`: valid. `make task-format-check`: holds. `tools.planning.decisions open`: nothing open or parked. No `Deferred:` line.
- Documents graded in full with `tools.agents.doc_impact --base origin/cuda` (terms from the Impact list plus `cuda_arch`, `CUDA_WINDOWS_RUNNERS`): every `unchanged` document that touches CUDA, Windows, the registry or `.bazelrc` still reads accurately.
- Tests: no C++ test file changed since ea50040. The patched build compiled `eval_performance` and `test_cuda` with CUDA 13.0 and 12.9 here, and `test_cuda` passed 5 of 5 on the ZBook's GPU with both on 9c86fbd, which 1333ee6 only differs from in `tasks.md`.
- CI on 1333ee6: `gate`, hosted CUDA `build` and Windows `cpp` passed.

Next: `openspec-archive`, then Ben's review of the draft pull request.

## 2026-12-14 -- openspec-verify -- ea50040 -- final pass: one CRITICAL recorded as D-013, not ready to archive

Mode: final (passes 2, last eb3008f), the cap. Model: opus (claude-opus-5-5), profile guarded, as recommended. Base: `origin/cuda`. Diff since eb3008f: the change's own `decisions.md` and `review.md` only (the walkthrough's answers and the last report).

### Recorded as decisions

- D-013 (`verify`, `open`): task 1.6 is unticked with no entry holding it, and 5.2, 5.3, 6.1 and 6.2 stay unticked under the parking D-012 -- carried forward from the eb3008f section, still standing. No CRITICAL is reported for it here; `openspec-walkthrough` settles it.

### WARNING

- Decision log: D-012 is `parked` (seen and left on 2026-12-14) and D-013 is `open`; `openspec-archive` refuses while either stands. D-011 was accepted in the walkthrough, so it is dropped.
- Unproven on GitHub, carried forward: the self-hosted `gpu` and `windows` jobs have never passed in a workflow run (cancelled on 7d57590, skipped since); the evidence is Ben's run by hand on oxygen. The fork scenario has no evidence beyond the `if:` condition.

### SUGGESTION

Carried forward from the eb3008f section: rewrap `specs/tooling-cuda-build-ci/spec.md:6`; a CUDA-only `--config` for the two Windows settings is untried; `.bazelrc:61` cites the backlog from a comment (predates this change).

### Checks

- `make openspec ARGS='validate measure-cuda-baseline --strict'`: valid. `make task-format-check`: holds. `tools.planning.decisions check`: clean after D-013 was written.
- Documents graded in full again with `tools.agents.doc_impact --base origin/cuda`: the listing is the eb3008f pass's, and no document changed since, so the grading stands.
- No test rerun: nothing outside the change folder changed since eb3008f.
- Left to CI: ea50040's CUDA `build` and Windows `cpp` were still running when this pass ran; its `gate` passed.

Next: `openspec-walkthrough` for D-013 (and D-012 when the ZBook is available).

## 2026-12-14 -- openspec-verify -- eb3008f -- not ready to archive: 5 tasks unticked; the stale documents are fixed

Mode: delta (passes 1, last 7d57590). Model: opus (claude-opus-5-5), profile guarded, as recommended. Base: `origin/cuda`. Diff since 7d57590: `.bazelrc`, `.github/workflows/cuda-gpu.yml`, `docs/BAZEL.md`, `docs/development/ci.md` and the change's own `proposal.md`, `review.md`, `tasks.md` and `specs/tooling-cuda-build-ci/spec.md`.

### CRITICAL

- Completeness, carried forward from the 7d57590 section and still standing: 1.6, 5.2, 5.3, 6.1 and 6.2 are unticked (5.2 to 6.2 parked under D-012), so the scenario "A CUDA compile error fails the check" and the requirements "The CUDA build follows the compiled architecture" and, for the ZBook, "Measured results are recorded with their setup" are not yet proven.

Dropped since 7d57590: the three stale-document findings. `docs/BAZEL.md:76` now says CUDA was tested on Linux and, with MSVC, on Windows; `docs/BAZEL.md:97` names the release oxygen's GTX 1060 runs, not "the newest"; `docs/development/ci.md:805` no longer calls the Windows job untried.

### WARNING

- Unproven on GitHub, carried forward: the GPU scenarios and the new scenario "test_cuda passes on a Windows GPU runner". On 7d57590 both self-hosted jobs ended `cancelled`, and on eb3008f both were `skipped`; the evidence is Ben's run by hand on oxygen, recorded in task 1.9's Outcome and commit 7d57590. The fork scenario still has no evidence beyond the `if:` condition.
- Decision log, carried forward: D-011 (`open`) and D-012 (`parked`); `openspec-archive` refuses until `openspec-walkthrough` settles them.

Dropped since 7d57590: the unrecorded `.bazelrc` change (task 1.11 records and documents it, and WP-001's `Touches:` now lists `.bazelrc`), the stale `cuda-gpu.yml` comments, and the spec gap (the spec now names `CUDA_WINDOWS_RUNNERS` and has a Windows requirement).

### SUGGESTION

- `specs/tooling-cuda-build-ci/spec.md:6`: the revised Purpose line runs past the file's wrapping; rewrap it.
- `.bazelrc`'s two Windows settings still apply to every Windows build. `docs/BAZEL.md` says so and names a CUDA-only `--config` as untried; trying it needs a Windows machine.
- `.bazelrc:61` cites the backlog's header-warnings item from a comment, which AGENTS.md rules out for comments. It predates this change; fix it separately.

### Checks

- `make openspec ARGS='validate measure-cuda-baseline --strict'`: valid. `make task-format-check`: holds. `tools.planning.decisions open`: D-011, D-012.
- Documents graded in full with `tools.agents.doc_impact --base origin/cuda` (terms from the Impact list plus `CUDA_WINDOWS_RUNNERS`): every `unchanged` document that touches CUDA, Windows or `.bazelrc` (`README.md`, `docs/WSL.md`, `docs/development/local-setup.md`, `docs/internal/backlog.md`, `tools/bazel/features/README.md`) is still accurate.
- No C++ test rerun: the diff since 7d57590 changes comments and documents only; `make lint-actions` and `make lint-spell` passed in task 1.10.
- Left to CI: eb3008f's `gate`, CUDA `build` and Windows `cpp` were still running when this pass ran; pending is not a pass.

Next: `openspec-walkthrough` for D-011 and D-012; the parked tasks need the ZBook, and 1.6 a push to the pull request.

## 2026-12-14 -- openspec-verify -- 7d57590 -- not ready to archive: 5 tasks unticked, 3 stale documents

Mode: first (passes 0). Model: opus (claude-opus-5-5), profile guarded, as recommended. Base: `origin/cuda`.

### CRITICAL

- Completeness: five tasks are unticked: 1.6 (the workflow's failure on a CUDA-only compile error), 5.2 and 5.3 (the ZBook and the crossover), 6.1 and 6.2 (the architecture setting and CUDA 13). 5.2 to 6.2 are parked under D-012; 1.6 needs a push to the open pull request. So the requirements "The CUDA build follows the compiled architecture" (no task carrying `CudaTest.DeviceRunsTheBuiltArchitectures` is done) and "Measured results are recorded with their setup" (the ZBook half) are not yet proven, nor the scenario "A CUDA compile error fails the check".
- Stale document: `docs/BAZEL.md:89` says the pinned CUDA release is "the newest that still compiles for compute capability 6.1"; the pin is now 12.6, the release oxygen runs, so the reason no longer holds.
- Stale document: `docs/BAZEL.md:76` says CUDA was tested "on Linux"; 7d57590 made and checked the CUDA build on Windows (MSVC, CUDA 12.6, `test_cuda` 5 of 5 on oxygen), and the two `.bazelrc` lines that build needs (`build:windows --features=-external_include_paths`, `test:windows --test_env=PATH`) are documented nowhere outside `.bazelrc`.
- Stale document: `docs/development/ci.md:805` says the Windows GPU job is "an attempt: no Windows CUDA build has run before"; Ben reports it ran successfully on oxygen.

### WARNING

- `.bazelrc` changed in 7d57590 outside every task's `Change:` line, and no task or decision records it. It is a build-configuration change for every Windows build, not only the CUDA one: `--features=-external_include_paths` turns external headers back into ordinary includes for MSVC (`/external:` warning handling no longer applies to them), and `--test_env=PATH` passes the caller's whole `PATH` into every Windows test, which costs hermeticity and remote-cache hits. The hosted Windows workflow passed on 7d57590. Record it as a task (openspec-update) and consider scoping both to the CUDA build, if Bazel allows it.
- `.github/workflows/cuda-gpu.yml:10` and `:77` still say the Windows job "has not been shown to work" and that "No Windows CUDA build has run before".
- Spec gap: the requirement "A GPU job runs the CUDA tests on the project's own runners" (`specs/tooling-cuda-build-ci/spec.md`) names only `CUDA_RUNNERS`; the Windows job and `CUDA_WINDOWS_RUNNERS` (task 1.9) are in no requirement or scenario.
- Unproven on GitHub: the GPU scenarios. On 7d57590 both `gpu (self-hosted, Linux, gpu)` and `windows (self-hosted, Windows, gpu)` ended `cancelled`; the evidence that they pass is Ben's run by hand on oxygen, not a workflow run. The fork scenario has no evidence beyond the `if:` condition.
- Decision log: D-011 (`open`, the `ci:self-hosted` skip) and D-012 (`parked`, the ZBook work) stand; `openspec-archive` refuses until `openspec-walkthrough` settles them.

### SUGGESTION

- `specs/tooling-cuda-build-ci/spec.md`'s Purpose still says "on hosted runners without a GPU"; the capability now includes the self-hosted GPU workflow.
- The scenario "A CUDA 12 build without the setting is unchanged" names CUDA 12.9; the pin is 12.6. Revisit when WP-006 runs.
- Task 1.9's Outcome says Windows CUDA is untried; that was true on its date. Record oxygen's result in a new task rather than editing it.

### Checks

- `make openspec ARGS='validate measure-cuda-baseline --strict'`: valid. `make task-format-check`: holds. `tools.planning.decisions open`: D-011, D-012.
- Not rerun: the C++ tests. No path a ticked task's test covers changed since its commit on Linux (7d57590 touches `build:windows`/`test:windows` only), so the recorded results stand.
- CI on 7d57590: `gate`, CUDA `build` (hosted, CUDA 12.6) and the hosted Windows `cpp` passed; the two GPU jobs were cancelled. No `Deferred:` lines.
- No planning reference in the changed files outside the change folder.

Next: `openspec-update` for the stale documents, the `.bazelrc` task and the spec gap, then `openspec-apply`; `openspec-walkthrough` for D-011 and D-012.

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
