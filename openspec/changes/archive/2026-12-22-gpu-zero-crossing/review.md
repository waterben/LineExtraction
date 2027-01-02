# Review

## 2026-12-22 -- openspec-verify -- 89bc15b -- no CRITICAL, 4 WARNING, 9 SUGGESTION

Mode `first`: no earlier pass. Base: `origin/cuda` at 7654492, fetched; the branch
is not behind it. Recommended for verify: opus (claude-opus-5-5, effort medium);
this turn runs claude-opus-5-6. This pass built nothing and ran no test; its
`license-check` did run one `bazel cquery`.

- WARNING, `libs/gpu/src/edge_stage.cpp:43`: the limit of 7x7 without SSE3, a fix
  of the task review and a clause of the spec, has no test. One is possible on any
  host: `cv::setUseOptimized(false)` makes `cv::checkHardwareSupport` say no, and
  OpenCV's own DFT limit follows it. Add to
  `WhatTheDeviceCannotDoEquallyStaysOnTheCpu` a `LoG` of 9 taps with it off, expect
  the reason "9x9", and restore the setting.
- WARNING, `libs/gpu/include/gpu/edge_source.hpp:208-214`: the header lists what the
  CPU runs in every mode, but gives 11x11 as the Laplacian's only size limit. Add
  "or 7x7 on a CPU without SSE3", as the spec and the README have it.
- WARNING, `tasks.md:22`: the branch changes `libs/gpu/src/device_derivatives.hpp`,
  which no `Change:` line names, while `device_support.hpp` and `.cpp` are named
  there and in the proposal's Impact and are unchanged. Correct both lists with
  `openspec-update`. By the skill's rule such a path is a cause for `make check`,
  which no one ran on this commit: run it, or name it as left to CI.
- WARNING, evidence older than the fix: `core-build` and AddressSanitizer ran at
  30fbfc9, and 89bc15b then changed `edge_source.hpp`, `edge_stage.cpp` and
  `test_switched_edge_source.cpp`. `//libs/gpu/...` passed again, AddressSanitizer
  on `test_switched_edge_source` did not run again. Repeat that one, or name it as
  left to CI.
- SUGGESTION, `specs/gpu-edge-source/spec.md:77`: "when it is below 2, or below 1
  with `es_dir_ops` 1" can be read as if 2 held for `es_dir_ops` 1 too. Write
  "below 2 with `es_dir_ops` 0, or below 1 with `es_dir_ops` 1".
- SUGGESTION, `openspec/specs/gpu-edge-source/spec.md`, "What the device cannot do
  equally stays on the CPU": it binds "the source" to 27 145, which the added
  requirement lifts to 32 767 for a Laplace source. Once archived, the two differ
  in one file. Modify the older one to say "a gradient source".
- SUGGESTION, `libs/gpu/tests/test_switched_edge_source.cpp:606`: the device cases
  search with borders of 2 and 3 only, but the device also takes 1 with `es_dir_ops`
  1. Add that border there.
- SUGGESTION, same file, `:326`: no case has a derivative response between 27 146
  and 32 767, so a limit of 27 145 for zero crossings would pass too. A request
  through `EdgeStage`, as in `ABorderTheDeviceCannotUseIsNamed`, shows it on the host.
- SUGGESTION, `libs/gpu/README.md:204`: the line has 147 characters; wrap it.
- SUGGESTION, D-001 is `defaulted`: only Laplacians from `uchar` to `short` have a
  device path. Open to review with `openspec-walkthrough`.
- SUGGESTION, D-002 is `defaulted`: `zc_base` keeps its zero test. Open to review
  with `openspec-walkthrough`.
- SUGGESTION, D-003 is `defaulted`: the default constructor of `EdgeSourceLAPLACE`
  registers the options. Open to review with `openspec-walkthrough`.
- SUGGESTION, D-004 is `defaulted`: the tests are written with the code. Open to
  review with `openspec-walkthrough`.

What was checked:

1. Completeness: both tasks are unticked, because their `Outcome:` lines wait for the
   GPU run, as the caller says. No finding, but the change cannot be archived before
   they are ticked. No `Deferred:` line.
2. Correctness: every requirement is on a `Covers:` line and every scenario has a
   test. The scenarios of the host are proven by the caller's recorded passes.
   Pending, not proven: "Every result matches the CPU source", "Crossings that depend
   on each other across the whole image" and the device half of "A line detector on
   the switched Laplace source", whose cases skip without a GPU:
   - `FindsTheZeroCrossingsOfTheCpuSource`
   - `FindsZeroCrossingsWhileTheImageSizeChanges`
   - `SettlesZeroCrossingsThatDependOnEachOther`
   - `FindsZeroCrossingsAlongAWiderGradient`
   - `KeepsTheZeroCrossingsWhenThePolicyChanges`
   - `ALaplaceDetectorFindsTheSameSegments`

   `TheHostRoundsTheLengthOfAGradientAsTheDeviceDoes` has to pass on the Windows
   host too: the `std::hypot` of each host is what it checks.
3. The fixes of the task review, all right in the code. Derivative limit: two
   responses of 32 767 give 2 147 352 578, below the largest `int`; a Sobel of 7 taps
   can reach 163 200 and stays on the CPU, with a test. Precision: the trait reads the
   `FastZC`'s own type, for `NCC_BASIC` and `NCC_NONE`, and `SimpleMixed` is the case
   with two different ones, on a device only. DFT limit: OpenCV 4.12's `dftFilter2D`
   starts at 130 weights with SSE3 and at 50 without, so 11x11 (121) and 7x7 (49) are
   the largest squares below. Complete but for the first two warnings.
4. Coherence: the code follows the proposal's Decisions. The lister ran against
   `origin/cuda` with the proposal's terms; the unchanged documents were searched for
   what this change touches, and none describes the old behavior.
5. The branch: the kernels were read against `zc_base`, `FastZC`, `EZCMap8`,
   `EZCMap4`, `ZeroCrossing` and `hysteresis`. Equal by reading: the zero tests, the
   wrap to `short`, the thresholds, the marks and their overwriting, the order and
   repetition of the seeds, and a seed whose mark a later crossing overwrote, in both
   linked maps. A `LaplaceCV` of 11 taps can reach 20 563 200 and runs on the CPU, so
   9 is the largest the device cases need. No defect found.
6. The decision log: well-formed, nothing open or parked.
7. The checks, run here: `openspec validate gpu-zero-crossing --strict`,
   `task-format-check` and `license-check` pass. The caller's other recorded runs were
   accepted, not repeated. Left to CI or the caller: `make check`, the GPU run and
   AddressSanitizer at 89bc15b.

Next: `openspec-apply` for the test, the header and the outcomes, `openspec-update`
for the paths and the spec's wording.

Resolved after the pass, at 1077abd: the four warnings and the first five suggestions. The
SSE3 limit and the range between the two derivative limits have a test, the device
cases a border of 1, the header and the README the limits, the task and the
proposal the right paths, and the older requirement names the gradient source.
AddressSanitizer passed again on the edge source test; the rest of `make check` is
left to CI.

## 2026-12-22 -- task review -- 30fbfc9

Fresh-context review of the whole change (one scope), read-only.

- fixed, high: with the derivative's limit raised to 2^24, a Sobel of 7 taps ran on the device, where two derivatives saturated at -32768 overflow the squared magnitude and the histogram indexes below its first bin. The limit is 32 767 now, with a test.
- fixed, medium: the quotients' precision was read from `ZeroCrossing`, not from its `FastZC`. The trait takes it from the latter; a device case mixes the two.
- fixed, low: no device case with a wider gradient; two comments of `edge_stage.hpp` on the seeds' order and the Laplacian; OpenCV's DFT limit without SSE3, which the device path now follows.
- checked and right: the crossings, their settling, the seeds and the linking mask against the CPU code; borders; state between images; the suppression path.
