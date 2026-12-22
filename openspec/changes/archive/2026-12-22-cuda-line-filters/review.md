# Review

## 2026-12-22 -- openspec-verify -- 13500b4 -- 0 CRITICAL, 1 warning, 5 suggestions

Mode `delta`: one earlier pass, at 4eaa20e. Base `origin/cuda` at 7738d2d, fetched,
which the branch contains; both merges of it since the first pass were clean and
changed no file by hand. Nothing blocks the archive. Recommended for verify: opus
(claude-opus-5-5, effort medium); this turn ran claude-opus-5-6.

**WARNING**

- `evaluation/performance/README.md:414`: the motion rows are said to come from a
  second run "since a repetition of the first took several times as long as the
  others". The run's report does not show that. The only noisy motion row of the
  GPU was the one at 4000 lines, with a mean of 6.66 ms, a median of 4.88 ms and a
  coefficient of variation of 48 %, so its slowest repetition took about twice as
  long as the others. Write "since one repetition of the first, at 4000 lines, took
  about twice as long as the others" (`openspec-apply`).

**SUGGESTION**

- `libs/gpu/README.md:485`, `docs/internal/backlog.md:32`: a GTX 1060 wins the motion
  filter "from 1000" lines. The calibration says so, but the first benchmark run took
  2.17 ms on the GPU against 1.21 ms on the CPU, with a variation of 1.5 %, and the
  performance README itself says that neither side wins reliably there. Write "from
  about 1000" (`openspec-apply`).
- D-001 is `defaulted`: the pairs `MotionLineFilter` loses near 0 degrees stay lost.
  Open to review with `openspec-walkthrough`.
- D-002 is `defaulted`: a moved line that leaves the grid of bins is refused by name.
  Open to review with `openspec-walkthrough`.
- D-003 is `defaulted`: without a calibration the filters follow the shared threshold
  of 76800, too low for them on a GTX 1060. Open to review with
  `openspec-walkthrough`.
- `openspec/specs/gpu-backend-policy/spec.md:14`, `:19` and `:91`, carried forward
  from the first pass: "pixel count", where the size can also be line pairs.

D-001 and D-002 were `open` in the first pass. The run itself changed them, with the
new `decisions: defaulted` line, in fabc3ab; no person has reviewed them. The pull
request's body has to name all three, since merging accepts them.

**The first pass's findings**

- CRITICAL, task 2.1, settled: "Device and CPU agree" passed on a GTX 1060 at 4820603
  with `LSFM_REQUIRE_CUDA_DEVICE` set, on Windows and Linux, all 19 cases run and none
  skipped. The `Outcome:` records it. It holds at this commit: since then no file
  that the filters, their kernel or their tests build from has changed. In `libs/gpu`
  only the linking kernel, its test and the README did.
- WARNING, task 3.2, settled: the performance README and the calibration file exist,
  and the outcomes of 3.1 and 3.2 record the runs.
- WARNINGs, D-001 and D-002 `open`: no longer open, as described above.
- SUGGESTIONs on `tasks.md`, `proposal.md` and the text of `line_reach.cpp`: settled.
  Every path the branch changes outside `openspec/` is on a `Change:` line.

**Checked**

- Tasks: 5 of 5 ticked, no `Deferred:` line.
- Code: the new error text fits every caller and its two Python tests match it; the
  added initializers of `GradImgRows` change no value, since its constructor sets both.
- Figures: the table equals the reported means, its ratios are right, and the two
  crossovers follow from the file's samples by the 95 % rule. 76800 pairs are 278
  lines per side.
- Documents: the lister ran in full with the Impact list's terms. No unchanged
  document describes the old behavior, and no surviving file cites the plan.
- Ran and passed: `openspec validate --strict`, `task-format-check`, `decisions
  check`, `decisions open`, `adr-check` and `lint-spell`.
- Reused at this commit, as reported by the session that made the change: `bazel test
  //libs/gpu/... //libs/lfd/...` (24 of 24), the CUDA build and test of
  `//libs/gpu:all` (17 of 17, device cases skipped), `lint-cpp`, `format-check-cpp`,
  `license-check`, ruff and `lint_contract_test.sh`.
- Reused from earlier commits with the same code of this change: `core-build` (107 of
  107), clang-tidy, `typecheck-py`, `tools.cpp.doc_comments`, `tools.cpp.api_docs` and
  AddressSanitizer on `test_switched_line_filter` and `test_line_pairs`.
- Left to CI: those checks on the merged state, the other sanitizers, coverage, the
  wheel and `make check`, for which there is no cause here.

Next: `/opsx:archive cuda-line-filters`. It needs a pass that names the current
`HEAD`, so a commit that corrects the warning before the archive calls for a third,
capped pass; the sentence can also be corrected after the archive, on this branch.

## 2026-12-22 -- openspec-verify -- 4eaa20e -- 1 CRITICAL (the device runs are pending), 3 warnings

Mode `first`: no earlier pass. Base `origin/cuda` at 4f88a54, fetched, which the
branch contains. Not ready to archive: the GPU result is not proven on a device
yet, and two decisions are open. No fault was found in the code. Recommended for
verify: opus (claude-opus-5-5, effort medium); this turn ran claude-opus-5-6.

**CRITICAL**

- `tasks.md:21`, task 2.1: the scenario "Device and CPU agree" of "The GPU pairs
  equal the CPU pairs" has no passing result. `StereoDeviceMatchesCpu` and
  `MotionDeviceMatchesCpu` exist and compile, but the recorded run skipped them, as
  the `Outcome:` says, without a `Deferred:` line. `test_line_pairs` compares the pair test on the
  host; it does not run the kernel's launches, offsets or downloads. A run of all
  tests on a GTX 1060, on Windows and Linux at this commit, is in progress on
  another machine: pending, not proven. Once it has passed with
  `LSFM_REQUIRE_CUDA_DEVICE` set, record the command, the result and the date in the
  `Outcome:` of 2.1 (`openspec-apply`).

**WARNING**

- `tasks.md:38`, task 3.2: ticked, while two paths of its `Change:` line are
  missing. `evaluation/performance/README.md`, which the proposal's Impact list
  says gains the measured times, is unchanged, and
  `evaluation/performance/calibration/oxygen-gtx1060-filters.json` does not exist.
  The same device run gives both, and with them the only run of the machine timers
  and the `cuda` benchmark rows on a device. Add them and the runs' results to the
  `Outcome:` of 3.1 and 3.2 (`openspec-apply`).
- `decisions.md:3` D-001 (the pairs `MotionLineFilter` loses near 0 degrees stay
  lost) is `open`: `openspec-archive` refuses until `openspec-walkthrough` has
  settled it.
- `decisions.md:7` D-002 (a moved line that leaves the grid of bins is refused by
  name) is `open`, with the same consequence.

**SUGGESTION**

- `tasks.md:11` and `:23`: no `Change:` line names `libs/gpu/src/line_reach.hpp` or
  `libs/gpu/src/kernel_support.cuh`, where the branch changes comments and one
  error text. The groups' `Touches:` covers both. Add them (`openspec-update`).
- `proposal.md:102` and `:106`: the Decisions fall behind the spec. They leave out
  that a line of the new frame beyond 4096 bins is refused, and that the lists are
  equal only where the CPU build fuses no multiplication and addition. Add both
  (`openspec-update`).
- `libs/gpu/src/line_reach.cpp:39`: a line filter's error says "whose region reaches
  beyond 2^24 pixels", but a filter has no region around a line. "that reaches
  beyond" fits all callers; `test_le_gpu.py:737` and `:808` match the old words.
- `openspec/specs/gpu-backend-policy/spec.md:14`, `:19` and `:91`: "pixel count",
  where the size can now be line pairs too. The rule holds; "size" would be exact.
  It was so before this change.

**Requirement to test coverage**

- Backend policy: all five scenarios, by `CpuPath`
  (`EveryModeWithoutADeviceRunsOnTheCpuAndSaysWhy`, `TheThresholdCountsThePairs`,
  `TheCalibrationOfTheOperationDecides`, `NoPairRunsOnTheCpuInEveryMode`) and
  `DevicePath.ADeviceErrorRunsOnTheCpuAndSaysSo`, which needs no device and ran in
  the CUDA build.
- CPU path: both scenarios, by the two comparisons with `lib_lfd` and the five
  refusal cases of `CpuPath`.
- GPU equality: "No device" by `have_device()`, whose skip the recorded run shows. "Device
  and CPU agree" is the CRITICAL above.
- Calibration: `CalibrateLineFilters`, whose command case uses a stub host. The
  command's run on a device is pending.
- Python: `test_switched_stereo_line_filter_cpu_mode`, against
  `le_lfd.StereoLineFilter`, and three more cases.

**Checked**

- Tasks: 5 of 5 ticked, no `Deferred:` line; every requirement is on a `Covers:`
  line. No work package only repeats evidence, and no `make check` is planned.
- Code: it follows the proposal's Decisions. Read against `create` of both filters,
  the bins, the unsigned step before the first direction bin, the order of the
  comparisons and the refusals agree. Every step of `pixelOfLine` advances within
  4096 bins; 400000 lines with ends on and beside the bin edges, run on a copy of
  the function, all ended, and of 400000 lines on a raster inside the image those that
  left the grid did so only above its top row, as the README says. No planning reference in a surviving file.
- Documents: the lister ran in full with the Impact list's terms. Every document
  that list names as stale is changed but `evaluation/performance/README.md`, and no
  unchanged one describes the old behavior.
- Ran and passed: `openspec validate --strict`, `task-format-check`, `decisions
  check` and `lint-spell`.
- Reused, as reported by the session that made the change: `bazel test
  //libs/gpu/...` (17 targets), the CUDA build and test of `//libs/gpu:all` (16 of
  16, device cases skipped), clang-tidy on the changed sources,
  `tools.cpp.doc_comments`, `tools.cpp.api_docs`, `lint-cpp`, `format-check-cpp`,
  `license-check`, `typecheck-py`, ruff and `lint_contract_test.sh`.
- Pending: `core-build`, which `.agents/project.toml` asks for after a change of
  `libs/**/BUILD.bazel`, was still running, and the device run above.
- Not run: a Bazel test by this pass, since `core-build` held the lock, and `make
  check`, for which the two unlisted paths are a cause. They change comments and a
  message, and the whole gate is left to CI, with the sanitizers, coverage and the
  wheel.

Next: `/opsx:walkthrough cuda-line-filters` for D-001 and D-002. Then record the
device results, and run `openspec-verify` again on the new `HEAD`.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 49b9eab -- WP-003 Calibration and benchmark and WP-004 Python

No finding in the code: the reviewer found no endless loop in 200000 lines within
4096 bins, no refused line in the first 4 million of the motion timer's seed, and
ran the Python README's example. Four findings on text, all `fix`, all fixed; no
`decide`: `libs/gpu/README.md`, `libs/gpu/python/README.md`, `calibrate.hpp` and
`line_reach.hpp` named the line descriptors where the line filters belong too.

The machine timers and the `cuda` benchmark rows need a device and are not covered
by this pass.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 10a840d -- WP-001 The CPU path and WP-002 The GPU path

One pass over both packages, which were written together: the CPU path refuses the
lines WP-002's preparation cannot take. The reviewer compared the device's test of
a pair with both `create` functions in 1000 random and raster rounds on the host:
no difference on x86-64 with the default flags. Five findings, all `fix`, all
fixed; no `decide`:

- `line_pairs.cpp`: lines of the new frame were refused from 2^24 bins on, but
  `pixelOfLine` can loop forever from some 5000 bins on. The limit is 4096 bins,
  and a test holds a line that never ended.
- `line_filter.hpp`, `libs/gpu/README.md`: the lists are equal only where the CPU
  build fuses no multiplication and addition, the default on x86-64. Stated, also
  in the spec.
- The documents and the backlog named the wrong lines for the refusal inside the
  image, and a count from end points that never were a `LineSegment`. Corrected.
- No test held that refusal. Added.
- `kernel_support.cuh`: the file comment and a message spoke of regions alone.
