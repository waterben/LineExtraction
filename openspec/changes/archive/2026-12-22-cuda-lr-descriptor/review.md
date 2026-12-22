# Review

## 2026-12-22 -- openspec-verify -- 2761c04 -- no CRITICAL, 2 warnings (the base moved, how the decisions were defaulted)

Mode `delta`: one earlier pass, at a142053. Base `origin/cuda`, fetched. Of the
merge 2761c04 only the files it shares with this change were read; the rest was
verified in its own change. Recommended for verify: opus (claude-opus-5-5, effort
medium); this turn ran claude-opus-5-6.

**WARNING**

- The branch: the fetch moved `origin/cuda` from 013153a to 8e4b796 (the zero
  crossings on the GPU), which the branch does not contain. A trial merge has no
  conflict; `libs/gpu/README.md` and `docs/internal/backlog.md` are changed on both
  sides and still agree with the code. No source of this change is touched, but
  the merged tree has not been built or tested. Merge the base and rerun
  `bazel test //libs/gpu/...` before the pull request.
- `decisions.md:3` and `:7`: D-001 and D-002 were recorded `open` and set to
  `defaulted` in 7a4b48d, with the `decisions:` line added in the same commit,
  because the person had not answered. The setting is for decisions a run records
  under it, and `openspec-walkthrough` leaves an unanswered decision `open`. The
  note below states the reason, and the archive no longer stops for them, so the
  person has to hear it elsewhere. The note says that the pull request names both;
  this change has no pull request yet, so its body must.

**SUGGESTION**

- D-001 is `defaulted`: only `GchGradImgInterpolate` with its default parameters
  goes to the GPU. `openspec-walkthrough` can review it.
- D-002 is `defaulted`: lines that are not finite or reach beyond 2^24 pixels, and
  steps that are not positive or give more than 2^24 positions on a row, are
  refused. `openspec-walkthrough` can review it.
- Carried forward from a142053, files unchanged: `libs/gpu/src/lr_kernel.cu:32`,
  the kernel's own `DeviceImage` beside the shared one, left for a later change on
  purpose; and `openspec/specs/gpu-backend-policy/spec.md:14`, `:19` and `:91`,
  "pixel count" where "size" would be exact.

**Dropped, fixed since a142053**

- Task 4.1 names `libs/gpu/python/BUILD.bazel` on its `Change:` line.
- `libs/gpu/README.md:359-368` says that a line shorter than a pixel counts as one
  pixel long and which line gets a row that is not a number. Both agree with
  `GradImgRows` and `lr_descriptor.hpp`.

**Checked**

- The merge: the one conflict, in `libs/gpu/README.md`, keeps the base's text
  without the passage on two odd DFT sides and this change's "a line descriptor".
  `gpu_binding.cpp`, `test_le_gpu.py` and `test_calibrate.cpp` merged cleanly, and
  the parts of this change in them are intact.
- Tasks: 6 of 6 ticked, no `Deferred:` line. Specs and proposal are unchanged, so
  the coverage stated at a142053 stands.
- Documents: the lister ran in full with the Impact list's terms. Every document
  that list names as stale is changed, and no unchanged one describes the old
  behavior.
- Ran and passed: `openspec validate --strict`, `task-format-check`, `decisions
  check` and `open` (none), `lint-spell`, `format-check-cpp`, `typecheck-py`, ruff
  on `libs/gpu/python`, `tools.cpp.api_docs`, and `bazel test` of `test_calibrate`,
  `test_le_gpu`, `test_switched_lr_descriptor` and `test_grad_img_rows` on the CPU
  build (all four from the cache, so for these sources).
- Reused, as reported by the session that made the change: at 2761c04 `bazel test
  //libs/gpu/... //libs/lfd/...`, 20 of 20, and `lint_contract_test.sh`; at f438ca2
  the device runs. Since f438ca2 no source of the descriptor or its kernel changed.
- Not run: a CUDA build or a device run of the merged tree, and `make check`. Both
  are left to CI, with the sanitizers, coverage and the wheel.

Next: merge `origin/cuda`, then `openspec-archive cuda-lr-descriptor`, or
`openspec-walkthrough cuda-lr-descriptor` first if the person wants to answer
D-001 and D-002.

## 2026-12-22 -- decisions -- D-001 and D-002 defaulted

Both were put before the person, who had not answered when the change went on.
They stay the run's own recommendation, not a reviewed answer: the `decisions:`
line of the change says `defaulted`, the pull request names both, and
`openspec-walkthrough` can still change them.

## 2026-12-22 -- openspec-verify -- a142053 -- no CRITICAL, 2 warnings (the open decisions)

Mode `first`: no earlier pass. Base `origin/cuda` at 7654492, fetched, which the
branch contains. Not ready to archive while the two decisions are open; nothing
else stands in the way. Recommended for verify: opus (claude-opus-5-5, effort
medium); this turn ran claude-opus-5-6.

**WARNING**

- `decisions.md:3` D-001 (only `GchGradImgInterpolate` goes to the GPU) and `:7`
  D-002 (lines and steps out of range are refused) are `open`: `openspec-archive`
  refuses until `openspec-walkthrough` has settled them. The person has the
  question in front of them.

**SUGGESTION**

- `tasks.md`, task 4.1: its `Change:` line leaves out
  `libs/gpu/python/BUILD.bazel`, where the branch changes a comment. The group's
  `Touches:` covers it. Add it (`openspec-update`).
- `libs/gpu/README.md:346-368`: the section does not say that a line shorter than
  a pixel counts as one pixel long, while the LBD section above, to which it
  refers for the result, says such a line gets a row that is not a number. Say it
  here, as `lr_descriptor.hpp` and the Python docstring do.
- `libs/gpu/src/lr_kernel.cu:32`: the merge from the base brought
  `detail::DeviceImage` and `detail::at` (`src/device_image.hpp`,
  `src/device_image.cuh`), which the kernel's own `DeviceImage` now repeats under
  the same name in an unnamed namespace. A later include of both makes the name
  ambiguous. Use the shared one, or rename this one, in a change that is compiled
  with CUDA and run on a device again.
- `openspec/specs/gpu-backend-policy/spec.md:14`, `:19` and `:91`: "pixel count",
  where the size can be descriptor pairs, sampled pixels or now sampled positions.
  The rule holds; "size" would be exact. It was so before this change.

**Requirement to test coverage**

- Backend policy: all five scenarios, by `CpuPath`
  (`EveryModeWithoutADeviceRunsOnTheCpuAndSaysWhy`,
  `ABuildWithoutCudaRunsOnTheCpuWhereCudaIsChosen`,
  `TheThresholdCountsTheSampledPositions`,
  `NothingToSampleRunsOnTheCpuInEveryMode`) and
  `DevicePath.ADeviceErrorRunsOnTheCpuAndSaysSo`.
- CPU descriptor: both scenarios, by the comparisons with `FdcGenericLR` and the
  five refusal cases of `CpuPath`. `GradImgRows` holds the arithmetic itself to
  values worked out by hand and to a written-out copy.
- GPU equality: `DevicePath.DeviceMatchesCpu`, run on a GTX 1060 at f438ca2 on
  Windows and Linux with a missing device a failure. That skip or failure is
  `have_device()` in the same file.
- Calibration: `CalibrateLrDescriptor`. The command's run on the device, exit
  code 0, is in the `Outcome:` of 3.2, and its `lr.grad_img` is committed.
- Python: `test_switched_lr_descriptor_cpu_mode`, against `le_lfd.FdcGenericLR`.

**Checked**

- Tasks: 6 of 6 ticked, no `Deferred:` line; every requirement is on a `Covers:`
  line. No work package only repeats evidence, and no `make check` is planned.
- Code: it follows the proposal's Decisions. Read against
  `GchGradImgInterpolate`, the kernel repeats the walk, the rounding, the border,
  the projections and the order of the sums; the refactoring of `lbd.cpp` and
  `lbd_kernel.cu` keeps their behavior. No planning reference in a surviving file.
- Documents: the lister ran in full with the Impact list's terms. Every document
  that list names as stale is changed, and no unchanged one describes the old
  behavior. The times and factors in `evaluation/performance/README.md` agree with
  the tasks, and its crossover with the committed file. The deleted backlog item
  and the new ones are deliberate; the two claims about `GchGradImgMean` and
  `LinearInterpolator` hold in the code.
- Ran and passed: `openspec validate --strict`, `task-format-check`,
  `decisions check`, `lint-spell`, `lint_contract_test.sh`, `tools.cpp.api_docs`,
  and `bazel test` of `test_switched_lr_descriptor`, `test_switched_lbd`,
  `test_calibrate`, `test_grad_img_rows` and `test_le_gpu` on the CPU build (all
  five from the cache, so for these sources).
- Reused, as reported by the session that made the change: the device runs at
  f438ca2 (17 of 17 targets on Windows, 18 of 18 on Linux), since when only
  `evaluation/performance/` and this folder changed; `bazel test //libs/gpu/...
  //libs/lfd/...`, `core-build`, `license-check`, clang-tidy on the changed
  sources, `typecheck-py`, ruff, `lint-cpp`, `format-check-cpp` and
  `tools.cpp.doc_comments` on the changed public headers.
- Not run: `make check`, for which the unlisted path is a cause. It is a comment,
  and the whole gate is left to CI, with the sanitizers, coverage, the wheel and
  `doc-check-cpp` over every header.

Next: `openspec-walkthrough cuda-lr-descriptor`, then `openspec-verify` again on
the new `HEAD`.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 39ba1c5.. -- WP-003 Calibration and benchmark and WP-004 Python

Four findings, all `fix`, all fixed; no `decide`:

- `README.md` still said that `le_gpu` needs lines for its LBD descriptor alone.
- `gpu_binding.cpp`: the docstring of `describe` left out that a line shorter
  than a pixel counts as one pixel long.
- `test_calibrate.cpp`: the timer's spec was compared by its `lstep` only.
- `libs/gpu/README.md` referred to the LBD paragraph for the image size, whose
  factor for `float` images differs. It states its own.

The machine timer and the `cuda` benchmark rows need a device and are not covered
by this pass.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 15e3cae.. -- WP-001 The CPU path and WP-002 The GPU path

One pass over both packages, which were written together: the CPU path uses the
class WP-002 splits off. The reviewer compared `FdcGenericLR` before and after the
move byte by byte with three compilers, and ran the kernel's row loop on the host
with separately rounded operations against the CPU code: no difference. Five
findings, all `fix`, all fixed; no `decide`:

- `grad_img_rows.hpp`: `steps_ * rows` overflowed an `int` from 2^30 positions a
  row, which `lr_sampled_positions` documents as allowed. It multiplies in
  `double` now, and a test asks for 2^30.
- `lr_descriptor.hpp`, `lr_descriptor.cpp`, `libs/gpu/README.md` and the spec said
  a step longer than the line gives no position; the line's length in whole
  pixels decides. The texts and the reason say so.
- `lr_descriptor.cpp`: the bound of 2^24 positions divided the length before
  cutting it to whole pixels, so it refused some allowed steps. Fixed.
- No test held the descriptor's arithmetic, only that both classes agree. A case
  in `test_grad_img_rows.cpp` compares it with a written-out copy.
- `test_switched_lr_descriptor.cpp`: in a CUDA build the threshold case accepted
  any reason. It now asks for the device or its failure.

Beyond the findings, a device case with infinity and not-a-number in the images.
