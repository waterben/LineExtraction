# Review

## 2026-12-22 -- openspec-verify -- c565995 -- no CRITICAL, 1 warning

Mode `delta`: one earlier pass, at 7e68889. Base `origin/cuda` at e382b91,
fetched, which the branch contains. Nothing blocks the archive. Recommended for
verify: opus (claude-opus-5-5, effort medium); this turn ran claude-opus-5-6.

**WARNING**

- `tasks.md`: no task's `Change:` line names `evaluation/performance/README.md`
  or `evaluation/performance/calibration/oxygen-gtx1060-lbd.json`, which the
  branch changes, and no group's `Touches:` covers them. Add them to the task
  that recorded the times (`openspec-update`).

**SUGGESTION**

- `tasks.md:48`, the `Outcome:` of 3.1: it records `test_calibrate` on the
  device, not the run of `lsfm_gpu_calibrate` there. The committed file holds
  `lbd.9x7` alone, so that the run wrote it next to the other operations rests
  on the stub-timer test and the report of the run. Name the run and its exit
  code 0.
- `README.md:221-232`: the lists that build and test "all" Python bindings leave
  out `le_gpu`, now in the table above them. `le_algorithm` was missing before.
- `libs/gpu/README.md:226`: link `openspec/specs/gpu-lbd/spec.md` once the
  archive has created it. Carried forward, left on purpose.
- `openspec/specs/gpu-backend-policy/spec.md:14`, `:19` and `:91`: "pixel count"
  where the size can be pairs or sampled pixels. Carried forward, left on
  purpose: another open pull request edits that file.

**Findings of the pass at 7e68889 that are settled**

- CRITICAL, `lbd_bands.hpp`: both comments are complete; `doc_comments` passes on
  the six changed public headers, run by this pass.
- D-001 to D-003 are `accepted`, each with its `Reviewed:` line.
- `evaluation/performance/README.md` holds the measured times; its calibration
  table agrees with the committed file, and its factors with its times.
- The device branch of the machine timer: task 3.1 records `test_calibrate` at
  7e68889 on a GTX 1060, on Windows and Linux, with a missing device a failure.
- The module table and graph of `README.md`, the backlog's sentence, "size" in
  `libs/gpu/README.md` and `gpu/backend.hpp`, and the long line of the spec.

**Checked**

- Delta: the only two source files in it, `lbd_bands.hpp` and `backend.hpp`,
  change in comments alone, so the device results at 7e68889 hold for this
  commit. The spec delta was only wrapped again; coverage stands as in the pass
  below, with the device cases now recorded at 7e68889.
- Tasks: 7 of 7 ticked, no `Deferred:` line; `decisions open` and
  `decisions check` exit 0.
- Documents: the lister ran in full with the Impact list's terms; no unchanged
  document describes the old behavior. "8 native modules" matches
  `python/BUILD.bazel`.
- Ran and passed: `openspec validate --strict`, `task-format-check`,
  `lint-spell`, `lint_contract_test.sh`, `tools.cpp.api_docs`, and `bazel test`
  of `test_lbd_bands`, `test_switched_lbd`, `test_backend` and `test_calibrate`
  on the CPU build, without a device.
- Reused, as reported by the session that made the change: the device runs at
  7e68889 (14 of 14 targets on Windows, 15 of 15 on Linux).
- Not run: `make check`, for which the two unplanned paths are a cause. They are
  a document and a data file that no code reads, and the run is too long for
  this pass, so the whole gate is left to CI, with the sanitizers, coverage, the
  wheel and `doc-check-cpp` over every header.

Next: `openspec-archive cuda-lbd-descriptor`, after `openspec-update` for the
warning.

## 2026-12-22 -- openspec-verify -- 7e68889 -- 1 CRITICAL, 5 warnings (3 of them the open decisions)

Mode `first`: no earlier pass. Base `origin/cuda` at e382b91, which the branch
contains. Not ready to archive. Recommended for verify: opus (claude-opus-5-5,
effort medium); this turn ran claude-opus-5-6.

**CRITICAL**

- `libs/lfd/include/lfd/detail/lbd_bands.hpp:126` and `:138`: `doc-check-cpp`
  fails with 8 new findings. `gaussian` has no `@param` for `size` and `sigma`
  and no `@return`; `set_mean_and_deviation` has no `@param` for its five
  parameters. The target is part of `typecheck` and so of the gate, which would
  fail. Only task 1.1 records a run of it, before this header existed. Complete
  the comments and run it again (`openspec-apply`, as a new task).

**WARNING**

- `decisions.md:3` D-001, `:7` D-002 and `:11` D-003 are `open`:
  `openspec-archive` refuses until `openspec-walkthrough` has settled them.
- `evaluation/performance/README.md`: the proposal's Impact list says it gains
  the measured times, and the branch does not change it. The runs are under way.
- `libs/gpu/tests/test_calibrate.cpp:670`: no recorded run has taken the device
  branch of `TheMachineTimerTimesBothPathsOrSaysThatTheGpuDidNotRun`, nor run
  `lsfm_gpu_calibrate` with the descriptor on a device. The scenario "The file
  holds the descriptor's crossover" is proven with a stub timer only; the
  recorded device run was at 8e9bd77, before this code. Record the run at
  7e68889 in task 3.1's `Outcome:`.

**SUGGESTION**

- `README.md:239-262`: the module graph has no `le_gpu`, which now imports
  `le_geometry`; the module table (`:191-199`) lacks it too, from before.
- `docs/internal/backlog.md:19-20`: "Brute-force matching comes first" describes
  finished work, and the LBD descriptor is finished now as well. Say that both
  are done.
- `libs/gpu/README.md:44` and `:51`, and `gpu/backend.hpp:119`, say "pixel
  count" where the size can be pairs or sampled pixels; so do
  `openspec/specs/gpu-backend-policy/spec.md:14`, `:19` and `:91`. The rule
  holds; "size" would be exact.
- `libs/gpu/README.md:226`: link `openspec/specs/gpu-lbd/spec.md` once the
  archive has created it. The matcher's section has no link to its spec either.
- `specs/gpu-lbd/spec.md:49`: a line of 134 characters in a file wrapped at 80.

**Requirement to test coverage**

- Backend policy: all five scenarios, by `CpuPath`
  (`EveryModeWithoutADeviceRunsOnTheCpuAndSaysWhy`,
  `ABuildWithoutCudaRunsOnTheCpuWhereCudaIsChosen`,
  `TheThresholdCountsTheSampledPixels`,
  `NothingToSampleRunsOnTheCpuInEveryMode`) and
  `DevicePath.ADeviceErrorRunsOnTheCpuAndSaysSo`.
- CPU descriptor: both scenarios, by the `FdcLBD` comparisons and the four
  refusal cases of `CpuPath`.
- GPU equality: `DevicePath.DeviceMatchesCpu`, run on a GTX 1060 at 8e9bd77.
  "No device": skipped here, and with `LSFM_REQUIRE_CUDA_DEVICE=1` in a CUDA
  12.6 build the 4 device cases fail and the other 18 pass, run by this pass.
- Calibration: `CalibrateLbd`, with the gap above.
- Python: `test_switched_lbd_cpu_mode`, against `le_lfd.FdcLBD`.

**Checked**

- Tasks: 6 of 6 ticked, no `Deferred:` line; every requirement is on a `Covers:`
  line, and every changed file outside `openspec/` on a `Change:` line.
- Code: the kernel follows the proposal's Decisions; read against `FdcLBD`, it
  repeats the projection, the order of the row and band sums, the weights and
  the rounding to the nearest pixel. No planning reference in a surviving file.
- Documents: the lister ran in full with the Impact list's terms. The unchanged
  documents it names are accurate, apart from those above.
- Ran and passed: `openspec validate --strict`, `task-format-check`,
  `decisions check`, `lint_contract_test.sh`, `tools.cpp.api_docs`.
- Ran in part: `doc-check-cpp` over every header did not finish in 9 minutes, so
  the check ran on the six changed public headers; the other five pass.
- Reused, as reported by the session that made the change: `bazel test
  //libs/gpu/... //libs/lfd/...`, the CUDA 12.6 compile, `typecheck-py`, ruff,
  `format-check-cpp`, `lint-cpp`, `lint-spell`, `license-check` and clang-tidy
  on the changed sources.
- Left to CI: the whole gate, the sanitizers, coverage and the wheel.

Next: `openspec-apply` for the header comments, then
`openspec-walkthrough cuda-lbd-descriptor`.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 8e9bd77.. -- WP-004 Python

One finding, `fix`, fixed; no `decide`:

- `libs/gpu/python/README.md` said `le_lfd.FdcLBD` gives the same for `int16`
  arrays, which it reads as `float`. The row names the conversion.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 8e9bd77.. -- WP-003 Calibration and benchmark

Two findings, both `fix`, both fixed; no `decide`:

- `apps/gpu_calibrate.cpp`: its description left the LBD descriptor out.
- `libs/gpu/README.md`: the crossover is measured on `short` gradients and is
  too low for `float` ones, whose upload is twice as large.

## 2026-12-22 -- fresh-context reviewer (task loop) -- ced9702.. -- WP-002 The GPU path

The kernel repeats `FdcLBD<float>` operation by operation and `LbdBands` the code
it replaced, by reading; no `decide`. Five findings, all `fix`, all fixed:

- `test_lbd_bands.cpp`: no case held the place of the negative part across the
  line or of its squares. The case now goes through all four pairs.
- `gpu/lbd.hpp`: the class comment did not name the fallback of a failing device
  nor the condition under which both backends are equal.
- `libs/gpu/README.md`, `lbd.cpp`: device memory is allocated until the blocks
  have grown to the largest image and number of lines, not in the first calls.
- `lbd_kernel.cu`: the bound on a launch does not hold for a single line of
  millions of pixels; the comment says so.
- `lbd_kernel.cu`: `RowSums` got default member initializers.

## 2026-12-22 -- fresh-context reviewer (task loop) -- ccfbdba.. -- WP-001 The CPU path of the switched LBD descriptor

Five findings, all `fix`, all fixed; no `decide`:

- `libs/gpu/src/lbd.cpp`: the bound on a region's reach accounts for a normal
  longer than one, but no test held it and no document said so. Two lines added
  to the test, the documents say it.
- `libs/gpu/README.md` said a result a caller kept does not change, while its
  example keeps a reference, which shows the next result. Reworded.
- `gpu/backend.hpp`, `gpu/calibration.hpp` and the README named image pixels and
  descriptor pairs as the only sizes. Sampled pixels added, with what the
  default threshold means for them.
- The spec refused empty images of another type without a line, the code and its
  test accept them. The spec says so now.
- A row that is not a number, for a line without a sample or a gradient, was not
  documented. It is now.
