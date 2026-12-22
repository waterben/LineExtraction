# Review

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
