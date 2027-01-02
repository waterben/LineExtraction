# Review

## 2026-12-22 -- openspec-verify -- f18bc6c -- no CRITICAL, 1 WARNING, 3 SUGGESTION

Mode `final`: two earlier passes, the last at 0891127; the cap is reached. Base:
`cuda` at cb76126, fetched; the branch is not behind it. Recommended for verify:
opus (claude-opus-5-5, effort medium); this turn runs claude-opus-5-6. No CRITICAL
stands, so this pass adds no entry to `decisions.md`.

- WARNING, `tasks.md:61`: WP-004 now covers "Every CPU task in the GPU comparison
  has a single-threaded and a multi-threaded variant", but no `Test:` line names
  the tests that prove it; 4.2 says `Test: none`. The tests exist and pass:
  `test_parallel_frequency` for the new scenario, `test_parallel_bands` for the
  four unchanged ones. Only the line is missing: name them there with
  `openspec-update`.
- SUGGESTION, D-002 is `defaulted`: the frequency-domain results are recorded over
  10 runs, with the number stated. Open to review with `openspec-walkthrough`.
- SUGGESTION, D-001 is `defaulted`: `SwitchedPhaseCongruency` refuses noise method
  -2, the Rayleigh mode. Open to review with `openspec-walkthrough`.
- SUGGESTION, `libs/gpu/README.md:107`, carried forward: the gradient's device test
  is said to run on the GPU runners, and no CI job on this branch runs it. The text
  predates this change and is left on purpose; the caller reports an open pull
  request into `cuda` that adds the job, which this pass did not check.

What became of the second pass's findings: the README's reason for the higher
calibration times, the factor at 1080p, the 95 % rule and the note on the other
jobs, the MODIFIED requirement, the `Covers:` line and D-002's reason are corrected.
All seven are dropped.

What was checked:

1. Completeness: all 6 tasks are ticked, and no `Deferred:` line is left.
2. Correctness: the bounds in the new requirement and scenario are the ones
   `test_parallel_frequency` asserts, for all three operators. The four existing
   scenarios of that requirement are unchanged, word for word.
3. The diff since 0891127: `gpuFrequency.cpp` only moves the `ENABLE_CUDA` guard up
   to its first helper. The README's new factor (14.1 to 21.0) and D-002's 2.5 hours
   follow from the table.
4. Documents: the lister was run in full. The current `evaluation-gpu-benchmark`
   spec is stale until the archive applies the delta; no other unchanged document
   describes the old behavior.
5. The decision log is well formed and has no open or parked entry.
6. Checks run: `openspec validate cuda-gpu-frequency-filters --strict`,
   `task-format-check` and `format-check-cpp` pass;
   `bazel test //libs/gpu/... //evaluation/performance/...` has 12 passes, all
   cached, and `test_cuda` skipped, as this build has no CUDA;
   `test_parallel_frequency` and `test_parallel_bands` pass uncached; the CUDA 12.6
   build of `//evaluation/performance/...` compiles and links.

Not run here, left to CI: `make check`, clang-tidy on the whole tree, the
sanitizers and the wheel build. No CI job on this branch runs the frequency
operators' device cases, and nothing was run on a device in this pass.

## 2026-12-22 -- openspec-verify -- 0891127 -- no CRITICAL, 3 WARNING, 6 SUGGESTION

Mode `delta`: one earlier pass, at 67b542e. Base: `cuda` at cb76126, fetched; the
branch is not behind it. Recommended for verify: opus (claude-opus-5-5, effort
medium); this turn runs claude-opus-5-6.

- WARNING, `evaluation/performance/README.md:311`: the reason given for the higher
  GPU times of the calibration does not follow from the tables. At 3840x2160 the
  quadrature filter takes 29.5 ms in the benchmark, upload, transforms and three
  downloads included, so a plane costs less than 10 ms and the four more planes
  less than 40; the calibration is 87 ms higher (116.1). `pc_lgf` is 103 ms
  higher with five more planes. The CPU column is higher too (1266 against
  855 ms), which the text does not say. A reader takes an unmeasured cause for a
  finding. State the difference in what is read as one cause and the rest as not
  explained, or measure it.
- WARNING, `openspec/specs/evaluation-gpu-benchmark/spec.md:37`: the requirement
  "Every CPU task in the GPU comparison has a single-threaded and a multi-threaded
  variant" lists the compared tasks as the blur, the FFT and the Sobel gradient,
  with bit equality or 1e-4. The benchmark now also compares three frequency-domain
  operators, whose multi-threaded rows are held to 1e-3 for the responses and 5e-3
  for the magnitude. After the archive the spec would leave them out. Add this
  requirement to the change's MODIFIED delta with `openspec-update`. The first
  pass missed it.
- WARNING, `tasks.md:52`: no group's `Covers:` line names the MODIFIED requirement
  "Measured results are recorded with their setup". Its evidence exists (task 4.2
  and the README table), only the line is missing. Add it to WP-004.
- SUGGESTION, `evaluation/performance/README.md:290`: "14 to 21 times faster than
  the CPU class" uses the `Switched Auto` row for 21; against the `CPU ST` row, the
  CPU class itself, it is 22.9. Write 14 to 23, or name the row.
- SUGGESTION, `evaluation/performance/README.md:310`: the table above shows `pc_lgf`
  faster on the GPU at 19,200 pixels (4.13 against 4.32 ms), yet the text says
  from 76,800. Both are right, because a crossover needs the GPU at 95 % of the
  CPU time or less. Say so.
- SUGGESTION, `evaluation/performance/README.md:254`: the session that ran the
  benchmark reported a burst of CI jobs of about 13 s on the same machine during
  the recorded pass, most likely in a single-threaded `PCSqf` row. The setup does
  not mention it. One sentence would do; no conclusion rests on that row.
- SUGGESTION, D-002 is `defaulted`: the frequency-domain results are recorded over
  10 runs. Its reason is slightly off: the README has nine images, not eight, and
  its means give about 2.5 hours of timed runs for 50 runs, not more than three.
  Open to review with `openspec-walkthrough`.
- SUGGESTION, D-001 is `defaulted`, carried forward from the first pass.
- SUGGESTION, `libs/gpu/README.md:107`, what is left of the first pass's first
  finding: `DeviceMatchesCpu` of the gradient is still said to run on the GPU
  runners, and no CI job runs it. The text predates this change.

What became of the first pass's findings: the README and the proposal no longer
say that a runner compares the frequency paths; `process` copies an array that is
not contiguous or not writeable; the deferred checks of 3.1 and 4.2 are discharged
with command, date and result in their `Outcome:`; the header names the benchmark
as a user. All four are dropped, but for the gradient's line above.

What was checked:

1. Completeness: all 6 tasks are ticked, and no `Deferred:` line is left.
2. Correctness: the binding change was read against the array conversion it calls:
   the copy is in row order and writeable, and it outlives the call. Its test
   covers a region, a stride, a transpose and a read-only array.
3. The MODIFIED requirement keeps every part of the current one, the scenario word
   for word; the only change is the clause for the frequency-domain operators.
4. The results: all 27 cells of the calibration table equal the JSON file, and its
   crossovers follow from its samples. The factors against `CPU MT` (3.8, 8.1, 8.9
   and 4.9; 2.3 and 4.4 to 5.4) follow from the table. The benchmark's CSV file and
   the memory figure are not in the repository, so they were not checked.
5. Documents: the lister was run in full; apart from the spec above, no unchanged
   document describes the old behavior.
6. The decision log is well formed and has no open or parked entry.
7. Checks run: `openspec validate cuda-gpu-frequency-filters --strict` and
   `task-format-check` pass; `bazel test //libs/gpu/... //evaluation/performance/...`
   has 12 passes, and `test_cuda` skipped, as this build has no CUDA; `test_le_gpu`
   was rerun uncached, 49 passed; `ruff` on `libs/gpu/python` and `clang-format` on
   the two changed C++ files pass.

Not run here, left to CI: `make check`, clang-tidy on the whole tree, the
sanitizers, the wheel build and the CUDA build of `cuda.yml`. No CI job runs the
device cases; the binding change was not run on a device.

## 2026-12-22 -- openspec-verify -- 67b542e -- no CRITICAL, 4 WARNING, 2 SUGGESTION

Mode `first`: no earlier pass. Base: `cuda` at cb76126, fetched; the branch is
not behind it. Recommended for verify: opus (claude-opus-5-5, effort medium);
this turn runs claude-opus-5-6.

- WARNING, `libs/gpu/README.md:153`: it says `QuadratureDeviceMatchesCpu` and
  `PhaseCongruencyDeviceMatchesCpu` run on the GPU runners, and the proposal's
  CI item says the same for the label `ci:gpu`. `.github/workflows/cuda-gpu.yml`
  runs only `//evaluation/performance:test_cuda`, and `cuda.yml` only compiles.
  A later change that breaks the GPU path therefore passes every CI job. Correct
  the two texts to say that these cases are run by hand on a machine with a
  device, or add `//libs/gpu/...` to that job, which also changes the
  `tooling-cuda-build-ci` spec. Line 107 says the same of the gradient and
  predates this change.
- WARNING, `libs/gpu/python/src/gpu_binding.cpp:65`: `process` refuses a
  two-dimensional `uint8` array that is not contiguous (`image[10:90, 20:120]`,
  `image[:, ::2]`, `image.T`) or is read-only, with a `ValueError` from the array
  conversion, while the spec says it MUST accept a two-dimensional `uint8` array
  and the docstring says that only other arrays raise. Convert such an array to
  a contiguous copy first and test it, or state the limit in the spec, the
  docstring and `libs/gpu/python/README.md`.
- WARNING, task 3.1, deferred and not discharged:
  `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_calibrate` and a
  run of `lsfm_gpu_calibrate` on a machine with a CUDA device. Until then the
  scenario "The written file names each frequency operation" is held by a stub
  host only. Record the result in the task's `Outcome:` with `openspec-apply`,
  or name the check in the pull request's body.
- WARNING, task 4.2, deferred and not discharged:
  `bazel run -c opt --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance -- -lp -co -f "GPU Frequency"`
  on a machine with a CUDA device. Handle it as 3.1. The
  `evaluation-gpu-benchmark` spec asks for the measured results of each machine
  the benchmark ran on, so its run also needs a table in
  `evaluation/performance/README.md`, over 50 runs, with the crossover.
- SUGGESTION, `libs/gpu/include/gpu/detail/frequency_bank.hpp:10`: the header
  says it is in the include tree so that a test can apply a bank. The benchmark's
  multi-threaded baseline, `evaluation/performance/support/parallel_frequency.hpp`,
  now depends on it too, so a change to this "implementation detail" breaks a
  second package. Name that user in the comment.
- SUGGESTION, D-001 is `defaulted`: `SwitchedPhaseCongruency` refuses noise
  method -2, the Rayleigh mode. Open to review with `openspec-walkthrough`; it
  does not block the archive.

What was checked:

1. Completeness: all 6 tasks are ticked.
2. Correctness: every requirement is covered by a group, and every scenario has
   a named test. The agreement scenarios passed on a GTX 1060 at 482efd1, all 25
   cases of `test_frequency`; since then only the operation names moved into
   `frequency_operation`, so that evidence stands.
3. Coherence: the code follows the Decisions. No document the lister shows as
   unchanged describes the old behavior; every document the Impact list names as
   stale was changed.
4. The branch: the device path, the banks and the noise estimate were read
   against `QuadratureLGF`, `PCLgf` and `PCSqf`, then the calibration, the binding
   and the benchmark against the operators. No wrong result was found.
5. The decision log: no open or parked entry.
6. Checks run: `openspec validate cuda-gpu-frequency-filters --strict` and
   `task-format-check` pass; `bazel test //libs/gpu/... //evaluation/performance/...`
   has 12 passes, all cached, and `test_cuda` skipped, as this build has no CUDA.

Not run here, left to CI: `make check`, although the branch touches files beside
the tasks' `Change:` lines (each is named in its `Outcome:`), clang-tidy on the
whole tree, the sanitizers, the wheel build and the CUDA build of `cuda.yml`.
No CI job runs the device cases.

## 2026-12-22 -- fresh-context reviewer (task loop) -- dbb8e7c.. -- WP-004 Python and benchmark rows

No wrong result was found in the bindings. Eight `fix` findings and one
`decide`, none high; all are resolved in this commit.

- Medium, `decide`: there was no multi-threaded CPU row, although the proposal
  promises one and the benchmark's spec asks for the crossover against it. No
  decision was needed: the row exists now, as a parallel version of the same
  computation that a test holds to the CPU classes. The README's claim that the
  single-threaded time divided by the threads bounds it is gone with it.
- Medium: an image without a time could show the time of an earlier image with
  the same file name. The entry is erased first.
- Medium: most phase congruency keywords could be swapped without a failing
  test. `parameters` reads them back, and a test sets each to its own value.
- Low to medium: `calibrate_frequency` changed the caller's calibration without
  the interpreter lock. It times into a copy and merges with the lock held.
- Low to medium: after a device failure every timed loop ran on the CPU for
  nothing. One untimed pass decides first.
- Low: `TOTAL` reads `0.000` for a column without a time. The README says so.
- Low: the `Switched Auto` row was not described. It is.
- Low: an array of rows x columns x 1 was accepted from Python. It is refused.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 482efd1.. -- WP-003 Calibration of the frequency operators

Six `fix` findings, no `decide`; all are fixed in this commit.

- Medium: a frequency operator that ran out of device memory at 3840x2160
  discarded the gradient calibration the command used to write. The command now
  writes what it could time, names the operator with the reason and exits with 1;
  `AnOperatorTheDeviceCannotRunIsReportedAndTheOthersAreWritten` holds it.
- Low: the gradient timer looked at the backend once, after the last pass, so a
  pass that fell back to the CPU could enter the median. Both timers check every
  pass.
- Low: a crossover has no upper end, so `auto` tries the card for images too
  large for it. The README says so and names mode `cpu`.
- Low: a host without a frequency timer was reported as a missing device, after
  the gradients were timed. It has its own message and is refused first.
- Low: two sizes with the same number of pixels were refused after the first
  operator was timed. They are refused before, and the header documents it.
- Low: the README did not say that the warm-up also hides the driver's
  compilation of the kernels.

## 2026-12-21 -- fresh-context reviewer (task loop) -- 3630fdf.. -- WP-002 The switched phase congruency operators

No wrong result was found on the device path by reading it against OpenCV's
source. Five `fix` findings and one `decide`, none high.

- Medium: `noise_method = -2`, the Rayleigh estimate, throws `cv::Exception` for
  a black image, dropped the device state for an error of the host, and was not
  documented. Resolved with the next one.
- Medium, `decide`: `rayleighMode` writes one value past its array for about 3
  percent of maxima, silently in an optimized build, and the new class made that
  reachable. Decided in D-001: the new class refuses the method.
- Medium: the constructor ran the Rayleigh estimate for `pc_lgf`. Gone with it.
- Low: the note on `pc_sqf`'s NaN named too many results and was missing from the
  header; `pc_lgf` had lost its test of a DFT size with two odd sides. Both are
  corrected, and `TwoOddDftSidesLeavePcSqfOnlyItsEvenResponse` holds the note.
- Low: a negative noise method without a meaning was accepted. It is refused.
- Low: the README understated the overflow. It names the refusal and the reason.

## 2026-12-21 -- fresh-context reviewer (task loop) -- e827ce4.. -- WP-001 The switched quadrature filter

No wrong result was found on the device path by reading it against OpenCV's
source. Six `fix` findings, no `decide`; all are fixed in this commit.

- Medium: the comparisons of the device test passed on an output of NaN, since
  a norm ignores it. Both helpers now require finite results, and the angle
  helper a mask that is not empty.
- Medium: no two images of the device test had the same size in a row, so the
  kept filter bank was never used. A mirrored image of the same size follows the
  first one.
- Medium: memory for the derived results was taken when they were read, outside
  the fallback to the CPU. It is taken with the filter bank now.
- Low to medium: a result read on the GPU was overwritten by the next image of
  the same size. `process` releases the cached images;
  `ADeviceResultIsNotChangedByTheNextImage` holds it.
- Low: a bandwidth of 1 divides by a zero logarithm. It is refused.
- Low: OpenCV ends the process when destroying a transform plan fails, so a lost
  device may not reach the fallback. A comment says so.

While fixing these, the bound on the direction was tied to the odd magnitude
instead of the energy: the direction of a short odd vector is not determined,
however large the energy is.
