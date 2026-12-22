# Review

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
