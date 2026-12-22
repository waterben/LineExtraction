# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- b2bd5b1.. -- WP-004 Python

The returned arrays own their data, equal the graph's entries in value and order,
and the inputs are shared for the call alone. Four findings, all `fix`, all fixed:

- An empty mask matched every row, because the C++ matcher reads an empty mask
  as none. A given mask must have one entry per row now, 0 rows included.
- The stub refused a NumPy mask, and a float mask raised `TypeError`. A mask is
  anything NumPy turns into truth values.
- The README sent a gradients-only calibration to `LSFM_CALIBRATION`, which
  replaces the file with the matching crossover rather than adding to it. It
  says so and names the command that measures both.
- The assertion on `reason` held before any match; it compares the text now.

Found by the implementation: `test_le_gpu.py` had no main block, so Bazel
reported it as passed without running a case. It runs all of them now. The check
meant to catch this reads `py_test` rules only, not the `project_pybind_tests`
macro, which is recorded in the backlog.

## 2026-12-21 -- fresh-context reviewer (task loop) -- 3680fd5.. -- WP-003 Calibration and benchmark

The timing, the option parsing, the written file and the stub cases were read
and hold. Three findings, all `fix`, all fixed:

- The documented calibration commands built without `-c opt`, where the CPU
  paths are several times slower and the crossover comes out too low. Both
  commands carry the flag and the README says why.
- The timers and `bench_matcher` looked at the backend only after the loop, so
  a pass that fell back to the CPU in the middle counted as GPU time. Every
  timed pass is checked now, for the gradient too.
- Nothing said that a run measures gradients and matching and replaces the
  whole file, so a custom `--sizes` alone resets the matching sweep. The README
  and the comment of `run_calibrate_command` say it.

Also changed: the message for two samples of one size no longer says "pixels".

## 2026-12-21 -- fresh-context reviewer (task loop) -- 5f5c6b5.. -- WP-002 The GPU path

The OpenCV calls, both result layouts, the exceptions and the fields of the
graph were read against OpenCV's sources and `FmBruteForce` and are correct for
finite distances. Two findings, both `fix`, both fixed:

- A pair at a distance that is not a finite `float` came back from the device as
  "none" and was dropped, so a NaN descriptor (LBD of a flat region) had no
  match on the device and `k` on the CPU. Such a call now runs on the CPU with a
  reason of its own and keeps the device state.
- No device case used one matcher twice. `OneMatcherFollowsChangingSizes` does,
  across both result layouts.

Noted for the calibration: device time grows with `k` times the pairs for `k`
other than 2, while the policy sees the pairs alone.

## 2026-12-21 -- fresh-context reviewer (task loop) -- 82cda25.. -- WP-001 The CPU path of the switched matcher

The matching logic is clean: the results, the input checks and the state after an
exception match `FmBruteForce` and the spec. Two findings:

- `decide`: `lib_gpu` on `lib_lfd` made `le_gpu.so` and `lsfm_gpu_calibrate`
  load the system's ARPACK, LAPACK and BLAS (`readelf -d`), so the wheel's
  `le_gpu` would not import without them. Decided as D-004: the matcher's
  headers are a target of their own, `lib_lfd_matching`; `le_gpu.so` needs only
  the C and C++ runtime again.
- `fix`: the comments of `Workload::pixels` and `BackendPolicy` in
  `gpu/backend.hpp` spoke of pixels only, while matching passes descriptor
  pairs. Fixed.
