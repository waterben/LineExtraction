# Review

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
