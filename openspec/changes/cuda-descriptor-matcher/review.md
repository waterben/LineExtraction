# Review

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
