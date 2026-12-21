# Review

## 2026-12-21 -- fresh-context reviewer (task loop) -- 05120e8.. -- WP-002 The GPU jobs run the `libs/gpu` tests and require a device

- `fix`, medium: Bazel keeps test results between jobs on a runner and does not see the GPU, so a cached pass would hide a device that is gone. Fixed: `--cache_test_results=no` in both jobs, stated in the spec delta and in `docs/development/ci.md`.
- `fix`, low: the `libs/gpu` tests have a one-minute timeout, and the driver compiles the kernels on their first run; not measured. Fixed: `--test_timeout=300` in both jobs.

## 2026-12-21 -- fresh-context reviewer (task loop) -- ccb85ba.. -- WP-001 A GPU test fails without a device when the job requires one

- `fix`, low: `libs/gpu/tests/test_switched_gradient.cpp` failed with "no CUDA device" also where the card exists and the build cannot run on it. Fixed: "no usable CUDA device".
- `fix`, low: `libs/gpu/README.md` and the comment on `test_cuda` in `evaluation/performance/BUILD.bazel` said only that the tests skip. Fixed in both.
- `fix`, low: the variable was read by three copies of a `getenv` helper. Fixed: the two `libs/gpu` tests use `lsfm::process_environment()`; `test_cuda` keeps its own, since it does not link `lib_gpu`.
