# Review

## 2026-12-21 -- fresh-context reviewer (task loop) -- ccb85ba.. -- WP-001 A GPU test fails without a device when the job requires one

- `fix`, low: `libs/gpu/tests/test_switched_gradient.cpp` failed with "no CUDA device" also where the card exists and the build cannot run on it. Fixed: "no usable CUDA device".
- `fix`, low: `libs/gpu/README.md` and the comment on `test_cuda` in `evaluation/performance/BUILD.bazel` said only that the tests skip. Fixed in both.
- `fix`, low: the variable was read by three copies of a `getenv` helper. Fixed: the two `libs/gpu` tests use `lsfm::process_environment()`; `test_cuda` keeps its own, since it does not link `lib_gpu`.
