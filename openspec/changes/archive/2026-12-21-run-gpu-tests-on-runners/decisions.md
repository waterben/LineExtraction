# Decisions

## D-001 -- 2026-12-21 -- proposal -- defaulted
What: a test turns a missing device into a failure when `LSFM_REQUIRE_CUDA_DEVICE` is set, and the GPU jobs pass it with `--test_env`; the alternative of scanning the test logs for `SKIPPED` is not used.
Why: the question was how a skipped device test must not pass for nothing; the test itself knows it needs a device, a log scan breaks on a changed gtest message, and a local run without a GPU keeps skipping.

## D-002 -- 2026-12-21 -- proposal -- defaulted
What: the jobs test `//libs/gpu:all`, not the two named tests.
Why: the question was whether to name tests; a later GPU test in the package then runs without a workflow edit, and the package's other tests are CPU-only and cheap.
