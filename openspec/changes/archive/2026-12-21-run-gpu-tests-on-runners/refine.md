# Refine

## 2026-12-21 -- architecture

Baseline: `.github/workflows/cuda-gpu.yml` runs `bazel test --//tools/bazel/features:cuda=true --test_output=errors //evaluation/performance:test_cuda` in the `gpu` and `windows` jobs; `libs/gpu/tests/test_switched_gradient.cpp:203` (`DeviceMatchesCpu`) and `libs/gpu/tests/test_cuda_device.cpp:29` skip without a device, as does `evaluation/performance/tests/test_cuda.cpp:20`.

No finding: no boundary moves, no compatibility promise changes (a variable that is unset leaves every test as it is), no input is untrusted (the variable only turns a skip into a failure), and the two work packages are small. The tracked documents the change makes stale, `docs/development/ci.md` and `docs/BAZEL.md`, have tasks in WP-002.

## 2026-12-21 -- readiness

- Dry red: the two `libs/gpu` test files exist, and their device cases are compiled only with `LSFM_WITH_CUDA`; the session builds with CUDA 12.6 and has no GPU, so the red step is the run with the variable set that today reports the case as skipped. Read, not run, until task 1.1.
- Checks: `tools/dev/check-available.sh` reports every `Validate:` command available.
- Planned, not stumbled on: no toolchain, dependency or recorded-contract change.
- Questions: none left; the two the proposal raised are `defaulted` decisions D-001 and D-002.
- Grants: none (workflow standard).
- Dependencies: `waves deps` reports WP-002 on 1.1 and 1.2 as `disjoint`. Kept: the workflow's variable has no effect before the tests read it, and the documents describe both; the chain is short, so it serializes nothing that matters.
- Size: every task changes one or two files.
- Unknowns: whether a GPU runner is registered and online, which no session can read; the first labeled run shows it.
- Testing mode: tdd stands for WP-001; WP-002 tasks have `Test: none`.

Verdict: ready: unattended
