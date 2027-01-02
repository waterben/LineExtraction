# Review

## 2026-12-21 -- openspec-verify -- b59b644 -- no CRITICAL, two warnings

Mode: first (no earlier verify pass). Base: `origin/cuda`.

- Completeness: all four tasks are ticked. No `Deferred:` line.
- Correctness: both requirements are on a group's `Covers:` line. "A machine without a GPU still skips" and the failure without a device are proven by the recorded runs of 1.1 and 1.2 (accepted, not rerun). `DeviceMatchesCpu` asserts that the device ran, so a fallback to the CPU cannot pass for it.
- Coherence: the code follows the proposal's Decisions. Of the documents the lister shows as unchanged, those that describe the GPU tests are still accurate; `openspec/specs/tooling-cuda-build-ci/spec.md` changes through the delta at archive.
- Branch: no correctness, security or license finding. The gates that keep a fork off the runners are unchanged.
- Decision log: well formed, nothing open.
- Checks: run here: `openspec validate --strict` and `task-format-check` pass. Reported by the session as passing on this tree, not rerun: `lint-actions`, `workflow-check`, `lint-yaml`, `lint-spell`, `format-check-cpp`, `lint-cpp`. Left to CI: clang-tidy, the rest of the gate, the hosted CUDA build and the Windows build. That Windows build has no CUDA, so only the `windows` GPU job compiles `//libs/gpu:all` with CUDA and MSVC.

WARNING: the changed job has never run on a GPU runner (`.github/workflows/cuda-gpu.yml:75` and `:116`; `tasks.md`, tasks 1.1 and 2.1), so the scenario "A labeled pull request runs the CUDA tests on a GPU runner" and the pass of `DeviceMatchesCpu` on a device are unproven. The `Outcome:` lines say "Not run", not `Deferred:`. It needs a registered runner and the `ci:gpu` label, or a run by hand; name it in the pull request.

WARNING: `libs/gpu/README.md:103` and `evaluation/performance/BUILD.bazel:48` changed outside every task's `Change:` lines (the proposal's Impact names both). That is a cause for the full check, which was not run, on the session's instruction; CI's gate has to cover it.

SUGGESTION: `docs/development/ci.md:830` gives a `cuda13` runner as an example, but neither job passes `--@opencv//:cuda_arch` or `--@@rules_cuda+//cuda:archs`, which `docs/BAZEL.md` says a CUDA 13 build needs. This predates the change; such a runner would fail.

SUGGESTION: D-001 (defaulted): a missing device fails through `LSFM_REQUIRE_CUDA_DEVICE`, not a log scan. Open to review with `openspec-walkthrough`.

SUGGESTION: D-002 (defaulted): the jobs test `//libs/gpu:all`, not two named tests. Open to review with `openspec-walkthrough`.

## 2026-12-21 -- fresh-context reviewer (task loop) -- 05120e8.. -- WP-002 The GPU jobs run the `libs/gpu` tests and require a device

- `fix`, medium: Bazel keeps test results between jobs on a runner and does not see the GPU, so a cached pass would hide a device that is gone. Fixed: `--cache_test_results=no` in both jobs, stated in the spec delta and in `docs/development/ci.md`.
- `fix`, low: the `libs/gpu` tests have a one-minute timeout, and the driver compiles the kernels on their first run; not measured. Fixed: `--test_timeout=300` in both jobs.

## 2026-12-21 -- fresh-context reviewer (task loop) -- ccb85ba.. -- WP-001 A GPU test fails without a device when the job requires one

- `fix`, low: `libs/gpu/tests/test_switched_gradient.cpp` failed with "no CUDA device" also where the card exists and the build cannot run on it. Fixed: "no usable CUDA device".
- `fix`, low: `libs/gpu/README.md` and the comment on `test_cuda` in `evaluation/performance/BUILD.bazel` said only that the tests skip. Fixed in both.
- `fix`, low: the variable was read by three copies of a `getenv` helper. Fixed: the two `libs/gpu` tests use `lsfm::process_environment()`; `test_cuda` keeps its own, since it does not link `lib_gpu`.
