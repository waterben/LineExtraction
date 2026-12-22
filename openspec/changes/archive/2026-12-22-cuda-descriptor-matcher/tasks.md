# Tasks

## 1. WP-001 The CPU path of the switched matcher

Depends: none
Covers: The switched matcher follows the backend policy; The CPU path is the CPU matcher
Touches: `libs/gpu/**`

- [x] 1.1 Match on the CPU through `SwitchedMatcher` and report the backend and the reason
  - Test: `libs/gpu/tests/test_switched_matcher.cpp::CpuPath` -- fails today because `gpu/matcher.hpp` does not exist
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/matcher.hpp`, `libs/gpu/src/matcher.cpp`, `libs/gpu/tests/test_switched_matcher.cpp`
  - Validate: `bazel test //libs/gpu:test_switched_matcher`, `python3 -m tools.ci.targets run lint-cpp`
  - Outcome: 2026-12-21: red: `bazel test //libs/gpu:test_switched_matcher` failed to build, `gpu/matcher.hpp: No such file or directory`; green: the same command passes, 17 `CpuPath` cases (matches equal to `FmBruteForce` for k 0, 1, 2, 5 and more than the candidates, with a maximum distance, masks and regions of a larger matrix; the backend and reason in each mode; k 0, the pair threshold on included pairs and the calibration of `match.l2.<size>`; empty and wholly masked sets; refused input). `lint-cpp`, `format-check-cpp`, `doc-check-cpp`, `license-check` and `core-build` (93 of 93 tests) pass through `python3 -m tools.ci.targets run <target>`; `uv run python -m tools.cpp.clang_tidy --files libs/gpu/src/matcher.cpp libs/gpu/tests/test_switched_matcher.cpp` reports no finding. Where the policy chooses CUDA, the CPU runs with the reason `this build has no CUDA matcher`, which the GPU path replaces; no CUDA build was run. After the review: the matcher headers split into `//libs/lfd:lib_lfd_matching`; `bazel test //libs/gpu/... //libs/lfd/...` passes (12 tests), `lint-cpp`, `format-check-cpp`, `doc-check-cpp` and `license-check` pass again. After the verification: the reason of mode `auto` says `the size <n>` instead of pixels, since matching passes pairs; `bazel test //libs/gpu/...` passes (9 of 9).

## 2. WP-002 The GPU path

Depends: WP-001
Covers: The GPU matches equal the CPU matches
Touches: `tools/bazel/registry/modules/opencv_contrib/**`, `MODULE.bazel.lock`, `libs/gpu/**`, `docs/BAZEL.md`, `tools/bazel/features/README.md`

- [x] 2.1 Build `cudawarping` and `cudafeatures2d` with the CUDA flag
  - Test: none -- a build rule has no assertion; the CUDA build of the target is its check
  - Change: `tools/bazel/registry/modules/opencv_contrib/4.12.0/overlay/BUILD.bazel`, `tools/bazel/registry/modules/opencv_contrib/4.12.0/source.json`, `tools/bazel/registry/modules/opencv_contrib/4.12.0/MODULE.bazel`, `MODULE.bazel.lock`, `docs/BAZEL.md`, `tools/bazel/features/README.md`
  - Validate: `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 @opencv_contrib//:cudafeatures2d`
  - Outcome: 2026-12-21: red: none, a build rule has no assertion; green: `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 @opencv_contrib//:cudafeatures2d` builds both whole modules without a patch, and `bazel build //libs/gpu/...` without CUDA builds. `bazel mod deps --lockfile_mode=error` passes, so `MODULE.bazel.lock` is unchanged. `uv run python -m tools.agents.project_overlay match <changed paths>` reports the `local-registry` stop for the module's three files, which the `toolchain` grant covers.
- [x] 2.2 Match on the device and return the CPU path's distances
  - Test: `libs/gpu/tests/test_switched_matcher.cpp::DeviceMatchesCpu` -- fails today because there is no CUDA path; skips without a device
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/src/device_matcher.hpp`, `libs/gpu/src/matcher_cuda.cpp`, `libs/gpu/src/matcher.cpp`, `libs/gpu/tests/test_switched_matcher.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_matcher`
  - Outcome: 2026-12-21: red: with the CUDA flags, `bazel test //libs/gpu:test_switched_matcher` failed `DevicePath.ADeviceErrorRunsOnTheCpuAndSaysSo` with the reason `this build has no CUDA matcher`, and `DeviceMatchesCpu` skipped; then `bazel test //libs/gpu:test_switched_matcher` failed to build, `gpu/detail/match_graph.hpp: No such file or directory`. green: `bazel test //libs/gpu/...` passes (9 of 9), and `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_switched_matcher //libs/gpu:test_switched_gradient` passes, 21 matcher cases with `DeviceMatchesCpu` skipped; `bazel build` of `//libs/gpu/...` with the same flags builds. With a temporary host stand-in for the device, not committed, `DeviceMatchesCpu` passed on the CPU, which checks its comparison and the path around the device, not the device. `lint-cpp`, `format-check-cpp`, `doc-check-cpp`, `license-check` and `core-build` (93 of 93 tests) pass through `python3 -m tools.ci.targets run <target>`; `uv run python -m tools.cpp.clang_tidy --files libs/gpu/src/matcher.cpp libs/gpu/src/matcher_cuda.cpp libs/gpu/tests/test_switched_matcher.cpp` reports no finding, on the build without CUDA. After the review: a query the device leaves short runs on the CPU, and two device cases joined (`OneMatcherFollowsChangingSizes`, `ADistanceTheDeviceCannotRankRunsOnTheCpu`); the two `bazel test` commands, `lint-cpp`, `format-check-cpp`, `doc-check-cpp` and clang-tidy pass again.
    2026-12-21: `bazel test --//tools/bazel/features:cuda=true //libs/gpu:test_switched_matcher` ran on a GTX 1060 (WSL, CUDA 12.6) at the commit of this task: 24 of 24 cases pass, none skipped, `DeviceMatchesCpu`, `OneMatcherFollowsChangingSizes` and `ADistanceTheDeviceCannotRankRunsOnTheCpu` among them. 2026-12-22: the device cases fail instead of skipping where `LSFM_REQUIRE_CUDA_DEVICE` is set and no device is usable, checked with the variable on a machine without a GPU (3 fail, 21 pass), and the cases without a pair assert their reason's text.

## 3. WP-003 Calibration and benchmark

Depends: WP-002
Covers: The calibration command measures matching
Touches: `libs/gpu/**`

- [x] 3.1 Time matching and write its crossover with `lsfm_gpu_calibrate`
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateMatching` -- fails today because the calibration has no matching operation
  - Change: `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu:test_calibrate`, `bazel build //libs/gpu:lsfm_gpu_calibrate`
  - Outcome: 2026-12-21: red: `bazel test //libs/gpu:test_calibrate` failed to build, `calibrate_matching` is not a member of `lsfm` and `CalibrationHost` has no member `time_matching`; green: the same command passes, 20 cases, 11 of them `CalibrateMatching` (with stub timers: the crossover in descriptor pairs, `match.l2.72` next to the gradients in the written file, `--counts` reaching the timer, bad counts as usage errors, nothing written without a device; with the machine's timer: the error that the GPU path did not run), and with the CUDA flags too; `bazel build //libs/gpu:lsfm_gpu_calibrate` builds, and `bazel run` of it reports `no usable CUDA device 0 to calibrate`. No timing on a device was taken: this session has no GPU. The comments of `gpu/calibration.hpp`, `apps/gpu_calibrate.cpp` and `docs/BAZEL.md` follow.
- [x] 3.2 Add a Google Benchmark of the matcher in each mode
  - Test: none -- a benchmark row has no assertion; building and listing it is its check
  - Change: `libs/gpu/BUILD.bazel`, `libs/gpu/benchmarks/bench_matcher.cpp`, `libs/gpu/README.md`
  - Validate: `bazel build //libs/gpu/...`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu/...`
  - Outcome: 2026-12-21: red: none, a benchmark row has no assertion; green: both `bazel build` commands pass, and the query of the `bench-cpp` target lists `//libs/gpu:bench_matcher`. `bazel run -c opt //libs/gpu:bench_matcher` on a 4-core machine without a GPU exits 0: the `cpu` rows take 0.18 s, 3.0 s and 17 s at 1000, 4000 and 10000, the `auto` rows run on the CPU, and the `cuda` rows are skipped with `no usable CUDA device`. `bazel test //libs/gpu/...` passes (9 of 9); `lint-cpp`, `format-check-cpp`, `doc-check-cpp`, `lint-spell`, `license-check` and `core-build` (93 of 93 tests) pass through `python3 -m tools.ci.targets run <target>`; `uv run python -m tools.cpp.clang_tidy --files libs/gpu/src/calibrate.cpp libs/gpu/tests/test_calibrate.cpp libs/gpu/benchmarks/bench_matcher.cpp libs/gpu/apps/gpu_calibrate.cpp` reports no finding. The rows on a device were not run: this session has no GPU. After the review: every timed pass checks its backend; `bazel test //libs/gpu/...` (9 of 9), `test_calibrate` and `//libs/gpu/...` with the CUDA flags, the 1000 and 10000 rows of `bench_matcher`, `lint-cpp`, `format-check-cpp`, `doc-check-cpp`, `lint-spell` and clang-tidy pass again. On oxygen's GTX 1060 at commit b2bd5b1 (WSL, CUDA 12.6, `-c opt`): `bazel test //libs/gpu:all` passes 8 of 8 targets with every device case run; `bench_matcher` takes 155 ms, 2706 ms and 17489 ms on the CPU and 1.38 ms, 10.2 ms and 52.8 ms on the GPU at 1000, 4000 and 10000; `lsfm_gpu_calibrate` finds the crossover of `match.l2.72` at 2500 pairs, the smallest size measured. Natively on Windows (MSVC, CUDA 12.6) `test_switched_matcher` passes 24 of 24 and `test_calibrate` 20 of 20. The numbers are in `evaluation/performance/README.md`.

## 4. WP-004 Python

Depends: WP-001
Covers: The switched matcher is available from Python
Touches: `libs/gpu/python/**`

- [x] 4.1 Expose `SwitchedMatcher` in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_switched_matcher_cpu_mode` -- fails today because `le_gpu` has no matcher
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
  - Outcome: 2026-12-22: red: `bazel test //libs/gpu/python/...` failed the 16 new cases with `module 'le_gpu' has no attribute 'SwitchedMatcher'` (one with `matcher_operation`), after `test_le_gpu.py` got the `__main__` block it lacked: without it the Bazel test ran no case and passed. green: the same command passes, 36 cases, and so does the run with `--//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6`; no device case was run: this session has no GPU. `typecheck-py`, `lint-cpp`, `format-check-cpp`, `doc-check-cpp`, `lint-spell` and `py-test-exit-check` pass through `python3 -m tools.ci.targets run <target>`; `uv run ruff check --force-exclude .` and `uv run ruff format --check libs/gpu/python` pass; `uv run python -m tools.cpp.clang_tidy --files libs/gpu/python/src/gpu_binding.cpp` reports no finding. `le_gpu.matcher_operation(size)` is exposed beside the class, and `libs/gpu/README.md` and `docs/BAZEL.md` name the matcher among what `le_gpu` holds. After the review (masks through NumPy, a mask of 0 entries refused): `bazel test //libs/gpu/python/...` passes 37 cases, `typecheck-py`, `lint-cpp`, `format-check-cpp`, `lint-spell`, `ruff check`, clang-tidy and mypy on the test file pass.
