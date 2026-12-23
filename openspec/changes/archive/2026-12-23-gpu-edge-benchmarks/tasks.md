# Tasks

## 1. WP-001 The edge sources in the calibration

Depends: none
Covers: The calibration times the edge sources
Touches: `libs/gpu/include/**`, `libs/gpu/src/**`, `libs/gpu/apps/**`, `libs/gpu/tests/**`, `libs/gpu/README.md`

- [x] 1.1 Time the switched edge sources and write their operations
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateEdges` -- fails today because `calibrate_edges` does not exist
  - Change: `libs/gpu/include/gpu/edge_source.hpp`, `libs/gpu/include/gpu/detail/edge_stage.hpp`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/apps/gpu_calibrate.cpp`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/...`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp docs-cpp`
  - Outcome: test-after (D-005); `bazel test //libs/gpu/... //libs/edge/... //evaluation/performance/...` after the merge of `cuda`: 34 pass, `test_cuda` skipped without CUDA. `test_calibrate` and `test_switched_edge_source` pass under AddressSanitizer at fae03fb. On a GTX 1060 (CUDA 12.6, `LSFM_REQUIRE_CUDA_DEVICE=1`) at 9f975cc, on Windows and Linux: all 20 targets of the GPU command pass, `test_calibrate` with 59 cases, no device case skipped. That a mode `cpu` source ignores a broken calibration file is checked by reading only. The linters exit 0; clang-tidy on the changed sources: 0 findings.

## 2. WP-002 The line detectors in the benchmark

Depends: none
Covers: The line detectors are benchmarked end to end; Every CPU task in the GPU comparison has a single-threaded and a multi-threaded variant
Touches: `evaluation/performance/src/**`, `evaluation/performance/support/**`, `evaluation/performance/tests/**`, `evaluation/performance/BUILD.bazel`

- [x] 2.1 Time four detectors on the CPU's and on the switched edge source
  - Test: `evaluation/performance/tests/test_parallel_edges.cpp::ParallelEdges`, `evaluation/performance/tests/test_device_task.cpp::DeviceTask` -- fail today because the baseline and the shared task do not exist
  - Change: `evaluation/performance/src/gpuLsd.cpp`, `evaluation/performance/support/device_task.hpp`, `evaluation/performance/src/gpuFrequency.cpp`, `evaluation/performance/support/parallel_edges.hpp`, `evaluation/performance/support/BUILD.bazel`, `evaluation/performance/tests/test_parallel_edges.cpp`, `evaluation/performance/tests/test_device_task.cpp`, `evaluation/performance/BUILD.bazel`
  - Validate: `bazel test //evaluation/performance:all`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //evaluation/performance:eval_performance`
  - Outcome: test-after (D-005); `bazel test //evaluation/performance:all` passes, `test_parallel_edges` and `test_device_task` under AddressSanitizer too. The CUDA build compiles; without a device each `Switched Cuda` row prints the reason and holds no time, and on the GTX 1060 no row was left out. No test covers the rows themselves, for which these two runs are the evidence. `test_device_task` holds the rule that drops a time; that a failed linking reaches it is checked by reading only.

## 3. WP-003 The edge sources in Python

Depends: WP-001
Covers: The switched edge sources are edge sources in Python
Touches: `libs/gpu/python/**`, `libs/edge/python/**`, `docs/BAZEL.md`, `README.md`

- [x] 3.1 Bind the switched edge sources, their calibration and the segment detectors they need
  - Test: `libs/gpu/python/tests/test_le_gpu.py`, `libs/edge/python/tests/test_le_edge.py` -- fail today because the names do not exist
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/BUILD.bazel`, `libs/gpu/python/README.md`, `docs/BAZEL.md`, `README.md`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/edge/python/src/edge_binding.cpp`, `libs/edge/python/src/module_le_edge.cpp`, `libs/edge/python/README.md`, `libs/edge/python/tests/test_le_edge.py`
  - Validate: `bazel test //libs/gpu/python/... //libs/edge/python/...`, `python3 -m tools.ci.targets run typecheck-py lint-py`
  - Outcome: test-after (D-005); `test_le_gpu` and `test_le_edge` pass here and, with a device, on Linux on the GTX 1060 at 9f975cc. The device case of `calibrate_edges`, added after it, passes there at 90037e1 (`test_le_gpu`: 99 passed, 3 skipped that need a machine without a device). The Bazel Python modules do not build on Windows, in `cuda` neither. `typecheck-py lint-py`: exit 0.

## 4. WP-004 The measurement

Depends: WP-001, WP-002, WP-003
Covers: Measured results are recorded with their setup
Touches: `evaluation/performance/**`, `docs/internal/backlog.md`, `libs/gpu/README.md`

- [x] 4.1 Record the times of the GTX 1060
  - Test: none -- a measurement on a machine with a GPU; the device cases of the tests above run there first
  - Change: `evaluation/performance/README.md`, `evaluation/performance/calibration/oxygen-gtx1060-edges.json`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run lint-spell proposals-check`
  - Outcome: measured at 8722658 on a quiet machine: three calibration runs and two of `GPU Lsd`, both of which the README records, since the GPU rows of `LsdEL` and `LsdEP` do not repeat. The default threshold fits the gradients and is too low for the Laplacian. `lint-spell proposals-check`: exit 0.
