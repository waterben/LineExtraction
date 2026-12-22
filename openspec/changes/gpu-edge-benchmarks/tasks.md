# Tasks

## 1. WP-001 The edge sources in the calibration

Depends: none
Covers: The calibration times the edge sources
Touches: `libs/gpu/include/**`, `libs/gpu/src/**`, `libs/gpu/tests/**`, `libs/gpu/README.md`

- [ ] 1.1 Time the switched edge sources and write their operations
  - Test: `libs/gpu/tests/test_calibrate.cpp::CalibrateEdges` -- fails today because `calibrate_edges` does not exist
  - Change: `libs/gpu/include/gpu/edge_source.hpp`, `libs/gpu/include/gpu/detail/edge_stage.hpp`, `libs/gpu/src/edge_stage.cpp`, `libs/gpu/include/gpu/calibrate.hpp`, `libs/gpu/src/calibrate.cpp`, `libs/gpu/tests/test_calibrate.cpp`, `libs/gpu/tests/test_switched_edge_source.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/...`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp docs-cpp`

## 2. WP-002 The line detectors in the benchmark

Depends: none
Covers: The line detectors are benchmarked end to end; Every CPU task in the GPU comparison has a single-threaded and a multi-threaded variant
Touches: `evaluation/performance/src/**`, `evaluation/performance/support/**`, `evaluation/performance/tests/**`, `evaluation/performance/BUILD.bazel`

- [ ] 2.1 Time four detectors on the CPU's and on the switched edge source
  - Test: `evaluation/performance/tests/test_parallel_edges.cpp::ParallelEdges`, `evaluation/performance/tests/test_device_task.cpp::DeviceTask` -- fail today because the baseline and the shared task do not exist
  - Change: `evaluation/performance/src/gpuLsd.cpp`, `evaluation/performance/support/device_task.hpp`, `evaluation/performance/src/gpuFrequency.cpp`, `evaluation/performance/support/parallel_edges.hpp`, `evaluation/performance/support/BUILD.bazel`, `evaluation/performance/tests/test_parallel_edges.cpp`, `evaluation/performance/tests/test_device_task.cpp`, `evaluation/performance/BUILD.bazel`
  - Validate: `bazel test //evaluation/performance:all`, `bazel build --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //evaluation/performance:eval_performance`

## 3. WP-003 The edge sources in Python

Depends: WP-001
Covers: The switched edge sources are edge sources in Python
Touches: `libs/gpu/python/**`, `libs/edge/python/**`, `docs/BAZEL.md`

- [ ] 3.1 Bind the switched edge sources, their calibration and the segment detectors they need
  - Test: `libs/gpu/python/tests/test_le_gpu.py`, `libs/edge/python/tests/test_le_edge.py` -- fail today because the names do not exist
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/BUILD.bazel`, `libs/gpu/python/README.md`, `docs/BAZEL.md`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/edge/python/src/edge_binding.cpp`, `libs/edge/python/src/module_le_edge.cpp`, `libs/edge/python/README.md`, `libs/edge/python/tests/test_le_edge.py`
  - Validate: `bazel test //libs/gpu/python/... //libs/edge/python/...`, `python3 -m tools.ci.targets run typecheck-py lint-py`

## 4. WP-004 The measurement

Depends: WP-001, WP-002, WP-003
Covers: Measured results are recorded with their setup
Touches: `evaluation/performance/**`, `docs/internal/backlog.md`, `libs/gpu/README.md`

- [ ] 4.1 Record the times of the GTX 1060
  - Test: none -- a measurement on a machine with a GPU; the device cases of the tests above run there first
  - Change: `evaluation/performance/README.md`, `evaluation/performance/calibration/oxygen-gtx1060-edges.json`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run lint-spell proposals-check`
