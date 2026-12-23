# Tasks

## 1. WP-001 Gap search and corner rule

Depends: none
Covers: Chains are joined over gaps; The corner rule cuts chains where they turn sharply; The line chain detector is a line segment detector with the settings of `LsdCC`; The device finds the segments of the CPU
Touches: `libs/gpu/**`, `docs/**`

- [x] 1.1 Join chains over gaps and cut them at sharp corners, on the CPU and on the device
  - Test: `libs/gpu/tests/test_line_chains.cpp::LineChains` -- fails today because `link_chains` takes no gap and `cut_chains` does not exist; its device cases skip without a device
  - Change: `libs/gpu/src/line_rules.hpp`, `libs/gpu/include/gpu/detail/line_chains.hpp`, `libs/gpu/src/chain_edges.hpp`, `libs/gpu/src/line_chains.cpp`, `libs/gpu/src/chain_kernel.hpp`, `libs/gpu/src/chain_kernel.cu`, `libs/gpu/src/segment_kernel.hpp`, `libs/gpu/src/segment_kernel.cu`, `libs/gpu/src/line_chains_cuda.cpp`, `libs/gpu/tests/test_line_chains.cpp`, `docs/adr/0100-link-edge-pixels-in-parallel.md`
  - Validate: `bazel test //libs/gpu:test_line_chains`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_line_chains`
  - Outcome: the new cases could not be built before, since `link_chains` took no gap and `cut_chains` did not exist; all pass now in both builds, the device cases skipped for want of a device. The kernels, compiled for the host and run in random order, gave the segments of the CPU form on 15 photos with 6 settings: 241854 segments, none different
- [x] 1.2 Give `LsdChains` and `LineStream` both settings
  - Test: `libs/gpu/tests/test_lsd_chains.cpp::Detector`, `libs/gpu/tests/test_line_stream.cpp::Settings` -- fail today because neither has the settings
  - Change: `libs/gpu/include/gpu/lsd_chains.hpp`, `libs/gpu/include/gpu/line_stream.hpp`, `libs/gpu/include/gpu/detail/chain_switch.hpp`, `libs/gpu/src/chain_switch.cpp`, `libs/gpu/tests/test_lsd_chains.cpp`, `libs/gpu/tests/test_line_stream.cpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_lsd_chains //libs/gpu:test_line_stream`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_lsd_chains //libs/gpu:test_line_stream`
  - Outcome: the cases failed to build before, since neither class had the settings; both test programs pass now in both builds

## 2. WP-002 Python

Depends: WP-001
Covers: The line chain detector is a line segment detector with the settings of `LsdCC`
Touches: `libs/gpu/python/**`

- [x] 2.1 Expose both settings in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_lsd_chains_gap_search_and_corner_rule` -- fails today because the classes take neither argument
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
  - Outcome: the test failed before, since neither class took the arguments; `//libs/gpu/python/...` and the type check pass now

## 3. WP-003 Measurements

Depends: WP-001
Covers: Chains are joined over gaps; The corner rule cuts chains where they turn sharply
Touches: `evaluation/performance/**`

- [x] 3.1 Compare both detectors without gaps and with the corner rule, and record the accuracy and the times
  - Test: none -- a command that prints a table has no assertion; running it on the photos is its check
  - Change: `evaluation/performance/tools/compare_line_chains.cpp`, `evaluation/performance/README.md`, `evaluation/performance/src/lsd.cpp`, `evaluation/performance/src/gpuLsd.cpp`
  - Validate: `bazel build -c opt //evaluation/performance:compare_line_chains`
  - Outcome: the command builds, and its tables are in `evaluation/performance/README.md`. On oxygen (GTX 1060) `//libs/gpu:all` and `test_cuda` pass at 0ee895c on Linux and Windows, 386 cases, 1 skipped for want of a machine without a device, and `--time 50` found the segments of the CPU on the device in every run
