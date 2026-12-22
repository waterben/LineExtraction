# Tasks

## 1. WP-001 The stream

Depends: none
Covers: Frames are detected in the background and come back in order; The frames in flight are bounded; A frame gives the segments of `LsdChains`; The upload overlaps the detection; Bad input is refused when it is given
Touches: `libs/gpu/**`, `docs/internal/backlog.md`

- [ ] 1.1 Detect an image that is already on the device
  - Test: `libs/gpu/tests/test_line_chains.cpp::LineChainsOnDevice` -- fails today because `DeviceLineChains` takes host images alone; it skips without a device
  - Change: `libs/gpu/include/gpu/detail/device_frame.hpp`, `libs/gpu/src/device_frame_buffers.hpp`, `libs/gpu/src/device_frame.cpp`, `libs/gpu/include/gpu/detail/device_line_chains.hpp`, `libs/gpu/src/line_chains_cuda.cpp`, `libs/gpu/src/device_derivatives.hpp`, `libs/gpu/src/device_derivatives.cpp`, `libs/gpu/tests/test_line_chains.cpp`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_line_chains`
- [ ] 1.2 Stream frames through `LineStream`
  - Test: `libs/gpu/tests/test_line_stream.cpp` -- fails today because `gpu/line_stream.hpp` does not exist; its device cases skip without a device
  - Change: `libs/gpu/include/gpu/line_stream.hpp`, `libs/gpu/include/gpu/detail/chain_stream.hpp`, `libs/gpu/src/chain_stream.cpp`, `libs/gpu/include/gpu/detail/chain_switch.hpp`, `libs/gpu/src/chain_switch.cpp`, `libs/gpu/tests/test_line_stream.cpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_line_stream //libs/gpu:test_lsd_chains`, `bazel test --config=tsan //libs/gpu:test_line_stream`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_line_stream`

## 2. WP-002 Measurements

Depends: WP-001
Covers: The upload overlaps the detection
Touches: `libs/gpu/**`, `evaluation/performance/**`, `docs/BAZEL.md`

- [ ] 2.1 Time the stream beside `LsdChains`
  - Test: none -- a benchmark row has no assertion; building and running it on the CPU is its check
  - Change: `libs/gpu/benchmarks/bench_line_stream.cpp`, `libs/gpu/README.md`, `docs/BAZEL.md`
  - Validate: `bazel run -c opt //libs/gpu:bench_line_stream`
- [ ] 2.2 Print the time from frame to segments at a camera's rate
  - Test: none -- the command prints times; a short run in mode cpu is its check
  - Change: `evaluation/performance/tools/measure_line_stream.cpp`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/README.md`
  - Validate: `bazel run -c opt //evaluation/performance:measure_line_stream`

## 3. WP-003 Python

Depends: WP-001
Covers: The stream is available from Python
Touches: `libs/gpu/python/**`, `README.md`

- [ ] 3.1 Expose `LineStream` in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_line_stream_cpu_mode` -- fails today because `le_gpu` has no such class
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/src/module_le_gpu.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`, `README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
