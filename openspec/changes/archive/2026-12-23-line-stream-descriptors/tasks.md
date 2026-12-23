# Tasks

## 1. WP-001 The descriptors of a frame

Depends: none
Covers: A frame can come with the descriptors of its segments; The descriptors are computed where the frame is
Touches: `libs/gpu/**`, `docs/internal/backlog.md`

- [x] 1.1 Describe the segments a detection left on the device
  - Test: `libs/gpu/tests/test_line_chains.cpp::LineChainsOnDevice` -- fails today because `DeviceLineChains` has no `describe`; it skips without a device
  - Change: `libs/gpu/include/gpu/detail/device_line_chains.hpp`, `libs/gpu/src/line_chains_cuda.cpp`, `libs/gpu/src/lbd.cpp`, `libs/gpu/src/lbd_kernel.hpp`, `libs/gpu/src/lbd_kernel.cu`, `libs/gpu/src/lbd_descriptors.hpp`, `libs/gpu/src/lbd_descriptors.cpp`, `libs/gpu/include/gpu/detail/line_chains.hpp`, `libs/gpu/src/line_chains.cpp`, `libs/gpu/tests/test_line_chains.cpp`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_line_chains //libs/gpu:test_switched_lbd`
  - Outcome: both pass, with the device cases skipped in the cloud. On oxygen (GTX 1060, CUDA 12.6, Linux) at 290a028 they pass with the device: 81352 descriptors equal the CPU's in every value, and 54 segments without a line have none
- [x] 1.2 Give the descriptors with a frame's segments
  - Test: `libs/gpu/tests/test_line_stream.cpp::Descriptors` -- fails today because the settings have no `descriptors`
  - Change: `libs/gpu/include/gpu/line_stream.hpp`, `libs/gpu/include/gpu/detail/chain_stream.hpp`, `libs/gpu/src/chain_stream.cpp`, `libs/gpu/tests/test_line_stream.cpp`, `libs/gpu/README.md`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/gpu:test_line_stream //libs/gpu:test_lsd_chains`, `bazel test --config=tsan //libs/gpu:test_line_stream`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_line_stream`
  - Outcome: the CPU, the ThreadSanitizer and the CUDA run pass, and so do the device cases on oxygen at 290a028. Making 2571 descriptors from their sums took 5 ms on one thread, so they are made on OpenCV's threads

## 2. WP-002 Python

Depends: WP-001
Covers: The stream is available from Python
Touches: `libs/gpu/python/**`

- [x] 2.1 Expose the descriptors in `le_gpu`
  - Test: `libs/gpu/python/tests/test_le_gpu.py::test_line_stream_descriptors` -- fails today because `LineStream` takes no `descriptors`
  - Change: `libs/gpu/python/src/gpu_binding.cpp`, `libs/gpu/python/tests/test_le_gpu.py`, `libs/gpu/python/README.md`
  - Validate: `bazel test //libs/gpu/python/...`, `python3 -m tools.ci.targets run typecheck-py`
  - Outcome: both pass

## 3. WP-003 Measurements

Depends: WP-001
Covers: The descriptors are computed where the frame is
Touches: `libs/gpu/**`, `evaluation/performance/**`

- [x] 3.1 Time the stream with descriptors
  - Test: none -- a benchmark row and a command that prints times have no assertion; running both on the CPU is their check
  - Change: `libs/gpu/benchmarks/bench_line_stream.cpp`, `evaluation/performance/tools/measure_line_stream.cpp`, `evaluation/performance/README.md`, `libs/gpu/README.md`
  - Validate: `bazel run -c opt //evaluation/performance:measure_line_stream`, `bazel run -c opt //libs/gpu:bench_line_stream`
  - Outcome: both run on the CPU and on oxygen. The descriptors add about 2 ms per frame at 1920x1080 and 6 to 7 ms at 3840x2160, on Linux and Windows beside CI jobs; `bench_line_stream` was too disturbed there to record its rows
