# Tasks

## 1. WP-001 Own kernels and device memory

Depends: none
Touches: `MODULE.bazel`, `MODULE.bazel.lock`, `tools/bazel/cuda.bzl`, `libs/gpu/**`, `docs/BAZEL.md`

- [ ] 1.1 Reuse freed blocks through `DeviceMemoryPool`
  - Test: `libs/gpu/tests/test_device_memory_pool.cpp::DeviceMemoryPool` -- fails today because `gpu/device_memory_pool.hpp` does not exist; the cases use a counting host resource: same-size requests allocate once, a smaller request takes the smallest free block that fits, a request no free block fits frees the largest free one first, `release()` and the destructor return every free block, and a throwing upstream leaves the pool usable
  - Change: `libs/gpu/include/gpu/device_memory_pool.hpp`, `libs/gpu/src/device_memory_pool.cpp`, `libs/gpu/tests/test_device_memory_pool.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu:test_device_memory_pool`
- [ ] 1.2 Compile a package's `.cu` files with `project_cuda_library` and allocate CUDA memory through it
  - Test: `libs/gpu/tests/test_device_memory_pool.cpp::CudaMemory` -- fails today because `cuda_memory` does not exist; without CUDA it is null, with a device a block is allocated, reused and freed, and an index past the device count is refused; the device cases skip without a device
  - Change: `MODULE.bazel`, `MODULE.bazel.lock`, `tools/bazel/cuda.bzl`, `libs/gpu/BUILD.bazel`, `libs/gpu/include/gpu/device_memory_pool.hpp`, `libs/gpu/src/cuda_memory.cu`, `libs/gpu/src/device_memory_pool.cpp`, `libs/gpu/tests/test_device_memory_pool.cpp`, `docs/BAZEL.md`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:all`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp`

## 2. WP-002 Ordered index compaction

Depends: WP-001
Touches: `libs/gpu/**`, `docs/LICENSES.md`

- [ ] 2.1 List the nonzero pixels of a mask on a CUDA device in row-major order
  - Test: `libs/gpu/tests/test_compaction.cpp::DeviceCompaction` -- fails today because `gpu/compaction.hpp` does not exist; the device cases compare with a row-major host loop on an empty, a full, a sparse random and a one-row mask, on a mask with padded rows and on a region of a larger one, and check that a second call of the same size allocates nothing; they skip without a device, and a build without CUDA throws
  - Change: `libs/gpu/include/gpu/compaction.hpp`, `libs/gpu/src/compaction.cpp`, `libs/gpu/src/compaction_kernel.hpp`, `libs/gpu/src/compaction_kernel.cu`, `libs/gpu/BUILD.bazel`, `libs/gpu/tests/test_compaction.cpp`, `libs/gpu/README.md`, `docs/LICENSES.md`
  - Validate: `bazel test //libs/gpu/...`, `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:all`, `python3 -m tools.ci.targets run lint-cpp format-check-cpp`
