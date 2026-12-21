//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "compaction_kernel.hpp"
#include "current_device.cuh"
#include <thrust/copy.h>
#include <thrust/execution_policy.h>
#include <thrust/iterator/counting_iterator.h>
#include <thrust/system_error.h>

#include <cstddef>
#include <cuda_runtime.h>
#include <memory_resource>
#include <stdexcept>
#include <string>
#include <vector>

namespace lsfm {
namespace detail {
namespace {

// What every request to the resource asks for: the alignment cudaMalloc gives, and more than any kernel here needs.
constexpr std::size_t kAlignment = 256;

// The rows of an uploaded mask start at multiples of this many bytes, so the kernel runs on a pitched mask here as it
// does on a stage's own device image.
constexpr std::size_t kRowAlignment = 64;

/// @brief Device memory from a resource, given back on leaving.
class DeviceBlock {
 public:
  DeviceBlock(std::pmr::memory_resource& memory, std::size_t bytes)
      : memory_(memory), bytes_(bytes), ptr_(memory.allocate(bytes, kAlignment)) {}

  ~DeviceBlock() { memory_.deallocate(ptr_, bytes_, kAlignment); }

  DeviceBlock(const DeviceBlock&) = delete;
  DeviceBlock& operator=(const DeviceBlock&) = delete;

  template <typename T>
  [[nodiscard]] T* as() const noexcept {
    return static_cast<T*>(ptr_);
  }

 private:
  std::pmr::memory_resource& memory_;
  std::size_t bytes_;
  void* ptr_;
};

/// @brief Hands Thrust its scratch memory from a resource.
struct ScratchAllocator {
  using value_type = char;

  std::pmr::memory_resource* memory = nullptr;

  char* allocate(std::ptrdiff_t bytes) {
    return static_cast<char*>(memory->allocate(static_cast<std::size_t>(bytes), kAlignment));
  }

  void deallocate(char* ptr, std::size_t bytes) { memory->deallocate(ptr, bytes, kAlignment); }
};

/// @brief Whether the pixel at a linear index of a pitched mask is nonzero.
struct NonZero {
  const unsigned char* mask = nullptr;
  std::size_t step = 0;
  int cols = 0;

  __host__ __device__ bool operator()(int index) const {
    return mask[static_cast<std::size_t>(index / cols) * step + static_cast<std::size_t>(index % cols)] != 0;
  }
};

/// @brief Throw what a failed CUDA call says, leaving no last error behind.
void check(cudaError_t status, const char* action) {
  if (status == cudaSuccess) return;
  static_cast<void>(cudaGetLastError());
  throw std::runtime_error(std::string("device_nonzero_indices: cannot ") + action + ": " + cudaGetErrorString(status));
}

}  // namespace

std::size_t compact_nonzero(
    const unsigned char* mask, std::size_t step, int rows, int cols, std::pmr::memory_resource& memory, int* out) {
  // Thrust reads the runtime's last error after a launch, so one an earlier, unrelated call left behind would fail it.
  static_cast<void>(cudaGetLastError());
  ScratchAllocator scratch{&memory};
  try {
    const auto first = thrust::make_counting_iterator(0);
    // copy_if is stable, so the indices stay in row-major order.
    const int* const end =
        thrust::copy_if(thrust::cuda::par(scratch), first, first + rows * cols, out, NonZero{mask, step, cols});
    return static_cast<std::size_t>(end - out);
  } catch (const thrust::system_error& error) {
    static_cast<void>(cudaGetLastError());
    throw std::runtime_error(std::string("device_nonzero_indices: cannot compact the mask: ") + error.what());
  }
}

std::vector<std::size_t> nonzero_indices_on_device(
    const unsigned char* mask, std::size_t step, int rows, int cols, std::pmr::memory_resource& memory, int device) {
  const int count = runtime_device_count();
  if (device < 0 || device >= count) {
    throw std::out_of_range("device_nonzero_indices: no CUDA device " + std::to_string(device) + ", the machine has " +
                            std::to_string(count));
  }
  const CurrentDevice current(device);
  if (!current.ok()) check(cudaGetLastError(), "use the device");

  const auto width = static_cast<std::size_t>(cols);
  const auto height = static_cast<std::size_t>(rows);
  const std::size_t pitch = (width + kRowAlignment - 1) / kRowAlignment * kRowAlignment;
  const DeviceBlock uploaded(memory, pitch * height);
  const DeviceBlock found(memory, width * height * sizeof(int));
  check(cudaMemcpy2D(uploaded.as<void>(), pitch, mask, step, width, height, cudaMemcpyHostToDevice), "upload the mask");

  const std::size_t marked = compact_nonzero(uploaded.as<unsigned char>(), pitch, rows, cols, memory, found.as<int>());
  std::vector<int> indices(marked);
  if (marked > 0) {
    check(cudaMemcpy(indices.data(), found.as<void>(), marked * sizeof(int), cudaMemcpyDeviceToHost),
          "download the indices");
  }
  return {indices.begin(), indices.end()};
}

}  // namespace detail
}  // namespace lsfm
