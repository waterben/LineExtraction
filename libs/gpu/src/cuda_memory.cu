//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "gpu/device_memory_pool.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

namespace lsfm {
namespace {

/// @brief Makes a device the calling thread's current one and gives the caller's back on leaving.
class CurrentDevice {
 public:
  explicit CurrentDevice(int device) noexcept {
    switched_ = cudaGetDevice(&previous_) == cudaSuccess && previous_ != device;
    ok_ = cudaSetDevice(device) == cudaSuccess;
  }

  ~CurrentDevice() {
    if (switched_) cudaSetDevice(previous_);
  }

  CurrentDevice(const CurrentDevice&) = delete;
  CurrentDevice& operator=(const CurrentDevice&) = delete;

  /// @brief Whether the device could be made current.
  [[nodiscard]] bool ok() const noexcept { return ok_; }

 private:
  int previous_ = 0;
  bool switched_ = false;
  bool ok_ = false;
};

/// @brief The memory of one CUDA device.
class CudaMemoryResource final : public std::pmr::memory_resource {
 public:
  explicit CudaMemoryResource(int device) : device_(device) {}

 private:
  void* do_allocate(std::size_t bytes, std::size_t alignment) override {
    const CurrentDevice current(device_);
    void* ptr = nullptr;
    // cudaMalloc gives no pointer for no bytes, and a resource owes a distinct one.
    if (!current.ok() || cudaMalloc(&ptr, std::max<std::size_t>(bytes, 1)) != cudaSuccess) {
      // Cleared, so that a later check of the last error does not report this one.
      static_cast<void>(cudaGetLastError());
      throw std::bad_alloc();
    }
    // cudaMalloc takes no alignment, so a request it does not happen to meet is refused.
    if (reinterpret_cast<std::uintptr_t>(ptr) % alignment != 0) {
      cudaFree(ptr);
      throw std::bad_alloc();
    }
    return ptr;
  }

  void do_deallocate(void* ptr, std::size_t /*bytes*/, std::size_t /*alignment*/) override {
    const CurrentDevice current(device_);
    // An error is dropped, since deallocation runs in destructors. After main returns the runtime may be gone, and a
    // free is best effort.
    if (cudaFree(ptr) != cudaSuccess) static_cast<void>(cudaGetLastError());
  }

  [[nodiscard]] bool do_is_equal(const std::pmr::memory_resource& other) const noexcept override {
    return this == &other;
  }

  int device_;
};

int runtime_device_count() noexcept {
  int count = 0;
  if (cudaGetDeviceCount(&count) != cudaSuccess) {
    // No driver, or a driver the runtime cannot use: the same as no device.
    static_cast<void>(cudaGetLastError());
    return 0;
  }
  return count;
}

std::unique_ptr<std::vector<CudaMemoryResource>> make_resources(int count) {
  auto resources = std::make_unique<std::vector<CudaMemoryResource>>();
  resources->reserve(static_cast<std::size_t>(count));
  for (int device = 0; device < count; ++device) resources->emplace_back(device);
  return resources;
}

}  // namespace

std::pmr::memory_resource* cuda_memory(int device) {
  const int count = runtime_device_count();
  if (device < 0 || device >= count) {
    throw std::out_of_range("cuda_memory: no CUDA device " + std::to_string(device) + ", the machine has " +
                            std::to_string(count));
  }
  // Never destroyed, so that a pool that outlives main against the header's advice still calls a live object.
  static std::vector<CudaMemoryResource>* const resources = make_resources(count).release();
  return &resources->at(static_cast<std::size_t>(device));
}

}  // namespace lsfm
