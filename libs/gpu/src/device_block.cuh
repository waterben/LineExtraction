//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_block.cuh
/// @brief What the `.cu` files share to take device memory from a resource.

#pragma once

#include <cstddef>
#include <memory_resource>

namespace lsfm {
namespace detail {

/// @brief What every request to the resource asks for: the alignment cudaMalloc gives, and more than any kernel here
/// needs.
constexpr std::size_t kAlignment = 256;

/// @brief The rows of an uploaded image start at multiples of this many bytes.
constexpr std::size_t kRowAlignment = 64;

/// @brief The distance between two rows of an uploaded image.
/// @param width The bytes of a row.
/// @return `width`, rounded up to a multiple of `kRowAlignment`.
constexpr std::size_t aligned_pitch(std::size_t width) {
  return (width + kRowAlignment - 1) / kRowAlignment * kRowAlignment;
}

/// @brief Device memory from a resource, given back on leaving.
class DeviceBlock {
 public:
  /// @brief Take memory.
  /// @param memory The resource; it must outlive the block.
  /// @param bytes How much.
  /// @throws std::bad_alloc When the resource cannot serve the request.
  DeviceBlock(std::pmr::memory_resource& memory, std::size_t bytes)
      : memory_(memory), bytes_(bytes), ptr_(memory.allocate(bytes, kAlignment)) {}

  ~DeviceBlock() { memory_.deallocate(ptr_, bytes_, kAlignment); }

  DeviceBlock(const DeviceBlock&) = delete;
  DeviceBlock& operator=(const DeviceBlock&) = delete;

  /// @brief The memory as elements of a type.
  /// @tparam T The element type.
  /// @return The first element.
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

}  // namespace detail
}  // namespace lsfm
