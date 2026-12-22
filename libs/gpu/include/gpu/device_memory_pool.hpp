//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_memory_pool.hpp
/// @brief A memory resource that reuses the blocks of another one, for device memory asked for frame after frame,
/// and the resource of a CUDA device's memory.
///
/// The header names no CUDA type.

#pragma once

#include <cstddef>
#include <memory_resource>
#include <vector>

/// @namespace std::pmr
/// @brief The standard library's memory resources, the interface device memory is passed around by.

namespace lsfm {

/// @brief Keeps the blocks freed to it and hands them out again, so that a stage that asks for the same sizes
/// on every frame stops allocating from the upstream resource once the blocks have grown to its needs.
///
/// That is after the first frame where one size is used at a time, and can take a few more where sizes are mixed.
/// It takes requests of one alignment: where a stage mixes them, a large block of a weak alignment and a small one of
/// a strict alignment can displace each other for good.
///
/// A request takes the smallest free block that holds it. Where none does, the pool first returns its largest
/// free block upstream and then allocates a new one, so it never holds more blocks than were in use at the same
/// time, however the sizes change. A block keeps the size and alignment it was allocated with.
///
/// The pool never reads or writes the memory it manages, so the upstream may be the memory of a device.
///
/// @note The pool is not thread-safe: use one pool per thread. A block may be handed out again while device
/// work queued before its deallocation is still pending, which is safe when all users of the pool run on one
/// stream, such as the default stream, and not otherwise.
class DeviceMemoryPool final : public std::pmr::memory_resource {
 public:
  /// @brief Create an empty pool over a resource.
  /// @param upstream Where the blocks come from; not owned, and it must outlive the pool. Its deallocation
  /// must not throw.
  /// @throws std::invalid_argument When `upstream` is null.
  explicit DeviceMemoryPool(std::pmr::memory_resource* upstream);

  /// @brief Return every block upstream.
  ///
  /// Deallocating every block first is the caller's precondition. A block still in use is returned too, as the
  /// standard's pool resources do, and whatever still points to it dangles.
  ~DeviceMemoryPool() override;

  /// @brief A pool owns its blocks, so it is not copyable.
  DeviceMemoryPool(const DeviceMemoryPool&) = delete;

  /// @brief A pool is not assignable, for the reason it is not copyable.
  /// @return The pool assigned to; the function is deleted.
  DeviceMemoryPool& operator=(const DeviceMemoryPool&) = delete;

  /// @brief What was allocated from a pool is freed to that pool, so it is not movable.
  DeviceMemoryPool(DeviceMemoryPool&&) = delete;

  /// @brief A pool is not move-assignable, for the reason it is not movable.
  /// @return The pool assigned to; the function is deleted.
  DeviceMemoryPool& operator=(DeviceMemoryPool&&) = delete;

  /// @brief Return every free block upstream; blocks in use stay with the pool.
  void release();

  /// @brief The number of blocks the pool holds, free or in use.
  /// @return The count.
  [[nodiscard]] std::size_t block_count() const noexcept;

  /// @brief The size of all blocks the pool holds, free or in use.
  /// @return The sum of their sizes in bytes.
  [[nodiscard]] std::size_t bytes_held() const noexcept;

 private:
  /// @brief A piece of upstream memory the pool holds.
  struct Block {
    void* ptr = nullptr;        ///< @brief What the upstream returned
    std::size_t bytes = 0;      ///< @brief The size it was allocated with
    std::size_t alignment = 0;  ///< @brief The alignment it was allocated with
    bool in_use = false;        ///< @brief True while it is handed out
  };

  void* do_allocate(std::size_t bytes, std::size_t alignment) override;
  void do_deallocate(void* ptr, std::size_t bytes, std::size_t alignment) override;
  [[nodiscard]] bool do_is_equal(const std::pmr::memory_resource& other) const noexcept override;

  void return_upstream(std::vector<Block>::iterator block);

  std::pmr::memory_resource* upstream_;
  std::vector<Block> blocks_{};
};

/// @brief The memory of a CUDA device as a resource, which lives as long as the process.
///
/// It allocates with `cudaMalloc` and frees with `cudaFree` on that device, whatever the calling thread's
/// current device, which it leaves as it was. An allocation the device cannot serve throws `std::bad_alloc`,
/// and so does one with a stricter alignment than the memory it got has; a failed deallocation is ignored.
/// Free what came from it, and destroy a pool over it, before `main` returns: the CUDA runtime does not promise
/// to work afterwards.
/// @param device The device's index.
/// @return The resource, the same one for every call with this index, never null.
/// @throws std::out_of_range When the index names no device; on a machine without a device, and in a build without
/// CUDA, that is every index.
[[nodiscard]] std::pmr::memory_resource* cuda_memory(int device = 0);

}  // namespace lsfm
