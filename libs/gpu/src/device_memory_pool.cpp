//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "gpu/device_memory_pool.hpp"

#include <algorithm>
#include <cstddef>
#include <numeric>
#include <stdexcept>
#include <string>

namespace lsfm {

DeviceMemoryPool::DeviceMemoryPool(std::pmr::memory_resource* upstream) : upstream_(upstream) {
  if (upstream_ == nullptr) throw std::invalid_argument("DeviceMemoryPool: the upstream resource is null");
}

DeviceMemoryPool::~DeviceMemoryPool() {
  for (const Block& block : blocks_) upstream_->deallocate(block.ptr, block.bytes, block.alignment);
}

void DeviceMemoryPool::release() {
  // From the back, so that erasing a block leaves the ones still to be visited in place.
  for (std::size_t index = blocks_.size(); index > 0; --index) {
    const auto block = blocks_.begin() + static_cast<std::ptrdiff_t>(index - 1);
    if (!block->in_use) return_upstream(block);
  }
}

std::size_t DeviceMemoryPool::block_count() const noexcept { return blocks_.size(); }

std::size_t DeviceMemoryPool::bytes_held() const noexcept {
  return std::accumulate(blocks_.begin(), blocks_.end(), std::size_t{0},
                         [](std::size_t sum, const Block& block) { return sum + block.bytes; });
}

void* DeviceMemoryPool::do_allocate(std::size_t bytes, std::size_t alignment) {
  auto best = blocks_.end();
  for (auto block = blocks_.begin(); block != blocks_.end(); ++block) {
    if (block->in_use || block->bytes < bytes || block->alignment < alignment) continue;
    if (best == blocks_.end() || block->bytes < best->bytes) best = block;
  }
  if (best != blocks_.end()) {
    best->in_use = true;
    return best->ptr;
  }

  // Reserved before anything changes, so that recording the new block cannot fail and leak it.
  blocks_.reserve(blocks_.size() + 1);
  auto largest = blocks_.end();
  for (auto block = blocks_.begin(); block != blocks_.end(); ++block) {
    if (!block->in_use && (largest == blocks_.end() || block->bytes > largest->bytes)) largest = block;
  }
  if (largest != blocks_.end()) return_upstream(largest);

  void* ptr = upstream_->allocate(bytes, alignment);
  blocks_.push_back(Block{ptr, bytes, alignment, true});
  return ptr;
}

void DeviceMemoryPool::do_deallocate(void* ptr, std::size_t /*bytes*/, std::size_t /*alignment*/) {
  const auto block = std::find_if(blocks_.begin(), blocks_.end(), [ptr](const Block& held) { return held.ptr == ptr; });
  // A pointer the pool does not hold is left alone: deallocation runs in destructors, where throwing would end
  // the process, and handing the pointer upstream could free memory the pool never had.
  if (block != blocks_.end()) block->in_use = false;
}

bool DeviceMemoryPool::do_is_equal(const std::pmr::memory_resource& other) const noexcept { return this == &other; }

void DeviceMemoryPool::return_upstream(std::vector<Block>::iterator block) {
  // Forgotten before it is returned, so the pool never keeps a block the upstream has.
  const Block returned = *block;
  blocks_.erase(block);
  upstream_->deallocate(returned.ptr, returned.bytes, returned.alignment);
}

#if !defined(LSFM_WITH_CUDA)

// A build with CUDA defines it in cuda_memory.cu, the only kind of file that includes the CUDA runtime.
// Without it there is no device, so every index is refused as on a machine that has none.
std::pmr::memory_resource* cuda_memory(int device) {
  throw std::out_of_range("cuda_memory: no CUDA device " + std::to_string(device) + ", this build has no CUDA");
}

#endif

}  // namespace lsfm
