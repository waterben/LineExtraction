/// @file test_device_memory_pool.cpp
/// @brief Tests of the pool over a counting host resource, and of the CUDA device's memory, with and without CUDA

#include <gpu/backend.hpp>
#include <gpu/device_memory_pool.hpp>
#include <gpu/environment.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <map>
#include <memory_resource>
#include <new>
#include <stdexcept>
#include <vector>

namespace {

/// Host memory that records what was asked of it and can be told to refuse.
class CountingResource final : public std::pmr::memory_resource {
 public:
  int allocations = 0;
  std::vector<std::size_t> freed{};  ///< sizes returned, in order
  std::map<void*, std::size_t> live{};
  bool refuse = false;

 private:
  void* do_allocate(std::size_t bytes, std::size_t alignment) override {
    if (refuse) throw std::bad_alloc();
    void* ptr = std::pmr::new_delete_resource()->allocate(bytes, alignment);
    ++allocations;
    live.emplace(ptr, bytes);
    return ptr;
  }

  void do_deallocate(void* ptr, std::size_t bytes, std::size_t alignment) override {
    const auto block = live.find(ptr);
    ASSERT_NE(block, live.end()) << "a block was returned that is not out";
    EXPECT_EQ(block->second, bytes);
    live.erase(block);
    freed.push_back(bytes);
    std::pmr::new_delete_resource()->deallocate(ptr, bytes, alignment);
  }

  [[nodiscard]] bool do_is_equal(const std::pmr::memory_resource& other) const noexcept override {
    return this == &other;
  }
};

TEST(DeviceMemoryPool, RefusesANullUpstream) { EXPECT_THROW(lsfm::DeviceMemoryPool(nullptr), std::invalid_argument); }

TEST(DeviceMemoryPool, SameSizeRequestsAllocateOnce) {
  CountingResource upstream;
  lsfm::DeviceMemoryPool pool(&upstream);
  void* first = pool.allocate(100);
  pool.deallocate(first, 100);
  for (int frame = 0; frame < 3; ++frame) {
    void* again = pool.allocate(100);
    EXPECT_EQ(again, first);
    pool.deallocate(again, 100);
  }
  EXPECT_EQ(upstream.allocations, 1);
  EXPECT_EQ(pool.block_count(), 1U);
  EXPECT_EQ(pool.bytes_held(), 100U);
}

TEST(DeviceMemoryPool, TakesTheSmallestFreeBlockThatFits) {
  CountingResource upstream;
  lsfm::DeviceMemoryPool pool(&upstream);
  void* large = pool.allocate(400);
  void* small = pool.allocate(100);
  void* medium = pool.allocate(200);
  pool.deallocate(large, 400);
  pool.deallocate(small, 100);
  pool.deallocate(medium, 200);

  EXPECT_EQ(pool.allocate(150), medium);
  EXPECT_EQ(pool.allocate(150), large);
  EXPECT_EQ(pool.allocate(50), small);
  EXPECT_EQ(upstream.allocations, 3);
}

TEST(DeviceMemoryPool, FreesTheLargestFreeBlockBeforeAllocatingWhenNoneFits) {
  CountingResource upstream;
  lsfm::DeviceMemoryPool pool(&upstream);
  void* small = pool.allocate(100);
  void* large = pool.allocate(200);
  pool.deallocate(small, 100);
  pool.deallocate(large, 200);

  void* larger = pool.allocate(300);
  EXPECT_EQ(upstream.freed, std::vector<std::size_t>{200});
  EXPECT_EQ(upstream.allocations, 3);
  EXPECT_EQ(pool.block_count(), 2U);
  EXPECT_EQ(pool.bytes_held(), 400U);
  pool.deallocate(larger, 300);
}

TEST(DeviceMemoryPool, DoesNotGrowWhenTheSizeGrowsFromFrameToFrame) {
  CountingResource upstream;
  lsfm::DeviceMemoryPool pool(&upstream);
  for (std::size_t bytes = 64; bytes <= 640; bytes += 64) {
    void* first = pool.allocate(bytes);
    void* second = pool.allocate(bytes);
    pool.deallocate(first, bytes);
    pool.deallocate(second, bytes);
    EXPECT_EQ(pool.block_count(), 2U);
  }
  EXPECT_EQ(upstream.live.size(), 2U);
}

TEST(DeviceMemoryPool, StopsAllocatingWhenMixedSizesRepeat) {
  CountingResource upstream;
  lsfm::DeviceMemoryPool pool(&upstream);
  const auto frame = [&pool] {
    pool.deallocate(pool.allocate(100), 100);
    void* small = pool.allocate(10);
    void* medium = pool.allocate(50);
    pool.deallocate(small, 10);
    void* large = pool.allocate(100);
    pool.deallocate(medium, 50);
    pool.deallocate(large, 100);
  };
  frame();
  frame();
  const int settled = upstream.allocations;
  for (int repeat = 0; repeat < 5; ++repeat) frame();
  EXPECT_EQ(upstream.allocations, settled);
  EXPECT_EQ(pool.block_count(), 2U);
}

TEST(DeviceMemoryPool, DoesNotHandABlockToARequestAlignedMoreStrictly) {
  CountingResource upstream;
  lsfm::DeviceMemoryPool pool(&upstream);
  void* weak = pool.allocate(128, 8);
  pool.deallocate(weak, 128, 8);

  void* strict = pool.allocate(128, 64);
  EXPECT_EQ(upstream.allocations, 2);
  EXPECT_EQ(upstream.freed, std::vector<std::size_t>{128});
  pool.deallocate(strict, 128, 64);
  EXPECT_EQ(pool.allocate(128, 8), strict);
}

TEST(DeviceMemoryPool, LeavesAPointerItDoesNotHoldAlone) {
  CountingResource upstream;
  lsfm::DeviceMemoryPool pool(&upstream);
  void* held = pool.allocate(32);
  int foreign = 0;
  pool.deallocate(&foreign, sizeof(foreign));
  EXPECT_TRUE(upstream.freed.empty());
  EXPECT_NE(pool.allocate(32), held) << "the block in use was not marked free";
}

TEST(DeviceMemoryPool, ReleaseReturnsEveryFreeBlockAndKeepsTheOnesInUse) {
  CountingResource upstream;
  lsfm::DeviceMemoryPool pool(&upstream);
  void* first = pool.allocate(10);
  void* used = pool.allocate(20);
  void* last = pool.allocate(30);
  pool.deallocate(first, 10);
  pool.deallocate(last, 30);

  pool.release();
  EXPECT_EQ(pool.block_count(), 1U);
  EXPECT_EQ(pool.bytes_held(), 20U);
  ASSERT_EQ(upstream.live.size(), 1U);
  EXPECT_EQ(upstream.live.begin()->first, used);
  pool.deallocate(used, 20);
}

TEST(DeviceMemoryPool, TheDestructorReturnsEveryBlock) {
  CountingResource upstream;
  {
    lsfm::DeviceMemoryPool pool(&upstream);
    void* first = pool.allocate(10);
    void* used = pool.allocate(20);
    pool.deallocate(first, 10);
    EXPECT_NE(used, nullptr);
  }
  EXPECT_TRUE(upstream.live.empty());
  EXPECT_EQ(upstream.freed.size(), 2U);
}

TEST(DeviceMemoryPool, StaysUsableWhenTheUpstreamThrows) {
  CountingResource upstream;
  lsfm::DeviceMemoryPool pool(&upstream);
  void* kept = pool.allocate(64);
  void* spare = pool.allocate(32);
  pool.deallocate(spare, 32);

  upstream.refuse = true;
  EXPECT_THROW((void)pool.allocate(128), std::bad_alloc);
  EXPECT_EQ(pool.block_count(), upstream.live.size());
  EXPECT_EQ(pool.bytes_held(), 64U);

  upstream.refuse = false;
  void* next = pool.allocate(128);
  EXPECT_NE(next, kept);
  EXPECT_EQ(pool.block_count(), 2U);
  pool.deallocate(next, 128);
  pool.deallocate(kept, 64);
  pool.release();
  EXPECT_TRUE(upstream.live.empty());
}

#if defined(LSFM_WITH_CUDA)

/// The cases that need a device: they skip without one, and fail where the job says there must be one.
class CudaMemoryOnDevice : public ::testing::Test {
 protected:
  void SetUp() override {
    if (lsfm::cuda_device_count() > 0) return;
    if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
      FAIL() << "no CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    }
    GTEST_SKIP() << "no CUDA device";
  }
};

TEST(CudaMemory, RefusesAnIndexThatNamesNoDevice) {
  EXPECT_THROW((void)lsfm::cuda_memory(lsfm::cuda_device_count()), std::out_of_range);
  EXPECT_THROW((void)lsfm::cuda_memory(-1), std::out_of_range);
}

TEST_F(CudaMemoryOnDevice, AllocatesReusesAndFrees) {
  std::pmr::memory_resource* device = lsfm::cuda_memory(0);
  ASSERT_NE(device, nullptr);
  EXPECT_EQ(lsfm::cuda_memory(), device);

  lsfm::DeviceMemoryPool pool(device);
  void* block = pool.allocate(4096);
  ASSERT_NE(block, nullptr);
  pool.deallocate(block, 4096);
  EXPECT_EQ(pool.allocate(4096), block);
  pool.deallocate(block, 4096);
  EXPECT_EQ(pool.block_count(), 1U);
  pool.release();
  EXPECT_EQ(pool.block_count(), 0U);
}

TEST_F(CudaMemoryOnDevice, ThrowsBadAllocForMoreThanItHas) {
  // More than any machine has: a Windows driver may serve what exceeds the device from the host's memory.
  constexpr std::size_t too_much = std::size_t{1} << 50U;
  EXPECT_THROW((void)lsfm::cuda_memory(0)->allocate(too_much), std::bad_alloc);
}

#else

TEST(CudaMemory, ABuildWithoutCudaHasNone) {
  EXPECT_EQ(lsfm::cuda_memory(), nullptr);
  EXPECT_EQ(lsfm::cuda_memory(1), nullptr);
}

#endif

}  // namespace
