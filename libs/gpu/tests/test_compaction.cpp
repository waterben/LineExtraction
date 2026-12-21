/// @file test_compaction.cpp
/// @brief Tests of the ordered list of a mask's nonzero pixels on a CUDA device, with and without CUDA

#include <gpu/backend.hpp>
#include <gpu/compaction.hpp>
#include <gpu/device_memory_pool.hpp>
#include <gpu/environment.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <limits>
#include <memory_resource>
#include <new>
#include <stdexcept>
#include <vector>

namespace {

// The arguments are checked before anything is allocated or a device is asked for: null_memory_resource would
// throw std::bad_alloc for any request.

TEST(DeviceCompaction, RefusesAMaskThatIsNotATwoDimensional8BitImage) {
  std::pmr::memory_resource& none = *std::pmr::null_memory_resource();
  for (const int type : {CV_8UC3, CV_8SC1, CV_16UC1, CV_32FC1}) {
    const cv::Mat mask(4, 4, type, cv::Scalar(1));
    EXPECT_THROW((void)lsfm::device_nonzero_indices(mask, none), std::invalid_argument) << "type " << type;
  }
  EXPECT_THROW((void)lsfm::device_nonzero_indices(cv::Mat(0, 0, CV_32FC1), none), std::invalid_argument);

  const std::array<int, 3> sizes{2, 3, 4};
  const cv::Mat cube(3, sizes.data(), CV_8UC1, cv::Scalar(1));
  EXPECT_THROW((void)lsfm::device_nonzero_indices(cube, none), std::invalid_argument);
}

TEST(DeviceCompaction, RefusesMorePixelsThanAnIntCounts) {
  // A header over one byte: the size is refused before a pixel is read.
  unsigned char pixel = 0;
  const cv::Mat mask(1 << 15, 1 << 16, CV_8UC1, &pixel);
  ASSERT_EQ(mask.total(), static_cast<std::size_t>(std::numeric_limits<int>::max()) + 1);
  EXPECT_THROW((void)lsfm::device_nonzero_indices(mask, *std::pmr::null_memory_resource()), std::invalid_argument);
}

#if defined(LSFM_WITH_CUDA)

/// The indices of the nonzero pixels as a loop over the rows finds them, which is what the device has to give.
std::vector<std::size_t> host_nonzero_indices(const cv::Mat& mask) {
  std::vector<std::size_t> indices;
  for (int row = 0; row < mask.rows; ++row) {
    for (int col = 0; col < mask.cols; ++col) {
      if (mask.at<unsigned char>(row, col) == 0) continue;
      indices.push_back(static_cast<std::size_t>(row) * static_cast<std::size_t>(mask.cols) +
                        static_cast<std::size_t>(col));
    }
  }
  return indices;
}

/// A mask of which about `share` of the pixels are set, to any value but zero; the same one for the same arguments.
cv::Mat random_mask(int rows, int cols, double share, int seed = 1) {
  cv::RNG random(static_cast<std::uint64_t>(seed));
  cv::Mat mask(rows, cols, CV_8UC1, cv::Scalar(0));
  for (int row = 0; row < rows; ++row) {
    for (int col = 0; col < cols; ++col) {
      if (random.uniform(0.0, 1.0) < share) {
        mask.at<unsigned char>(row, col) = static_cast<unsigned char>(random.uniform(1, 256));
      }
    }
  }
  return mask;
}

/// Device memory that counts what was asked of it, and refuses once `limit` requests were served.
class DeviceProbe final : public std::pmr::memory_resource {
 public:
  explicit DeviceProbe(std::pmr::memory_resource* device) : device_(device) {}
  DeviceProbe(const DeviceProbe&) = delete;
  DeviceProbe& operator=(const DeviceProbe&) = delete;

  int allocations = 0;
  int live = 0;
  int limit = std::numeric_limits<int>::max();

 private:
  void* do_allocate(std::size_t bytes, std::size_t alignment) override {
    if (allocations >= limit) throw std::bad_alloc();
    void* ptr = device_->allocate(bytes, alignment);
    ++allocations;
    ++live;
    return ptr;
  }

  void do_deallocate(void* ptr, std::size_t bytes, std::size_t alignment) override {
    --live;
    device_->deallocate(ptr, bytes, alignment);
  }

  [[nodiscard]] bool do_is_equal(const std::pmr::memory_resource& other) const noexcept override {
    return this == &other;
  }

  std::pmr::memory_resource* device_;
};

TEST(DeviceCompaction, AnEmptyMaskNeedsNoDevice) {
  std::pmr::memory_resource& none = *std::pmr::null_memory_resource();
  EXPECT_TRUE(lsfm::device_nonzero_indices(cv::Mat(), none).empty());
  EXPECT_TRUE(lsfm::device_nonzero_indices(cv::Mat(0, 5, CV_8UC1), none, lsfm::cuda_device_count()).empty());
}

TEST(DeviceCompaction, RefusesAnIndexThatNamesNoDevice) {
  std::pmr::memory_resource& none = *std::pmr::null_memory_resource();
  const cv::Mat mask(2, 2, CV_8UC1, cv::Scalar(1));
  EXPECT_THROW((void)lsfm::device_nonzero_indices(mask, none, lsfm::cuda_device_count()), std::out_of_range);
  EXPECT_THROW((void)lsfm::device_nonzero_indices(mask, none, -1), std::out_of_range);
}

/// The cases that need a device: they skip without one, and fail where the job says there must be one.
class DeviceCompactionOnDevice : public ::testing::Test {
 protected:
  void SetUp() override {
    if (lsfm::cuda_device_count() > 0) return;
    if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
      FAIL() << "no CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    }
    GTEST_SKIP() << "no CUDA device";
  }

  /// Compare the device's list for a mask with the host's.
  static void expect_as_on_the_host(const cv::Mat& mask) {
    lsfm::DeviceMemoryPool pool(lsfm::cuda_memory(0));
    EXPECT_EQ(lsfm::device_nonzero_indices(mask, pool), host_nonzero_indices(mask));
  }
};

TEST_F(DeviceCompactionOnDevice, ListsNothingForAMaskWithNothingSet) {
  lsfm::DeviceMemoryPool pool(lsfm::cuda_memory(0));
  EXPECT_TRUE(lsfm::device_nonzero_indices(cv::Mat(48, 64, CV_8UC1, cv::Scalar(0)), pool).empty());
}

TEST_F(DeviceCompactionOnDevice, ListsEveryPixelOfAFullMask) {
  expect_as_on_the_host(cv::Mat(48, 64, CV_8UC1, cv::Scalar(255)));
  // Large enough that the device splits it among many tiles, each of which has to keep its place.
  expect_as_on_the_host(cv::Mat(1080, 1920, CV_8UC1, cv::Scalar(1)));
}

TEST_F(DeviceCompactionOnDevice, ListsASparseRandomMaskInRowMajorOrder) {
  const cv::Mat mask = random_mask(1080, 1920, 0.03);
  ASSERT_FALSE(host_nonzero_indices(mask).empty());
  expect_as_on_the_host(mask);
}

TEST_F(DeviceCompactionOnDevice, ListsAMaskOfOneRowOrOneColumnOrOnePixel) {
  expect_as_on_the_host(random_mask(1, 4099, 0.1));
  expect_as_on_the_host(random_mask(4099, 1, 0.1));
  expect_as_on_the_host(cv::Mat(1, 1, CV_8UC1, cv::Scalar(1)));
}

TEST_F(DeviceCompactionOnDevice, DoesNotListThePaddingOfTheRows) {
  constexpr int rows = 37;
  constexpr int cols = 101;
  constexpr std::size_t step = 128;
  // The padding is set, so a row read with the wrong pitch or width shows.
  std::vector<unsigned char> buffer(static_cast<std::size_t>(rows) * step, 255);
  cv::Mat mask(rows, cols, CV_8UC1, buffer.data(), step);
  random_mask(rows, cols, 0.1).copyTo(mask);
  ASSERT_EQ(mask.data, buffer.data());
  ASSERT_FALSE(mask.isContinuous());
  expect_as_on_the_host(mask);
}

TEST_F(DeviceCompactionOnDevice, ListsARegionOfALargerMask) {
  const cv::Mat parent(90, 160, CV_8UC1, cv::Scalar(255));
  cv::Mat region = parent(cv::Rect(7, 5, 101, 57));
  random_mask(region.rows, region.cols, 0.1).copyTo(region);
  ASSERT_FALSE(region.isContinuous());
  expect_as_on_the_host(region);
}

TEST_F(DeviceCompactionOnDevice, ASecondCallOfTheSameSizeAllocatesNothing) {
  DeviceProbe device(lsfm::cuda_memory(0));
  lsfm::DeviceMemoryPool pool(&device);
  const cv::Mat first = random_mask(1080, 1920, 0.03);
  EXPECT_EQ(lsfm::device_nonzero_indices(first, pool), host_nonzero_indices(first));
  const int settled = device.allocations;
  EXPECT_GT(settled, 0);

  // Another content of the same size, with more pixels set and so more indices to give back.
  for (int seed = 2; seed <= 4; ++seed) {
    const cv::Mat next = random_mask(1080, 1920, 0.02 * seed, seed);
    EXPECT_EQ(lsfm::device_nonzero_indices(next, pool), host_nonzero_indices(next));
  }
  EXPECT_EQ(device.allocations, settled);
}

TEST_F(DeviceCompactionOnDevice, FreesWhatItTookWhenTheMemoryRunsOut) {
  const cv::Mat mask = random_mask(480, 640, 0.05);
  DeviceProbe device(lsfm::cuda_memory(0));
  // The mask, the list and the kernel's scratch memory: each in turn is the request that fails.
  for (int served = 0; served < 3; ++served) {
    device.allocations = 0;
    device.limit = served;
    EXPECT_THROW((void)lsfm::device_nonzero_indices(mask, device), std::bad_alloc) << served << " requests served";
    EXPECT_EQ(device.live, 0) << served << " requests served";
  }

  device.limit = std::numeric_limits<int>::max();
  EXPECT_EQ(lsfm::device_nonzero_indices(mask, device), host_nonzero_indices(mask));
  EXPECT_EQ(device.live, 0);
}

#else

TEST(DeviceCompaction, ABuildWithoutCudaThrows) {
  std::pmr::memory_resource& none = *std::pmr::null_memory_resource();
  EXPECT_THROW((void)lsfm::device_nonzero_indices(cv::Mat(2, 2, CV_8UC1, cv::Scalar(1)), none), std::runtime_error);
  EXPECT_THROW((void)lsfm::device_nonzero_indices(cv::Mat(), none), std::runtime_error);
}

#endif

}  // namespace
