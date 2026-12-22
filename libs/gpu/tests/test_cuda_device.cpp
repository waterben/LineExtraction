/// @file test_cuda_device.cpp
/// @brief Tests of the CUDA device probe, with and without CUDA in the build

#include <gpu/backend.hpp>
#include <gpu/environment.hpp>

#include <gtest/gtest.h>

namespace {

TEST(CudaDevice, NoDeviceIsNamedPastTheCount) {
  const int count = lsfm::cuda_device_count();
  EXPECT_GE(count, 0);
  EXPECT_FALSE(lsfm::cuda_device(count).has_value());
  EXPECT_FALSE(lsfm::cuda_device(-1).has_value());
}

TEST(CudaDevice, AvailabilityFollowsTheDevice) {
  const int count = lsfm::cuda_device_count();
  EXPECT_FALSE(lsfm::cuda_available(count));
  EXPECT_FALSE(lsfm::cuda_available(-1));
  if (count == 0) {
    EXPECT_FALSE(lsfm::cuda_available());
  }
}

#if defined(LSFM_WITH_CUDA)

/// @brief True when the job requires a device: a missing one then fails the test instead of skipping it
bool device_required() { return !lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty(); }

TEST(CudaDevice, ADeviceHasANameAndACapability) {
  if (lsfm::cuda_device_count() < 1) {
    if (device_required()) FAIL() << "no CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    GTEST_SKIP() << "no CUDA device";
  }
  const auto device = lsfm::cuda_device(0);
  ASSERT_TRUE(device.has_value());
  EXPECT_FALSE(device->name.empty());
  EXPECT_GE(device->major, 1);
  EXPECT_GT(device->total_memory, 0U);
}

#else

TEST(CudaDevice, ABuildWithoutCudaHasNoDevice) {
  EXPECT_EQ(lsfm::cuda_device_count(), 0);
  EXPECT_FALSE(lsfm::cuda_device(0).has_value());
  EXPECT_FALSE(lsfm::cuda_available());
}

#endif

}  // namespace
