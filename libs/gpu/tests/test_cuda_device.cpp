/// @file test_cuda_device.cpp
/// @brief Tests of the CUDA device probe, with and without CUDA in the build

#include <gpu/backend.hpp>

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

TEST(CudaDevice, ADeviceHasANameAndACapability) {
  if (lsfm::cuda_device_count() < 1) GTEST_SKIP() << "no CUDA device";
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
