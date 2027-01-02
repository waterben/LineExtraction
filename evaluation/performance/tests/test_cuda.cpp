/// @file test_cuda.cpp
/// @brief Holds the CUDA calls of the GPU benchmarks to their CPU counterparts

#include <opencv2/core.hpp>
#include <opencv2/core/cuda.hpp>
#include <opencv2/cudaarithm.hpp>
#include <opencv2/cudafilters.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <cstdlib>
#include <utility>

namespace {

/// @brief True when the job requires a device: a missing one then fails the test instead of skipping it
bool device_required() {
  const char* value = std::getenv("LSFM_REQUIRE_CUDA_DEVICE");  // NOLINT(concurrency-mt-unsafe)
  return value != nullptr && *value != '\0';
}

/// @brief Skips its tests on a machine without a CUDA device, or fails them where the job requires one
class CudaTest : public ::testing::Test {
 protected:
  void SetUp() override {
    if (cv::cuda::getCudaEnabledDeviceCount() < 1) {
      if (device_required()) FAIL() << "no CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
      GTEST_SKIP() << "no CUDA device";
    }
  }

  /// @brief A reproducible random image
  static cv::Mat randomImage(int type) {
    cv::Mat image(240, 320, type);
    cv::RNG rng(42);
    rng.fill(image, cv::RNG::UNIFORM, 0, 255);
    return image;
  }
};

TEST_F(CudaTest, DeviceRunsTheBuiltArchitectures) { EXPECT_TRUE(cv::cuda::DeviceInfo().isCompatible()); }

TEST_F(CudaTest, GaussianFilterMatchesCpu) {
  for (const int type : {CV_8UC1, CV_8UC3}) {
    const cv::Mat src = randomImage(type);
    for (const int size : {3, 7, 15, 31}) {
      cv::Mat expected;
      cv::GaussianBlur(src, expected, cv::Size(size, size), 0);

      cv::cuda::GpuMat result;
      cv::cuda::createGaussianFilter(type, type, cv::Size(size, size), 0)->apply(cv::cuda::GpuMat(src), result);

      // 8-bit results may round differently
      EXPECT_LE(cv::norm(expected, cv::Mat(result), cv::NORM_INF), 2.0) << "type " << type << ", size " << size;
    }
  }
}

TEST_F(CudaTest, DftMatchesCpu) {
  const cv::Mat src = randomImage(CV_32FC2);
  cv::Mat expected;
  cv::dft(src, expected, cv::DFT_COMPLEX_OUTPUT);

  cv::cuda::GpuMat result;
  cv::cuda::dft(cv::cuda::GpuMat(src), result, src.size());

  EXPECT_LE(cv::norm(expected, cv::Mat(result), cv::NORM_L2 | cv::NORM_RELATIVE), 1e-5);
}

TEST_F(CudaTest, ReusedDftMatchesCpu) {
  const cv::Mat src = randomImage(CV_32FC2);
  cv::Mat expected;
  cv::dft(src, expected, cv::DFT_COMPLEX_OUTPUT);

  // One plan, made once and kept, as the benchmark's CUDA FFT tasks keep it
  const cv::Ptr<cv::cuda::DFT> dft = cv::cuda::createDFT(src.size(), cv::DFT_COMPLEX_INPUT);
  const cv::cuda::GpuMat input(src);
  for (int run = 0; run < 2; ++run) {
    cv::cuda::GpuMat result;
    dft->compute(input, result);
    EXPECT_LE(cv::norm(expected, cv::Mat(result), cv::NORM_L2 | cv::NORM_RELATIVE), 1e-4) << "run " << run;
  }
}

TEST_F(CudaTest, SobelMatchesCpu) {
  const cv::Mat src = randomImage(CV_8UC1);
  const cv::cuda::GpuMat input(src);
  for (const auto& [xorder, yorder] : {std::pair{1, 0}, std::pair{0, 1}}) {
    cv::Mat expected;
    cv::Sobel(src, expected, CV_32F, xorder, yorder, 3);

    cv::cuda::GpuMat result;
    cv::cuda::createSobelFilter(CV_8UC1, CV_32FC1, xorder, yorder, 3)->apply(input, result);

    EXPECT_LE(cv::norm(expected, cv::Mat(result), cv::NORM_INF), 1e-3) << "order " << xorder << yorder;
  }
}

}  // namespace
