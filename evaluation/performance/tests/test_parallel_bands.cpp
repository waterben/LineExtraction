/// @file test_parallel_bands.cpp
/// @brief Holds the multi-threaded CPU baselines of the GPU benchmark to the
/// single-threaded, whole-image OpenCV calls they stand beside

#include "evaluation/performance/support/parallel_bands.hpp"
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

namespace {

using lsfm::perf::SingleThreadScope;

/// @brief A reproducible random image of a drone frame's size
cv::Mat randomFrame(cv::Size size, int type) {
  cv::Mat image(size, type);
  cv::RNG rng(7);
  rng.fill(image, cv::RNG::UNIFORM, 0, 255);
  return image;
}

const cv::Size k4k(3840, 2160);
const cv::Size k1080p(1920, 1080);

TEST(ParallelBands, BlurEqualsWholeImage) {
  const cv::Mat src = randomFrame(k4k, CV_8UC1);
  cv::Mat expected;
  {
    const SingleThreadScope single;
    cv::GaussianBlur(src, expected, cv::Size(15, 15), 0);
  }
  lsfm::perf::BandBuffers buffers;
  for (int run = 0; run < 2; ++run) {  // the second run reuses the buffers
    cv::Mat banded;
    lsfm::perf::bandedGaussianBlur(src, banded, cv::Size(15, 15), 0, buffers);
    EXPECT_EQ(cv::norm(expected, banded, cv::NORM_INF), 0.0) << "run " << run;
  }
}

TEST(ParallelBands, SobelEqualsWholeImage) {
  const cv::Mat src = randomFrame(k4k, CV_8UC1);
  cv::Mat expected_dx;
  cv::Mat expected_dy;
  {
    const SingleThreadScope single;
    cv::Sobel(src, expected_dx, CV_32F, 1, 0, 3);
    cv::Sobel(src, expected_dy, CV_32F, 0, 1, 3);
  }
  lsfm::perf::BandBuffers buffers;
  for (int run = 0; run < 2; ++run) {  // the second run reuses the buffers
    cv::Mat dx;
    cv::Mat dy;
    lsfm::perf::bandedSobel(src, dx, dy, CV_32F, 3, buffers);
    EXPECT_EQ(cv::norm(expected_dx, dx, cv::NORM_INF), 0.0) << "run " << run;
    EXPECT_EQ(cv::norm(expected_dy, dy, cv::NORM_INF), 0.0) << "run " << run;
  }
}

TEST(ParallelBands, DftMatchesSingleThreaded) {
  const cv::Mat src = randomFrame(k1080p, CV_32FC2);
  cv::Mat expected;
  {
    const SingleThreadScope single;
    cv::dft(src, expected, cv::DFT_COMPLEX_OUTPUT);
  }
  lsfm::perf::DftBuffers buffers;
  for (int run = 0; run < 2; ++run) {  // the second run reuses the buffers
    cv::Mat spectrum;
    lsfm::perf::parallelDft(src, spectrum, buffers);
    ASSERT_EQ(spectrum.size(), expected.size());
    ASSERT_EQ(spectrum.type(), expected.type());
    EXPECT_LE(cv::norm(expected, spectrum, cv::NORM_L2 | cv::NORM_RELATIVE), 1e-4) << "run " << run;
  }
}

TEST(ParallelBands, RejectsAKernelWithoutRadius) {
  const cv::Mat src = randomFrame(cv::Size(64, 48), CV_8UC1);
  cv::Mat out;
  cv::Mat dy;
  lsfm::perf::BandBuffers buffers;
  EXPECT_THROW(lsfm::perf::bandedGaussianBlur(src, out, cv::Size(0, 0), 2.0, buffers), cv::Exception);
  EXPECT_THROW(lsfm::perf::bandedSobel(src, out, dy, CV_32F, 1, buffers), cv::Exception);
}

TEST(ParallelBands, SingleThreadScopeRestoresThreadCount) {
  cv::setNumThreads(3);
  {
    const SingleThreadScope single;
    EXPECT_EQ(cv::getNumThreads(), 1);
  }
  EXPECT_EQ(cv::getNumThreads(), 3);
  cv::setNumThreads(-1);
}

}  // namespace
