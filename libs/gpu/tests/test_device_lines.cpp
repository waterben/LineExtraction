//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_device_lines.cpp
/// @brief Tests of the results of a detection that stay on the device.

#include <gpu/device_lines.hpp>
#include <gpu/environment.hpp>
#include <gpu/lsd_chains.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#if defined(LSFM_WITH_CUDA)
#  include <opencv2/core/cuda.hpp>
#endif

#include <cstddef>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {

using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::DeviceImageView;
using lsfm::DeviceLines;
using lsfm::LsdChains;

BackendPolicy policy_of(BackendMode mode) {
  BackendPolicy policy;
  policy.mode = mode;
  return policy;
}

/// @brief Polygons and lines under some noise, so that the detector has many chains to link.
cv::Mat test_image(const cv::Size& size) {
  cv::Mat img(240, 320, CV_8UC1, cv::Scalar(30));
  const std::vector<cv::Point> quad{{30, 50}, {150, 25}, {175, 160}, {55, 180}};
  cv::fillConvexPoly(img, quad, cv::Scalar(220));
  cv::rectangle(img, cv::Rect(200, 120, 90, 60), cv::Scalar(140), cv::FILLED);
  cv::line(img, cv::Point(20, 215), cv::Point(300, 200), cv::Scalar(230), 3, cv::LINE_AA);
  cv::Mat scaled;
  cv::resize(img, scaled, size);
  cv::Mat noise(size, CV_8UC1);
  cv::RNG rng(7);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 20);
  scaled += noise;
  return scaled;
}

TEST(DeviceLinesHandle, AnEmptyHandleHoldsNothing) {
  const DeviceLines lines;
  EXPECT_TRUE(lines.empty());
  EXPECT_EQ(lines.imageSize(), cv::Size());
  EXPECT_EQ(lines.segmentCount(), 0);
  EXPECT_EQ(lines.deviceSegments(), nullptr);
  EXPECT_EQ(lines.gx().data, nullptr);
  EXPECT_TRUE(lines.lineSegments().empty());
  EXPECT_TRUE(lines.points().empty());
  EXPECT_TRUE(lines.lineSupportSegments().empty());
  EXPECT_TRUE(lines.segments().empty());
  EXPECT_NO_THROW(lines.wait());
}

TEST(DeviceLinesHandle, NeedsTheDevice) {
  LsdChains<float> detector(policy_of(BackendMode::kCpu));
  const cv::Mat image = test_image(cv::Size(320, 240));
  EXPECT_THROW(static_cast<void>(detector.detectToDevice(image)), std::runtime_error);
  EXPECT_EQ(detector.backend(), lsfm::Backend::kCpu);
  EXPECT_TRUE(detector.lineSegments().empty());
  EXPECT_THROW(static_cast<void>(detector.detectToDevice(cv::Mat())), std::invalid_argument);
}

#if defined(LSFM_WITH_CUDA)

/// @brief Skip without a device, or fail where one is demanded.
bool have_device() {
  if (lsfm::cuda_available(0)) return true;
  if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
    ADD_FAILURE() << "no CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
  }
  return false;
}

#  define REQUIRE_DEVICE() \
    if (!have_device()) GTEST_SKIP() << "no CUDA device"

cv::Mat download(const DeviceImageView& view, cv::cuda::Stream& stream = cv::cuda::Stream::Null()) {
  const cv::cuda::GpuMat device(view.rows, view.cols, view.type, const_cast<void*>(view.data), view.step);
  cv::Mat host;
  device.download(host, stream);
  stream.waitForCompletion();
  return host;
}

/// @brief Expect the handle to hold what the detector found on the host.
void expect_as_detected(const DeviceLines& lines, const LsdChains<float>& host) {
  ASSERT_EQ(lines.segmentCount(), static_cast<int>(host.lineSegments().size()));
  ASSERT_EQ(lines.lineSegments().size(), host.lineSegments().size());
  for (std::size_t i = 0; i != host.lineSegments().size(); ++i) {
    EXPECT_EQ(lines.lineSegments()[i].endPoints(), host.lineSegments()[i].endPoints()) << i;
  }
  EXPECT_EQ(lines.points(), host.points());
  EXPECT_EQ(lines.pointCount(), static_cast<int>(host.points().size()));
  ASSERT_EQ(lines.segments().size(), host.segments().size());
  EXPECT_EQ(lines.chainCount(), static_cast<int>(host.segments().size()));
  for (std::size_t i = 0; i != host.segments().size(); ++i) {
    EXPECT_EQ(lines.segments()[i].begin(), host.segments()[i].begin()) << i;
    EXPECT_EQ(lines.segments()[i].end(), host.segments()[i].end()) << i;
  }
  ASSERT_EQ(lines.lineSupportSegments().size(), host.lineSupportSegments().size());
  for (std::size_t i = 0; i != host.lineSupportSegments().size(); ++i) {
    EXPECT_EQ(lines.lineSupportSegments()[i].begin(), host.lineSupportSegments()[i].begin()) << i;
    EXPECT_EQ(lines.lineSupportSegments()[i].end(), host.lineSupportSegments()[i].end()) << i;
  }
  EXPECT_EQ(cv::norm(download(lines.gx()), host.imageData("gx"), cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(download(lines.gy()), host.imageData("gy"), cv::NORM_INF), 0.0);
}

TEST(DeviceLinesHandle, HoldsWhatTheDetectorFinds) {
  REQUIRE_DEVICE();
  const cv::Mat image = test_image(cv::Size(640, 480));
  LsdChains<float> host(policy_of(BackendMode::kCuda));
  host.detect(image);
  LsdChains<float> detector(policy_of(BackendMode::kAuto));
  const DeviceLines from_host = detector.detectToDevice(image);
  ASSERT_FALSE(from_host.empty());
  EXPECT_EQ(from_host.imageSize(), image.size());
  EXPECT_TRUE(detector.lineSegments().empty());
  expect_as_detected(from_host, host);

  const cv::cuda::GpuMat device(image);
  expect_as_detected(detector.detectToDevice(DeviceImageView::of(device)), host);
}

TEST(DeviceLinesHandle, KeepsItsMemoryUntilItIsReleased) {
  REQUIRE_DEVICE();
  const cv::Mat first = test_image(cv::Size(640, 480));
  cv::Mat second;
  cv::flip(first, second, 1);
  auto detector = std::make_unique<LsdChains<float>>(policy_of(BackendMode::kCuda));
  const DeviceLines lines = detector->detectToDevice(first);
  DeviceLines other = detector->detectToDevice(second);
  EXPECT_NE(lines.gx().data, other.gx().data);
  const void* released = other.gx().data;
  other = DeviceLines();
  const DeviceLines again = detector->detectToDevice(second);
  EXPECT_EQ(again.gx().data, released);

  LsdChains<float> host(policy_of(BackendMode::kCuda));
  host.detect(first);
  detector.reset();  // a handle may outlive its detector
  expect_as_detected(lines, host);
}

TEST(DeviceLinesHandle, IsReadOnAnotherStreamAfterWaitOn) {
  REQUIRE_DEVICE();
  const cv::Mat image = test_image(cv::Size(1920, 1080));
  LsdChains<float> host(policy_of(BackendMode::kCuda));
  host.detect(image);
  LsdChains<float> detector(policy_of(BackendMode::kCuda));
  cv::cuda::Stream own(1);  // cudaStreamNonBlocking
  cv::cuda::Stream other(1);
  const DeviceLines lines = detector.detectToDevice(image, lsfm::DeviceStream(own.cudaPtr()));
  EXPECT_EQ(lines.stream().handle(), own.cudaPtr());
  lines.waitOn(lsfm::DeviceStream(other.cudaPtr()));
  EXPECT_EQ(cv::norm(download(lines.gx(), other), host.imageData("gx"), cv::NORM_INF), 0.0);
  // A second detection on another stream does not disturb the copies into the first result.
  const DeviceLines next = detector.detectToDevice(image, lsfm::DeviceStream(other.cudaPtr()));
  expect_as_detected(next, host);
  expect_as_detected(lines, host);
}

TEST(DeviceLinesHandle, AnImageWithoutEdgesOrTooSmallGivesAResultWithoutSegments) {
  REQUIRE_DEVICE();
  LsdChains<float> detector(policy_of(BackendMode::kCuda));
  const DeviceLines flat = detector.detectToDevice(cv::Mat(240, 320, CV_8UC1, cv::Scalar(90)));
  ASSERT_FALSE(flat.empty());
  EXPECT_EQ(flat.segmentCount(), 0);
  EXPECT_NE(flat.gx().data, nullptr);
  EXPECT_TRUE(flat.lineSegments().empty());
  EXPECT_TRUE(flat.points().empty());
}

#endif

}  // namespace
