//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_lsd_chains.cpp
/// @brief Tests of the line chain detector that follows the backend policy

#include <gpu/calibration.hpp>
#include <gpu/detail/line_chains.hpp>
#include <gpu/environment.hpp>
#include <gpu/lsd_chains.hpp>
#include <lsd/line_graph.hpp>
#include <lsd/lsd_cc.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::LineSegment2f;
using lsfm::LsdBase;
using lsfm::LsdCC;
using lsfm::LsdChains;
using lsfm::Value;
using lsfm::detail::ChainSettings;

using Segments = std::vector<LineSegment2f>;

BackendPolicy policy_of(BackendMode mode) {
  BackendPolicy policy;
  policy.mode = mode;
  return policy;
}

BackendContext context_of(bool cuda_usable) {
  BackendContext context;
  context.cuda_usable = cuda_usable;
  return context;
}

/// @brief Polygons and lines with edges in several directions.
cv::Mat shapes(const cv::Size& size = cv::Size(320, 240)) {
  cv::Mat img(240, 320, CV_8UC1, cv::Scalar(30));
  const std::vector<cv::Point> quad{{30, 50}, {150, 25}, {175, 160}, {55, 180}};
  cv::fillConvexPoly(img, quad, cv::Scalar(220));
  cv::rectangle(img, cv::Rect(200, 120, 90, 60), cv::Scalar(140), cv::FILLED);
  cv::line(img, cv::Point(20, 215), cv::Point(300, 200), cv::Scalar(230), 3, cv::LINE_AA);
  cv::Mat scaled;
  cv::resize(img, scaled, size);
  return scaled;
}

/// @brief The same shapes under noise, whose edges give many more chains.
cv::Mat noisy_shapes(const cv::Size& size) {
  cv::Mat img = shapes(size);
  cv::Mat noise(size, CV_8UC1);
  cv::RNG rng(7);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 60);
  cv::GaussianBlur(img + noise, img, cv::Size(5, 5), 1.0);
  return img;
}

/// @brief The segments of the CPU form the detector wraps.
template <class FT = float>
std::vector<lsfm::LineSegment<FT>> reference(const cv::Mat& image, const ChainSettings& settings = ChainSettings()) {
  return lsfm::detail::to_line_segments<FT>(lsfm::detail::detect_line_chains(image, settings));
}

/// @brief How far a line may turn or lie apart; the device rounds the fit differently. With fast-math, as
/// `--config=release` builds, the CPU form rounds differently too where it is compiled into another file.
struct Tolerance {
#if defined(LSFM_FAST_MATH)
  double angle = 1e-5;
  double offset = 1e-3;
#else
  double angle = 0.0;
  double offset = 0.0;
#endif
};

/// @brief Expect the same segments in the same order. With fast-math a point right on the error distance may split a
/// segment in one of the two alone: at most two segments, and one in a hundred, may be found by one of them only.
template <class LineSegments>
void expect_segments(const LineSegments& actual, const LineSegments& expected, const Tolerance& tolerance = {}) {
  const auto close = [&](auto a, auto b) { return std::abs(static_cast<double>(a - b)) <= tolerance.offset; };
  const auto turned = [&](auto a, auto b) { return std::abs(static_cast<double>(a - b)) > tolerance.angle; };
  const auto same = [&](const auto& a, const auto& b) {
    if (turned(a.normalX(), b.normalX()) || turned(a.normalY(), b.normalY())) return false;
    const auto near = [&](const auto& p, const auto& q) {
      return close(lsfm::getX(p), lsfm::getX(q)) && close(lsfm::getY(p), lsfm::getY(q));
    };
    return near(a.startPoint(), b.startPoint()) && near(a.endPoint(), b.endPoint());
  };
#if defined(LSFM_FAST_MATH)
  std::size_t shared = 0;
  std::size_t next = 0;
  for (std::size_t i = 0; i != expected.size(); ++i) {
    // The segments one of the two has alone are few, so a shared one lies close by in the other.
    for (std::size_t j = next; j != std::min(actual.size(), next + 16); ++j) {
      if (same(actual[j], expected[i])) {
        ++shared;
        next = j + 1;
        break;
      }
    }
  }
  const std::size_t alone = actual.size() + expected.size() - 2 * shared;
  EXPECT_LE(alone, 2 + expected.size() / 100) << "of " << expected.size() << " segments";
#else
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i != expected.size(); ++i) EXPECT_TRUE(same(actual[i], expected[i])) << i;
#endif
}

/// @brief Whether two detections found segments between the same points.
bool same_ends(const Segments& a, const Segments& b) {
  return std::equal(a.begin(), a.end(), b.begin(), b.end(),
                    [](const auto& one, const auto& other) { return one.endPoints() == other.endPoints(); });
}

TEST(CpuPath, EveryModeWithoutADeviceRunsOnTheCpuAndSaysWhy) {
  const cv::Mat image = shapes();
  const Segments expected = reference(image);
  ASSERT_GT(expected.size(), 8U);
  for (const BackendMode mode : {BackendMode::kCpu, BackendMode::kCuda, BackendMode::kAuto}) {
    SCOPED_TRACE(lsfm::to_string(mode));
    LsdChains<float> detector(policy_of(mode), context_of(false));
    EXPECT_EQ(detector.backend(), Backend::kCpu);
    EXPECT_EQ(detector.choice().reason, "nothing detected yet");
    detector.detect(image);
    expect_segments(detector.lineSegments(), expected);
    EXPECT_EQ(detector.backend(), Backend::kCpu);
    EXPECT_NE(detector.choice().reason, "nothing detected yet");
  }
}

TEST(CpuPath, TheThresholdCountsThePixels) {
  const cv::Mat image = shapes();
  BackendPolicy policy;
  policy.device = 1000;  // Where the policy chooses CUDA, the device is tried, and no machine has this one.
  for (const bool enough : {true, false}) {
    policy.min_pixels = image.total() + (enough ? 0 : 1);
    LsdChains<float> detector(policy, context_of(true));
    detector.detect(image);
    EXPECT_EQ(detector.choice().reason.rfind("the device failed (", 0) == 0, enough) << detector.choice().reason;
  }
}

TEST(CpuPath, ACalibrationIsReadUnderTheOperationsName) {
  EXPECT_EQ(lsfm::lsd_chains_operation(), "lsd.chains");
  lsfm::Calibration calibration(lsfm::CudaDevice{"test", 6, 1, 1U << 30U, true});
  calibration.set_samples("lsd.chains", {lsfm::CalibrationSample{1000000000, 1.0, 2.0}});  // The GPU never wins.
  BackendContext context = context_of(true);
  context.calibration = &calibration;
  BackendPolicy policy;
  policy.min_pixels = 1;
  policy.device = 1000;
  LsdChains<float> detector(policy, context);
  detector.detect(shapes());
  EXPECT_EQ(detector.choice().reason.find("the device failed"), std::string::npos) << detector.choice().reason;
}

TEST(CpuPath, ARegionOfALargerImageRunsOnTheCpu) {
  const cv::Mat image = shapes()(cv::Rect(40, 30, 200, 160));
  LsdChains<float> detector(policy_of(BackendMode::kCuda), context_of(true));
  detector.detect(image);
  EXPECT_EQ(detector.backend(), Backend::kCpu);
  EXPECT_NE(detector.choice().reason.find("region of a larger one"), std::string::npos) << detector.choice().reason;
  expect_segments(detector.lineSegments(), reference(image));
}

TEST(CpuPath, AnImageAsSmallAsTheKernelRunsOnTheCpu) {
  LsdChains<float> detector(policy_of(BackendMode::kCuda), context_of(true));
  for (const auto& [taps, size] : {std::pair(3, cv::Size(50, 1)), std::pair(5, cv::Size(50, 2)),
                                   std::pair(5, cv::Size(1, 50)), std::pair(7, cv::Size(50, 3))}) {
    SCOPED_TRACE(std::to_string(taps) + " taps, " + std::to_string(size.width) + "x" + std::to_string(size.height));
    detector.kernelSize(taps);
    detector.detect(cv::Mat::zeros(size, CV_8UC1));
    EXPECT_EQ(detector.backend(), Backend::kCpu);
    EXPECT_NE(detector.choice().reason.find("the kernel's reach"), std::string::npos) << detector.choice().reason;
    EXPECT_TRUE(detector.lineSegments().empty());
  }
}

TEST(CpuPath, ADeviceErrorRunsOnTheCpuAndSaysSo) {
  const cv::Mat image = shapes();
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;  // No machine has this many devices, and a build without CUDA has none, so using it fails.
  LsdChains<float> detector(policy, context_of(true));
  // Twice: the failure leaves no state behind that the next image would trip over.
  for (int call = 0; call != 2; ++call) {
    detector.detect(image);
    expect_segments(detector.lineSegments(), reference(image));
    EXPECT_EQ(detector.backend(), Backend::kCpu);
    const std::string& reason = detector.choice().reason;
    EXPECT_EQ(reason.rfind("the device failed (", 0), 0U) << reason;
    EXPECT_NE(reason.find("); ran on the CPU"), std::string::npos) << reason;
  }
}

TEST(Detector, IsUsedThroughItsBaseClass) {
  const std::unique_ptr<LsdBase<float>> detector =
      std::make_unique<LsdChains<float>>(policy_of(BackendMode::kCpu), context_of(false));
  detector->detect(noisy_shapes(cv::Size(320, 240)));
  EXPECT_GT(detector->lines().size(), 0U);
  EXPECT_GT(detector->endPoints().size(), 0U);

  const cv::Mat image = shapes();
  detector->detect(image);
  const Segments expected = reference(image);
  expect_segments(detector->lineSegments(), expected);
  EXPECT_EQ(detector->lines().size(), expected.size());
  EXPECT_EQ(detector->endPoints().size(), expected.size());
  ASSERT_EQ(detector->imageDataDescriptor().size(), 2U);
  EXPECT_EQ(detector->imageData().size(), 2U);
}

TEST(Detector, GivesDoubleSegmentsToo) {
  const cv::Mat image = shapes();
  LsdChains<double> detector(policy_of(BackendMode::kCpu), context_of(false));
  detector.detect(image);
  expect_segments(detector.lineSegments(), reference<double>(image));
}

TEST(Detector, HasTheDefaultsOfLsdCC) {
  const LsdChains<float> detector(policy_of(BackendMode::kCpu), context_of(false));
  const LsdCC<float> other;
  const auto values = detector.values();
  ASSERT_EQ(values.size(), 7U);
  for (const auto& value : values) {
    SCOPED_TRACE(value.name);
    ASSERT_FALSE(other.valuePair(value.name).name.empty());
    EXPECT_EQ(value.value.toString(), other.value(value.name).toString());
  }
}

TEST(Detector, ASettingChangesTheResult) {
  const cv::Mat image = noisy_shapes(cv::Size(320, 240));
  LsdChains<float> detector(policy_of(BackendMode::kCpu), context_of(false));
  ChainSettings settings;
  Segments before = reference(image);
  const auto expect_change = [&](const std::string& name, const Value& value) {
    SCOPED_TRACE(name);
    detector.value(name, value);
    detector.detect(image);
    const Segments expected = reference(image, settings);
    expect_segments(detector.lineSegments(), expected);
    EXPECT_FALSE(same_ends(expected, before));
    before = expected;
  };
  settings.max_gap = 4;
  expect_change("edge_max_gap", 4);
  settings.corner_rule = true;
  expect_change("line_flags", lsfm::CC_CORNER_RULE);
  settings.high = 0.05F;
  expect_change("nms_th_high", 0.05F);
  settings.low = 0.03F;
  expect_change("nms_th_low", 0.03F);
  settings.min_pixels = 20;
  expect_change("edge_min_pixels", 20);
  settings.error_distance = 1.F;
  expect_change("split_error_distance", 1.F);
  settings.kernel_size = 5;
  expect_change("grad_kernel_size", 5);

  LsdChains<float> constructed(0.03F, 0.05F, 20, 4, 1.F, lsfm::CC_CORNER_RULE, policy_of(BackendMode::kCpu));
  constructed.kernelSize(5);
  constructed.detect(image);
  expect_segments(constructed.lineSegments(), reference(image, settings));
}

TEST(Detector, SettingsOutOfRangeAreRefusedAndChangeNothing) {
  LsdChains<float> detector(policy_of(BackendMode::kCpu), context_of(false));
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float infinity = std::numeric_limits<float>::infinity();
  for (const float threshold : {0.F, -0.1F, 1.5F, nan}) {
    EXPECT_THROW(detector.thresholdLow(threshold), std::invalid_argument) << threshold;
    EXPECT_THROW(detector.thresholdHigh(threshold), std::invalid_argument) << threshold;
  }
  for (const float distance : {-1.F, nan, infinity}) {
    EXPECT_THROW(detector.distance(distance), std::invalid_argument) << distance;
  }
  EXPECT_THROW(detector.minPixels(1), std::invalid_argument);
  for (const int taps : {1, 4, 9})
    EXPECT_THROW(detector.value("grad_kernel_size", taps), std::invalid_argument) << taps;
  for (const int gap : {-1, 32768}) EXPECT_THROW(detector.maxGap(gap), std::invalid_argument) << gap;
  for (const int flags : {-1, 1, 4, 3, 8}) EXPECT_THROW(detector.flags(flags), std::invalid_argument) << flags;
  EXPECT_FLOAT_EQ(detector.thresholdLow(), 0.004F);
  EXPECT_FLOAT_EQ(detector.thresholdHigh(), 0.012F);
  EXPECT_FLOAT_EQ(detector.distance(), 2.F);
  EXPECT_EQ(detector.minPixels(), 10);
  EXPECT_EQ(detector.kernelSize(), 3);
  EXPECT_EQ(detector.maxGap(), 0);
  EXPECT_EQ(detector.flags(), 0);
}

TEST(Detector, ARefusedImageLeavesNoLines) {
  const cv::Mat image = shapes();
  cv::Mat color;
  cv::cvtColor(image, color, cv::COLOR_GRAY2BGR);
  cv::Mat floats;
  image.convertTo(floats, CV_32F);
  const std::vector<cv::Mat> refused{cv::Mat(), color, floats, cv::Mat::zeros(1, 32768, CV_8UC1),
                                     cv::Mat::zeros(32768, 1, CV_8UC1)};
  LsdChains<float> detector(policy_of(BackendMode::kCpu), context_of(false));
  for (const cv::Mat& bad : refused) {
    detector.detect(image);
    ASSERT_FALSE(detector.lineSegments().empty());
    EXPECT_THROW(detector.detect(bad), std::invalid_argument);
    EXPECT_TRUE(detector.lineSegments().empty());
    EXPECT_TRUE(detector.lines().empty());
  }
  detector.detect(image);
  ASSERT_FALSE(detector.lineSegments().empty());
  detector.thresholdLow(0.5F);
  EXPECT_THROW(detector.detect(image), std::invalid_argument);
  EXPECT_TRUE(detector.lineSegments().empty());
}

TEST(Detector, ARingWithoutADirectionGivesAHorizontalLine) {
  // The contour of a small disc spreads equally in every direction; a wide error distance keeps it in one range.
  cv::Mat image(40, 40, CV_8UC1, cv::Scalar(20));
  cv::circle(image, cv::Point(20, 20), 3, cv::Scalar(200), cv::FILLED);
  LsdChains<float> detector(policy_of(BackendMode::kCpu), context_of(false));
  detector.distance(50.F);
  detector.detect(image);
  ASSERT_FALSE(detector.lineSegments().empty());
  for (const auto& segment : detector.lineSegments()) {
    EXPECT_EQ(segment.normalX(), 0.F);
    EXPECT_EQ(std::abs(segment.normalY()), 1.F);
  }
}

/// @brief Whether device 0 can run the kernels; without it the running test is skipped or, where a device is required,
/// failed.
bool have_device() {
  if (lsfm::cuda_available(0)) return true;
  if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
    ADD_FAILURE() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
  } else {
    [] { GTEST_SKIP() << "no usable CUDA device"; }();
  }
  return false;
}

TEST(Detector, GivesThePointsAndChainsOfItsSegments) {
  LsdChains<float> detector(policy_of(BackendMode::kCpu), context_of(false));
  EXPECT_TRUE(detector.points().empty());
  EXPECT_TRUE(detector.imageData("gx").empty());
  const cv::Mat image = noisy_shapes(cv::Size(320, 240));
  detector.detect(image);

  const auto& points = detector.points();
  const auto& supports = detector.lineSupportSegments();
  ASSERT_EQ(supports.size(), detector.lineSegments().size());
  ASSERT_FALSE(supports.empty());
  for (std::size_t i = 0; i != supports.size(); ++i) {
    const lsfm::EdgeSegment& support = supports[i];
    ASSERT_LE(support.end(), points.size());
    ASSERT_GE(support.size(), 2U);
    const LineSegment2f& segment = detector.lineSegments()[i];
    // The segment ends where its first and last pixel lie along the line.
    const auto& first = points[support.begin()];
    const auto start = segment.startPoint();
    EXPECT_LE(std::hypot(lsfm::getX(start) - static_cast<float>(lsfm::getX(first)),
                         lsfm::getY(start) - static_cast<float>(lsfm::getY(first))),
              detector.distance() + 1.F)
        << i;
  }

  std::size_t chained = 0;
  for (const lsfm::EdgeSegment& chain : detector.segments()) {
    ASSERT_LE(chain.end(), points.size());
    chained += chain.size();
  }
  EXPECT_EQ(chained, points.size());

  ASSERT_EQ(detector.indexes().size(), points.size());
  EXPECT_EQ(detector.indexes().front(), static_cast<std::size_t>(lsfm::getY(points.front())) * 320 +
                                            static_cast<std::size_t>(lsfm::getX(points.front())));

  const lsfm::detail::ChainEdges edges = lsfm::detail::find_edges(image, ChainSettings());
  EXPECT_EQ(cv::norm(detector.imageData("gx"), edges.gradient.dx, cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(detector.imageData("gy"), edges.gradient.dy, cv::NORM_INF), 0.0);

  EXPECT_THROW(detector.detect(cv::Mat()), std::invalid_argument);
  EXPECT_TRUE(detector.points().empty());
  EXPECT_TRUE(detector.lineSupportSegments().empty());
  EXPECT_TRUE(detector.segments().empty());
  EXPECT_TRUE(detector.imageData("gx").empty());
}

TEST(Detector, ALineGraphIsBuiltFromItsDetection) {
  LsdChains<float> detector(policy_of(BackendMode::kCpu), context_of(false));
  cv::Mat image(200, 200, CV_8UC1, cv::Scalar(30));
  cv::rectangle(image, cv::Rect(50, 50, 100, 100), cv::Scalar(220), cv::FILLED);
  detector.detect(image);

  const lsfm::LineGraph<float> graph = lsfm::LineGraphBuilder<float>().build(detector);
  ASSERT_EQ(graph.edges().size(), detector.lineSegments().size());
  for (const auto& edge : graph.edges()) EXPECT_GE(edge.chain, 0);
  // The four corners of the rectangle, validated by the gradient.
  EXPECT_EQ(graph.constraints().positions.size(), 4U);
}

TEST(DevicePath, DeviceMatchesCpu) {
  if (!have_device()) return;
  LsdChains<float> device(policy_of(BackendMode::kCuda), context_of(true));
  LsdChains<float> cpu(policy_of(BackendMode::kCpu), context_of(false));
  std::size_t segments = 0;
  // With 4 pixels, the chains are also joined over gaps and cut at corners.
  for (const int taps : {3, 5, 7}) {
    for (const int min_pixels : {10, 4}) {
      for (const cv::Size size : {cv::Size(320, 240), cv::Size(1920, 1080), cv::Size(33, 65), cv::Size(640, 480)}) {
        SCOPED_TRACE(std::to_string(taps) + " taps, " + std::to_string(min_pixels) + " pixels, " +
                     std::to_string(size.width) + "x" + std::to_string(size.height));
        for (LsdChains<float>* detector : {&device, &cpu}) {
          detector->kernelSize(taps);
          detector->minPixels(min_pixels);
          detector->maxGap(min_pixels == 4 ? 3 : 0);
          detector->flags(min_pixels == 4 ? lsfm::CC_CORNER_RULE : 0);
          detector->detect(noisy_shapes(size));
        }
        ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
        // The largest deviations of the fit: 1e-4 rad and 1e-3 pixels at the centroid.
        expect_segments(device.lineSegments(), cpu.lineSegments(), Tolerance{1e-4, 0.05});
        segments += cpu.lineSegments().size();
      }
    }
  }
  EXPECT_GT(segments, 1000U);
}

TEST(DevicePath, TheSupportAndTheGradientAreThoseOfTheCpu) {
  if (!have_device()) return;
  LsdChains<float> device(policy_of(BackendMode::kCuda), context_of(true));
  LsdChains<float> cpu(policy_of(BackendMode::kCpu), context_of(false));
  const cv::Mat image = noisy_shapes(cv::Size(640, 480));
  device.detect(image);
  cpu.detect(image);
  ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;

  EXPECT_EQ(device.points(), cpu.points());
  ASSERT_EQ(device.segments().size(), cpu.segments().size());
  for (std::size_t i = 0; i != cpu.segments().size(); ++i) {
    EXPECT_EQ(device.segments()[i].begin(), cpu.segments()[i].begin()) << i;
    EXPECT_EQ(device.segments()[i].end(), cpu.segments()[i].end()) << i;
  }
  EXPECT_EQ(cv::norm(device.imageData("gx"), cpu.imageData("gx"), cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(device.imageData("gy"), cpu.imageData("gy"), cv::NORM_INF), 0.0);

  // The next image replaces the gradient, also where the one before was read.
  const cv::Mat flipped = [&] {
    cv::Mat out;
    cv::flip(image, out, 1);
    return out;
  }();
  device.detect(flipped);
  cpu.detect(flipped);
  EXPECT_EQ(cv::norm(device.imageData("gx"), cpu.imageData("gx"), cv::NORM_INF), 0.0);
#if !defined(LSFM_FAST_MATH)
  const lsfm::LineGraph<float> from_device = lsfm::LineGraphBuilder<float>().build(device);
  const lsfm::LineGraph<float> from_cpu = lsfm::LineGraphBuilder<float>().build(cpu);
  EXPECT_EQ(from_device.nodes().size(), from_cpu.nodes().size());
  EXPECT_EQ(from_device.incidences().size(), from_cpu.incidences().size());
#endif
}

TEST(DevicePath, AnImageWithoutEdgesGivesNothing) {
  if (!have_device()) return;
  LsdChains<float> device(policy_of(BackendMode::kCuda), context_of(true));
  device.detect(cv::Mat(240, 320, CV_8UC1, cv::Scalar(90)));
  EXPECT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
  EXPECT_TRUE(device.lineSegments().empty());
}

}  // namespace
