//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_lsd_ld.cpp
/// @brief Tests of the adapters that turn a line detector into a line segment detector.

#include <lsd/lsd_hcv.hpp>
#include <lsd/lsd_ld.hpp>
#include <opencv2/opencv.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

using namespace lsfm;

namespace {

constexpr int kSize = 200;
constexpr int kEdgeRow = kSize / 2;
constexpr int kVotes = 100;

using SeparateSource = LsdLdES<LdHough<float>>;

using FourDirSource = EdgeSourceGRAD<DerivativeGradient<uchar, short, int, float, SobelDerivative, QuadraticMagnitude>,
                                     NonMaximaSuppression<short, int, float, FastNMS4<short, int, float>>>;

using SeparateFourDirSource = LsdLdES<LdHough<float>,
                                      Vec2,
                                      Vec2i,
                                      LineTracer<float, Vec2, Vec2i>,
                                      PixelEstimator<float, Vec2i>,
                                      FitLine<EigenFit<float, Vec2i>>,
                                      FourDirSource>;

/// One horizontal step edge across the whole image, between a dark and a bright half.
cv::Mat step_image(bool bright_below = true) {
  cv::Mat img(kSize, kSize, CV_8UC1, cv::Scalar(bright_below ? 40 : 200));
  img.rowRange(kEdgeRow, kSize).setTo(bright_below ? 200 : 40);
  return img;
}

/// Expects exactly one segment, along the whole step edge of step_image().
template <class Detector>
void expect_step_edge(const Detector& detector) {
  ASSERT_EQ(detector.lineSegments().size(), std::size_t{1});
  const auto ends = detector.endPoints().front();
  EXPECT_NEAR(ends[1], kEdgeRow - 0.5F, 0.5F);
  EXPECT_NEAR(ends[3], kEdgeRow - 0.5F, 0.5F);
  EXPECT_LE(std::fmin(ends[0], ends[2]), 3.0F);
  EXPECT_GE(std::fmax(ends[0], ends[2]), kSize - 4.0F);
  EXPECT_NEAR(detector.lineSegments().front().length(), kSize - 5.0F, 4.0F);
}

}  // namespace

TEST(LsdLdTest, SeparateEdgeSourceFindsTheLine) {
  for (const bool bright_below : {true, false}) {
    for (const int flags : {LD_NONE, LD_TRACER_DIRMAP, LD_USE_PRECISE_SPE, LD_TRACER_DIRMAP | LD_USE_PRECISE_SPE}) {
      SCOPED_TRACE(testing::Message() << "flags " << flags << ", bright below " << bright_below);
      SeparateSource detector(0.02F, 0.1F, 10, 3, flags);
      detector.value("hough_vote_th", kVotes);
      detector.detect(step_image(bright_below));

      expect_step_edge(detector);
      ASSERT_EQ(detector.points().size(), detector.indexes().size());
      ASSERT_FALSE(detector.points().empty());
      for (std::size_t i = 0; i != detector.points().size(); ++i) {
        const Vec2i& point = detector.points()[i];
        EXPECT_EQ(static_cast<std::size_t>(detector.indexes()[i]),
                  static_cast<std::size_t>(getY(point) * kSize + getX(point)));
      }
    }
  }
}

TEST(LsdLdTest, SeparateEdgeSourceKeepsItsFlagsAndThresholds) {
  constexpr int kFlags = LD_TRACER_DIRMAP | LD_USE_PRECISE_SPE;
  SeparateSource detector(0.02F, 0.1F, 10, 3, kFlags);

  EXPECT_EQ(detector.flags(), kFlags);
  EXPECT_EQ(detector.value("line_flags").getInt(), kFlags);
  EXPECT_FLOAT_EQ(static_cast<float>(detector.edgeSource().pixelExtractor().thresholdLow()), 0.02F);
  EXPECT_FLOAT_EQ(static_cast<float>(detector.edgeSource().pixelExtractor().thresholdHigh()), 0.1F);
  EXPECT_FLOAT_EQ(static_cast<float>(detector.lineDetector().edgeSource().pixelExtractor().thresholdLow()), 0.02F);
  EXPECT_FLOAT_EQ(static_cast<float>(detector.lineDetector().edgeSource().pixelExtractor().thresholdHigh()), 0.1F);

  SeparateFourDirSource other(0.03F, 0.2F);
  EXPECT_EQ(other.flags(), LD_NONE);
  EXPECT_FLOAT_EQ(static_cast<float>(other.edgeSource().pixelExtractor().thresholdLow()), 0.03F);
  EXPECT_FLOAT_EQ(static_cast<float>(other.edgeSource().pixelExtractor().thresholdHigh()), 0.2F);
  other.value("line_flags", LD_USE_PRECISE_SPE);
  EXPECT_EQ(other.flags(), LD_USE_PRECISE_SPE);
  other.value("hough_vote_th", kVotes);
  for (const bool bright_below : {true, false}) {
    SCOPED_TRACE(bright_below);
    other.detect(step_image(bright_below));
    expect_step_edge(other);
  }
}

TEST(LsdLdTest, SeparateEdgeSourceImageDataMatchesItsDescriptor) {
  SeparateSource detector;
  detector.value("hough_vote_th", kVotes);
  detector.detect(step_image());

  ASSERT_EQ(detector.imageData().size(), detector.imageDataDescriptor().size());
  EXPECT_EQ(detector.imageData("gx").type(), CV_16SC1);
  EXPECT_EQ(detector.imageData("gy").type(), CV_16SC1);
  EXPECT_EQ(detector.imageData("dir").type(), CV_32FC1);
  EXPECT_EQ(detector.imageData("mag").type(), CV_32SC1);
  EXPECT_EQ(detector.imageData("edge_map").type(), CV_8SC1);
  ASSERT_FALSE(detector.imageData("canny_map").empty());
  EXPECT_EQ(detector.imageData("canny_map").type(), CV_8UC1);
  EXPECT_EQ(cv::countNonZero(detector.imageData("canny_map").row(kEdgeRow - 1)), kSize - 2);

  detector.detect(cv::Mat(kSize, kSize / 2, CV_8UC1, cv::Scalar(0)));
  ASSERT_EQ(detector.imageData().size(), detector.imageDataDescriptor().size());
  EXPECT_EQ(detector.imageData("canny_map").cols, kSize / 2);
  EXPECT_TRUE(detector.lineSegments().empty());
}

TEST(LsdLdTest, SeparateEdgeSourceSharesNamedValues) {
  constexpr float kLow = 0.03F;
  constexpr float kHigh = 0.2F;
  const auto expect_both = [](SeparateSource& detector, float low, float high) {
    EXPECT_FLOAT_EQ(static_cast<float>(detector.edgeSource().pixelExtractor().thresholdLow()), low);
    EXPECT_FLOAT_EQ(static_cast<float>(detector.edgeSource().pixelExtractor().thresholdHigh()), high);
    EXPECT_FLOAT_EQ(static_cast<float>(detector.lineDetector().edgeSource().pixelExtractor().thresholdLow()), low);
    EXPECT_FLOAT_EQ(static_cast<float>(detector.lineDetector().edgeSource().pixelExtractor().thresholdHigh()), high);
    EXPECT_FLOAT_EQ(detector.value("nms_th_low").getFloat(), low);
    EXPECT_FLOAT_EQ(detector.value("nms_th_high").getFloat(), high);
  };

  const ValueManager::NameValueVector options = {NV("nms_th_low", kLow), NV("nms_th_high", kHigh)};
  SeparateSource from_vector(options);
  expect_both(from_vector, kLow, kHigh);
  SeparateSource from_list({NV("nms_th_low", kLow), NV("nms_th_high", kHigh)});
  expect_both(from_list, kLow, kHigh);

  SeparateSource detector;
  detector.value("nms_th_low", kLow);
  detector.value("nms_th_high", kHigh);
  expect_both(detector, kLow, kHigh);

  // Every value both know, not only the thresholds.
  detector.value("grad_kernel_size", 5);
  EXPECT_EQ(detector.edgeSource().value("grad_kernel_size").getInt(), 5);
  EXPECT_EQ(detector.lineDetector().value("grad_kernel_size").getInt(), 5);
  EXPECT_EQ(detector.value("grad_kernel_size").getInt(), 5);
  EXPECT_FALSE(detector.valuePair("nms_th_low").description.empty());

  // Each source can still be set alone, and the value read by name is that of the traced one.
  detector.lineDetector().value("nms_th_high", 0.5F);
  EXPECT_FLOAT_EQ(detector.value("nms_th_high").getFloat(), kHigh);
  detector.edgeSource().value("nms_th_high", 0.4F);
  EXPECT_FLOAT_EQ(detector.value("nms_th_high").getFloat(), 0.4F);
  EXPECT_FLOAT_EQ(detector.lineDetector().value("nms_th_high").getFloat(), 0.5F);
}

TEST(LsdLdTest, SeparateEdgeSourceReturnsTheTracedMaps) {
  // A weak edge above the strong one of step_image(). The traced source keeps the strong edge only, the line
  // detector's both.
  constexpr int kWeakRow = kEdgeRow / 2;
  constexpr int kBand = 5;
  cv::Mat img = step_image();
  img.rowRange(0, kWeakRow).setTo(10);

  SeparateSource detector;
  detector.edgeSource().value("nms_th_low", 0.2F);
  detector.edgeSource().value("nms_th_high", 0.3F);
  detector.lineDetector().value("nms_th_low", 0.004F);
  detector.lineDetector().value("nms_th_high", 0.012F);
  detector.detect(img);

  EXPECT_EQ(detector.imageData("gx").data, detector.edgeSource().gx().data);
  EXPECT_EQ(detector.imageData("gy").data, detector.edgeSource().gy().data);
  EXPECT_EQ(detector.imageData("dir").data, detector.edgeSource().direction().data);
  EXPECT_EQ(detector.imageData("mag").data, detector.edgeSource().magnitude().data);
  EXPECT_EQ(detector.imageData("edge_map").data, detector.edgeSource().directionMap().data);

  const cv::Mat canny = detector.imageData("canny_map");
  EXPECT_EQ(cv::norm(canny, detector.edgeSource().hysteresis_binary(), cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::countNonZero(canny.rowRange(kWeakRow - kBand, kWeakRow + kBand)), 0);
  EXPECT_GT(cv::countNonZero(canny.rowRange(kEdgeRow - kBand, kEdgeRow + kBand)), 0);
  const cv::Mat other = detector.lineDetector().imageData("canny_map");
  EXPECT_GT(cv::countNonZero(other.rowRange(kWeakRow - kBand, kWeakRow + kBand)), 0);
}

TEST(LsdLdTest, FollowsAWeakEdgeOfDirectionZero) {
  // One horizontal edge, brighter above than below, so that its gradient points up and its direction is 0. Only the
  // left part has enough contrast to seed the hysteresis; from kWeakCol on it lies between the two thresholds. The
  // contrast fades over a ramp that is too shallow to be an edge of its own, so no junction interrupts the edge.
  constexpr int kStrongCols = 40;
  constexpr int kWeakCol = 80;
  constexpr int kBelow = 100;
  constexpr int kStrong = 200;
  constexpr int kWeak = 115;
  constexpr float kLow = 0.02F;
  constexpr float kHigh = 0.1F;
  cv::Mat img(kSize, kSize, CV_8UC1, cv::Scalar(kBelow));
  for (int col = 0; col < kSize; ++col) {
    const int ramp = std::clamp(col - kStrongCols, 0, kWeakCol - kStrongCols);
    const int above = kStrong - (kStrong - kWeak) * ramp / (kWeakCol - kStrongCols);
    img.col(col).rowRange(0, kEdgeRow).setTo(above);
  }

  LsdHough<float> detector;
  detector.value("nms_th_low", kLow);
  detector.value("nms_th_high", kHigh);
  // Below the length of the strong part, so the line is found even if the weak part is lost.
  detector.value("hough_vote_th", kStrongCols - 10);
  detector.detect(img);

  const cv::Mat directions = detector.edgeSource().directionMap();
  const cv::Mat magnitudes = detector.edgeSource().magnitude();
  for (int col = kWeakCol + 1; col < kSize - 1; ++col) {
    ASSERT_EQ(static_cast<int>(directions.at<char>(kEdgeRow - 1, col)), 0) << "column " << col;
    ASSERT_GT(magnitudes.at<int>(kEdgeRow - 1, col), detector.edgeSource().magnitudeThreshold(kLow));
    ASSERT_LT(magnitudes.at<int>(kEdgeRow - 1, col), detector.edgeSource().magnitudeThreshold(kHigh));
  }

  float longest = 0;
  for (const auto& segment : detector.lineSegments()) {
    const auto ends = segment.endPoints();
    if (std::abs(ends[1] - ends[3]) < 1.0F && std::abs(ends[1] - kEdgeRow) < 2.0F) {
      longest = std::fmax(longest, segment.length());
    }
  }
  EXPECT_GE(longest, kSize - 10.0F);
}
