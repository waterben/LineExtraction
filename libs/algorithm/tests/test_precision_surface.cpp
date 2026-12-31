//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_precision_surface.cpp
/// @brief Tests of PrecisionOptimize::surface, the mean magnitude over shifts and rotations.

#include <algorithm/precision_optimize.hpp>
#include <imgproc/mean.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

namespace {

using lsfm::PrecisionOptimize;
using Segment = PrecisionOptimize::LineSegmentType;

constexpr double kDegToRad = CV_PI / 180.0;

/// @brief The line the ridge is centered on.
Segment truth_segment() { return Segment(lsfm::Vec2<double>(20.0, 40.0), lsfm::Vec2<double>(100.0, 40.0)); }

/// @brief A Gaussian ridge of height 100 along @p line.
cv::Mat ridge_image(const Segment& line, int type) {
  cv::Mat img(100, 120, CV_64F);
  for (int y = 0; y < img.rows; ++y) {
    for (int x = 0; x < img.cols; ++x) {
      const double dist = line.distance(static_cast<double>(x), static_cast<double>(y));
      img.at<double>(y, x) = 100.0 * std::exp(-dist * dist / 2.0);
    }
  }
  cv::Mat out;
  img.convertTo(out, type);
  return out;
}

/// @brief The mean the optimizer reads for a line shifted and then rotated about its center.
double mean_at(const cv::Mat& mag, Segment line, double shift, double degrees) {
  line.translateOrtho(shift);
  line.rotate(degrees * kDegToRad, line.center());
  return lsfm::Mean<double, float>::process(mag, line);
}

TEST(PrecisionSurfaceTest, RowsAreRotationsAndColumnsShiftsWithTheEndsIncluded) {
  const cv::Mat mag = ridge_image(truth_segment(), CV_32F);
  Segment line = truth_segment();
  line.translateOrtho(1.0);
  PrecisionOptimize optimizer;
  optimizer.value("search_range_d", 2.0);
  optimizer.value("search_range_r", 3.0);

  const auto surface = optimizer.surface(mag, line, 5, 3);

  ASSERT_EQ(surface.values.type(), CV_64F);
  ASSERT_EQ(surface.values.rows, 3);
  ASSERT_EQ(surface.values.cols, 5);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 5; ++col) {
      const double expected = mean_at(mag, line, -2.0 + col, -3.0 + 3.0 * row);
      EXPECT_NEAR(surface.values.at<double>(row, col), expected, 1e-9) << row << " " << col;
    }
  }
}

TEST(PrecisionSurfaceTest, TheMiddleCellIsTheValueAtTheLine) {
  const cv::Mat mag = ridge_image(truth_segment(), CV_32F);
  Segment line = truth_segment();
  line.translateOrtho(0.7);
  PrecisionOptimize optimizer;

  const auto surface = optimizer.surface(mag, line, 7, 5);

  EXPECT_DOUBLE_EQ(surface.values.at<double>(2, 3), surface.value);
  EXPECT_DOUBLE_EQ(surface.value, mean_at(mag, line, 0.0, 0.0));
}

TEST(PrecisionSurfaceTest, TheBestIsWhereTheOptimizerPutsTheLine) {
  const cv::Mat mag = ridge_image(truth_segment(), CV_32F);
  Segment line = truth_segment();
  line.translateOrtho(1.0);
  PrecisionOptimize optimizer;
  optimizer.value("search_range_d", 2.0);

  const auto surface = optimizer.surface(mag, line, 41, 41);

  EXPECT_NEAR(surface.best_shift, -1.0, 0.05);
  EXPECT_NEAR(surface.best_rotation, 0.0, 0.05);
  EXPECT_GT(surface.best_value, surface.value);
  Segment optimized = line;
  EXPECT_DOUBLE_EQ(optimizer.optimize_line(mag, optimized), surface.best_value);
  EXPECT_DOUBLE_EQ(mean_at(mag, line, surface.best_shift, surface.best_rotation), surface.best_value);
}

TEST(PrecisionSurfaceTest, AnIntegerMagnitudeIsReadAsTheOptimizerReadsIt) {
  const cv::Mat mag = ridge_image(truth_segment(), CV_32S);
  PrecisionOptimize optimizer;

  const auto surface = optimizer.surface(mag, truth_segment(), 3, 3);

  EXPECT_NEAR(surface.value, 100.0, 1e-9);
  EXPECT_NEAR(surface.values.at<double>(1, 1), 100.0, 1e-9);
}

TEST(PrecisionSurfaceTest, ALineWithoutASampleInTheImageIsZero) {
  const cv::Mat mag(50, 50, CV_32F, cv::Scalar(7));
  const Segment outside(lsfm::Vec2<double>(10.0, 200.0), lsfm::Vec2<double>(40.0, 200.0));
  PrecisionOptimize optimizer;

  const auto surface = optimizer.surface(mag, outside, 3, 3);

  EXPECT_EQ(cv::countNonZero(surface.values), 0);
  EXPECT_EQ(surface.value, 0.0);
  EXPECT_EQ(surface.best_value, 0.0);
}

TEST(PrecisionSurfaceTest, RejectsAGridWithoutBothEndsAndAnotherType) {
  const cv::Mat mag(50, 50, CV_32F, cv::Scalar(7));
  PrecisionOptimize optimizer;

  EXPECT_THROW(optimizer.surface(mag, truth_segment(), 1, 3), std::invalid_argument);
  EXPECT_THROW(optimizer.surface(mag, truth_segment(), 3, 0), std::invalid_argument);
  EXPECT_THROW(optimizer.surface(cv::Mat(50, 50, CV_8U, cv::Scalar(7)), truth_segment(), 3, 3), std::invalid_argument);
}

}  // namespace
