//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************

#include <algorithm/line_nfa.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace lsfm;

namespace {

using Segments = std::vector<LineSegment2d>;

LineSegment2d segment(double x1, double y1, double x2, double y2) {
  return LineSegment2d(cv::Point2d(x1, y1), cv::Point2d(x2, y2));
}

/// A magnitude image of 1 with a row of 10, so one pixel in `rows` is 10 or more.
cv::Mat stripe(int rows, int cols, int row, int type) {
  cv::Mat mag(rows, cols, CV_64F, cv::Scalar(1));
  mag.row(row).setTo(10);
  cv::Mat out;
  mag.convertTo(out, type);
  return out;
}

/// -log10 of the number of tests times the binomial tail, summed term by term.
double binomial_nfa(int n, int k, double p, double log_nt) {
  double tail = 0;
  for (int i = k; i <= n; ++i) {
    tail += std::exp(std::lgamma(n + 1.0) - std::lgamma(i + 1.0) - std::lgamma(n - i + 1.0) + i * std::log(p) +
                     (n - i) * std::log1p(-p));
  }
  return -std::log10(tail) - log_nt;
}

}  // namespace

// =============================================================================
// Contrast
// =============================================================================

TEST(LineNfaContrastTest, ValueFollowsMinimumAlongTheLine) {
  const cv::Mat mag = stripe(10, 20, 5, CV_64F);

  const auto values = line_nfa_contrast(Segments{segment(0, 5, 9, 5)}, mag);

  // 10 pixels, 45 alignments, one pixel in ten is as strong as the weakest of them.
  ASSERT_EQ(values.size(), 1u);
  EXPECT_NEAR(values[0], 10.0 - std::log10(45.0), 1e-9);
}

TEST(LineNfaContrastTest, AlignmentsAreCountedOverAllLines) {
  const cv::Mat mag = stripe(10, 20, 5, CV_64F);

  const auto values = line_nfa_contrast(Segments{segment(0, 5, 9, 5), segment(0, 2, 9, 2)}, mag);

  ASSERT_EQ(values.size(), 2u);
  EXPECT_NEAR(values[0], 10.0 - std::log10(90.0), 1e-9);
  EXPECT_NEAR(values[1], -std::log10(90.0), 1e-9);
}

TEST(LineNfaContrastTest, ZeroPixelsAreNotPartOfTheShare) {
  cv::Mat mag = stripe(10, 20, 5, CV_64F);
  mag.rowRange(6, 10).setTo(0);  // 120 pixels are left, 20 of them strong

  const auto values = line_nfa_contrast(Segments{segment(0, 5, 9, 5), segment(0, 8, 9, 8)}, mag);

  EXPECT_NEAR(values[0], -(std::log10(90.0) + 10 * std::log10(20.0 / 120.0)), 1e-9);
  // Every non-zero pixel is at least 0, so the share is 1.
  EXPECT_NEAR(values[1], -std::log10(90.0), 1e-9);
}

TEST(LineNfaContrastTest, EveryPixelTypeGivesTheSameValue) {
  for (const int type : {CV_8U, CV_16S, CV_32S, CV_32F, CV_64F}) {
    const auto values = line_nfa_contrast(Segments{segment(0, 5, 9, 5)}, stripe(10, 20, 5, type));
    EXPECT_NEAR(values[0], 10.0 - std::log10(45.0), 1e-9) << "type " << type;
  }
}

TEST(LineNfaContrastTest, StaysFiniteForLongAndManyLines) {
  const cv::Mat mag = stripe(1000, 4000, 500, CV_32F);
  // 1200 lines of 4000 pixels: more alignments than an int holds, and 0.001^4000 is no double.
  const Segments lines(1200, segment(0, 500, 3999, 500));

  const auto values = line_nfa_contrast(lines, mag);

  const double nl = 1200.0 * (4000.0 * 3999.0 / 2);
  EXPECT_NEAR(values.front(), -(std::log10(nl) + 4000 * std::log10(0.001)), 1e-6);
}

TEST(LineNfaContrastTest, RoundsAndClampsTheEndPoints) {
  const cv::Mat mag = stripe(10, 20, 5, CV_64F);

  const auto inside = line_nfa_contrast(Segments{segment(0, 5, 19, 5)}, mag);
  const auto outside = line_nfa_contrast(Segments{segment(-1e12, 4.6, 1e12, 5.4)}, mag);

  EXPECT_DOUBLE_EQ(outside[0], inside[0]);
}

TEST(LineNfaContrastTest, TooShortLineAndFlatImageGiveMinusOne) {
  const cv::Mat mag = stripe(10, 20, 5, CV_64F);
  EXPECT_DOUBLE_EQ(line_nfa_contrast(Segments{segment(3, 5, 3.2, 5)}, mag)[0], -1.0);
  EXPECT_DOUBLE_EQ(line_nfa_contrast(Segments{segment(0, 5, 9, 5)}, cv::Mat::zeros(10, 20, CV_8U))[0], -1.0);
  EXPECT_TRUE(line_nfa_contrast(Segments{}, mag).empty());
}

TEST(LineNfaContrastTest, TakesFloatLines) {
  const std::vector<LineSegment2f> lines = {LineSegment2f(cv::Point2f(0, 5), cv::Point2f(9, 5))};
  EXPECT_NEAR(line_nfa_contrast(lines, stripe(10, 20, 5, CV_32F))[0], 10.0 - std::log10(45.0), 1e-9);
}

TEST(LineNfaContrastTest, RejectsBadInput) {
  const Segments lines = {segment(0, 5, 9, 5)};
  const double nan = std::numeric_limits<double>::quiet_NaN();
  cv::Mat bad = stripe(10, 20, 5, CV_64F);
  bad.at<double>(0, 0) = nan;

  EXPECT_THROW((void)line_nfa_contrast(lines, cv::Mat()), std::invalid_argument);
  EXPECT_THROW((void)line_nfa_contrast(lines, cv::Mat(10, 20, CV_8UC3, cv::Scalar::all(1))), std::invalid_argument);
  EXPECT_THROW((void)line_nfa_contrast(lines, cv::Mat(10, 20, CV_16U, cv::Scalar(1))), std::invalid_argument);
  EXPECT_THROW((void)line_nfa_contrast(lines, bad), std::invalid_argument);
  EXPECT_THROW((void)line_nfa_contrast(Segments{segment(nan, 5, 9, 5)}, stripe(10, 20, 5, CV_64F)),
               std::invalid_argument);
}

// =============================================================================
// Orientation
// =============================================================================

// A line that runs down the image expects a gradient to the right (0 degrees).

TEST(LineNfaOrientationTest, AllPixelsAligned) {
  const cv::Mat gx(100, 50, CV_16S, cv::Scalar(10));
  const cv::Mat gy = cv::Mat::zeros(100, 50, CV_16S);

  const auto values = line_nfa_orientation(Segments{segment(20, 10, 20, 29)}, gx, gy);

  const double log_nt = 2 * (std::log10(50.0) + std::log10(100.0));
  EXPECT_NEAR(values[0], -log_nt - 20 * std::log10(0.125), 1e-9);
}

TEST(LineNfaOrientationTest, TheOtherSideIsNotAligned) {
  const cv::Mat gx(100, 50, CV_32F, cv::Scalar(10));
  const cv::Mat gy = cv::Mat::zeros(100, 50, CV_32F);

  const auto values = line_nfa_orientation(Segments{segment(20, 29, 20, 10)}, gx, gy);

  EXPECT_NEAR(values[0], -2 * (std::log10(50.0) + std::log10(100.0)), 1e-9);
}

TEST(LineNfaOrientationTest, CountsThePixelsWithinTheTolerance) {
  cv::Mat gx(100, 50, CV_64F, cv::Scalar(10));
  cv::Mat gy = cv::Mat::zeros(100, 50, CV_64F);
  // Of the 40 pixels of the line, the last 10 are turned by 30 degrees.
  gy.rowRange(40, 50).setTo(10 * std::tan(CV_PI / 6));
  const Segments lines = {segment(20, 10, 20, 49)};
  const double log_nt = 2 * (std::log10(50.0) + std::log10(100.0));

  EXPECT_NEAR(line_nfa_orientation(lines, gx, gy)[0], binomial_nfa(40, 30, 0.125, log_nt), 0.1);
  EXPECT_NEAR(line_nfa_orientation(lines, gx, gy, 45.0, 0.25)[0], binomial_nfa(40, 40, 0.25, log_nt), 1e-9);
}

TEST(LineNfaOrientationTest, PixelWithoutGradientIsNotAligned) {
  const cv::Mat flat = cv::Mat::zeros(100, 50, CV_8U);

  const auto values = line_nfa_orientation(Segments{segment(20, 10, 20, 29)}, flat, flat);

  EXPECT_NEAR(values[0], -2 * (std::log10(50.0) + std::log10(100.0)), 1e-9);
}

TEST(LineNfaOrientationTest, StaysFiniteForALongLine) {
  const cv::Mat gx(4000, 10, CV_32S, cv::Scalar(10));
  const cv::Mat gy = cv::Mat::zeros(4000, 10, CV_32S);

  const auto values = line_nfa_orientation(Segments{segment(5, 0, 5, 3999)}, gx, gy);

  EXPECT_TRUE(std::isfinite(values[0]));
  EXPECT_GT(values[0], 3000);
}

TEST(LineNfaOrientationTest, TooShortLineGivesMinusOne) {
  const cv::Mat g = cv::Mat::ones(10, 10, CV_32F);
  EXPECT_DOUBLE_EQ(line_nfa_orientation(Segments{segment(3, 5, 3, 5.2)}, g, g)[0], -1.0);
}

TEST(LineNfaOrientationTest, RejectsBadInput) {
  const Segments lines = {segment(1, 1, 1, 8)};
  const cv::Mat g = cv::Mat::ones(10, 10, CV_32F);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  cv::Mat bad = g.clone();
  bad.at<float>(0, 0) = static_cast<float>(inf);

  EXPECT_THROW((void)line_nfa_orientation(lines, cv::Mat(), g), std::invalid_argument);
  EXPECT_THROW((void)line_nfa_orientation(lines, g, cv::Mat()), std::invalid_argument);
  EXPECT_THROW((void)line_nfa_orientation(lines, g, cv::Mat::ones(10, 11, CV_32F)), std::invalid_argument);
  EXPECT_THROW((void)line_nfa_orientation(lines, bad, g), std::invalid_argument);
  EXPECT_THROW((void)line_nfa_orientation(lines, g, bad), std::invalid_argument);
  for (const double p : {0.0, 1.0, -0.5, nan}) {
    EXPECT_THROW((void)line_nfa_orientation(lines, g, g, 22.5, p), std::invalid_argument) << p;
  }
  for (const double tau : {0.0, -1.0, inf, nan}) {
    EXPECT_THROW((void)line_nfa_orientation(lines, g, g, tau), std::invalid_argument) << tau;
  }
}
