//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_gradient.cpp
/// @brief Unit tests for gradient computations.

#include <imgproc/derivative_gradient.hpp>

#include <gtest/gtest.h>

#include <cmath>

// A float magnitude (MT) keeps the fraction that an integer one cuts off
using Grad = lsfm::DerivativeGradient<uchar, short, float, float>;

static cv::Mat makeImg() { return (cv::Mat_<uchar>(2, 3) << 0, 50, 100, 150, 200, 250); }

TEST(GradientTest, ProcessAndAccessors) {
  Grad g;
  cv::Mat gx, gy, mag, dir;
  g.process(makeImg(), gx, gy, mag, dir);

  ASSERT_FALSE(gx.empty());
  ASSERT_FALSE(gy.empty());
  ASSERT_FALSE(mag.empty());
  ASSERT_FALSE(dir.empty());

  // Norm type provided by Magnitude (L2)
  EXPECT_EQ(g.normType(), lsfm::NormType::NORM_L2);

  auto mr = g.magnitudeRange();
  EXPECT_GE(mr.upper, mr.lower);

  auto gr = g.gradientRange();
  EXPECT_GE(gr.upper, -gr.lower);

  // Threshold mapping is monotonic and in range
  auto th = g.magnitudeThreshold(0.5);
  EXPECT_GT(th, 0);
  EXPECT_LE(th, mr.upper);
}

TEST(GradientTest, DefaultMagnitudeIsTheIntegerNorm) {
  // a slanted pattern of 9 x 11 pixels with gradients in every direction
  cv::Mat img(9, 11, CV_8U);
  for (int y = 0; y < img.rows; ++y) {
    for (int x = 0; x < img.cols; ++x) img.at<uchar>(y, x) = static_cast<uchar>((x * x * 7 + y * 31 + x * y * 5) % 256);
  }

  lsfm::DerivativeGradient<> g;
  g.process(img);
  const cv::Mat gx = g.gx();
  const cv::Mat gy = g.gy();
  const cv::Mat mag = g.magnitude();

  ASSERT_EQ(mag.type(), CV_32S);
  ASSERT_EQ(mag.size(), img.size());
  int truncated = 0;
  for (int y = 0; y < img.rows; ++y) {
    for (int x = 0; x < img.cols; ++x) {
      SCOPED_TRACE(cv::Point(x, y));
      const double dx = gx.at<short>(y, x);
      const double dy = gy.at<short>(y, x);
      const double norm = std::sqrt((dx * dx) + (dy * dy));
      EXPECT_EQ(mag.at<int>(y, x), static_cast<int>(norm));
      if (norm - std::floor(norm) > 0.5) ++truncated;
    }
  }
  EXPECT_GT(truncated, 0) << "no pixel tells truncation from rounding";
}
