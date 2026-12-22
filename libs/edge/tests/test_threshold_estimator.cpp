//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_threshold_estimator.cpp
/// @brief Tests of the Otsu threshold and its histogram.

#include <edge/threshold_estimator.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <cstddef>

namespace {

using lsfm::ThresholdOtsu;

/// Two groups of values, around 100 and around 800, and a few above the range of the estimators below.
cv::Mat two_groups() {
  cv::Mat mag(40, 50, CV_32SC1);
  cv::RNG rng(3);
  for (int row = 0; row < mag.rows; ++row) {
    for (int col = 0; col < mag.cols; ++col) {
      mag.at<int>(row, col) = (col < 35 ? 100 : 800) + rng.uniform(-50, 50);
    }
  }
  mag.row(0).setTo(5000);
  return mag;
}

TEST(ThresholdOtsu, SeparatesTwoGroups) {
  const int threshold = ThresholdOtsu<int>(1024).process(two_groups());
  EXPECT_GE(threshold, 145);
  EXPECT_LT(threshold, 750);
}

TEST(ThresholdOtsu, FindsTheSameThresholdInACountedHistogram) {
  const cv::Mat mag = two_groups();
  const ThresholdOtsu<int, 128> estimator(1000);
  EXPECT_FLOAT_EQ(estimator.scale(), 0.128F);
  std::size_t bins[128] = {};
  for (int row = 0; row < mag.rows; ++row) {
    for (int col = 0; col < mag.cols; ++col) {
      const auto bin = static_cast<std::size_t>(static_cast<float>(mag.at<int>(row, col)) * estimator.scale());
      if (bin < 128) ++bins[bin];
    }
  }
  EXPECT_EQ(estimator.processHistogram(bins, static_cast<int>(mag.total())), estimator.process(mag));
}

TEST(ThresholdOtsu, IsZeroForAFlatImage) {
  EXPECT_EQ(ThresholdOtsu<int>(1024).process(cv::Mat(8, 8, CV_32SC1, cv::Scalar(300))), 0);
}

}  // namespace
