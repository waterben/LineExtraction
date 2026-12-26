//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_threshold.cpp
/// @brief Unit tests for the threshold estimators and the threshold maps.

#include <edge/threshold.hpp>

#include <gtest/gtest.h>

using lsfm::DynamicThreshold;
using lsfm::GlobalThreshold;
using lsfm::ThresholdOtsu;

namespace {

/// @brief A map whose left half holds one value and whose right half another.
template <class IT>
cv::Mat twoLevels(IT low, IT high) {
  cv::Mat_<IT> mag(10, 20, low);
  mag.colRange(10, 20) = high;
  return mag;
}

template <class IT, int N, class FT>
void separates(IT low, IT high, IT r_max, IT r_min = 0) {
  const cv::Mat mag = twoLevels<IT>(low, high);
  const IT th = ThresholdOtsu<IT, N, FT>(r_max, r_min).process(mag);
  EXPECT_GE(th, low);
  EXPECT_LT(th, high);
}

}  // namespace

TEST(ThresholdTest, OtsuSeparatesTwoLevels) {
  separates<uchar, 256, float>(100, 200, 255);
  separates<uchar, 512, float>(100, 101, 255);
  separates<float, 256, float>(0.3F, 0.7F, 1.0F);
  separates<double, 256, double>(300, 700, 1141);
}

TEST(ThresholdTest, OtsuCountsTheLargestValue) {
  separates<uchar, 256, float>(100, 255, 255);
  separates<float, 256, float>(0.5F, 1.0F, 1.0F);
  // a value above the range counts for the last bin
  separates<float, 256, float>(0.5F, 3.0F, 1.0F);
}

TEST(ThresholdTest, OtsuStartsAtTheSmallestValue) {
  separates<float, 256, float>(1000.0F, 1002.0F, 1010.0F, 995.0F);
  separates<uchar, 256, float>(200, 210, 220, 190);
}

TEST(ThresholdTest, GlobalThresholdSelectsTheUpperClass) {
  const cv::Mat ret = GlobalThreshold<uchar>(255).process(twoLevels<uchar>(100, 200));
  EXPECT_EQ(cv::countNonZero(ret.colRange(0, 10)), 0);
  EXPECT_EQ(cv::countNonZero(ret.colRange(10, 20)), 100);
}

TEST(ThresholdTest, DynamicThresholdLeavesABlackAreaEmpty) {
  const cv::Mat mag = twoLevels<uchar>(0, 200);
  const cv::Mat parallel = DynamicThreshold<uchar>(2, 255).process(mag);
  const cv::Mat serial = DynamicThreshold<uchar, ThresholdOtsu<uchar, 512, float>, false>(2, 255).process(mag);
  EXPECT_EQ(cv::countNonZero(parallel.colRange(0, 10)), 0);
  EXPECT_EQ(cv::countNonZero(parallel.colRange(10, 20)), 100);
  EXPECT_EQ(cv::norm(parallel, serial, cv::NORM_INF), 0);
}
