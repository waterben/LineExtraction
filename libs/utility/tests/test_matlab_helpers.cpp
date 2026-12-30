//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_matlab_helpers.cpp
/// @brief Unit tests for the value ranges and the histogram functions of matlab_helpers.hpp.

#include <utility/matlab_helpers.hpp>

#include <gtest/gtest.h>

namespace {

/// @brief Pixels of which most are near `mode` and one is `maximum`.
cv::Mat_<float> peaked(float mode, float maximum) {
  cv::Mat_<float> ret(8, 8, mode);
  ret(0, 0) = maximum;
  ret(7, 7) = maximum / 4;
  return ret;
}

}  // namespace

// Adding the increment up gives one value more or less than the size computed from it, for some ends.
TEST(MatlabRange, HasTheValuesItsSizeStates) {
  for (int i = 1; i <= 2000; ++i) {
    const float end = 0.37F * static_cast<float>(i);
    const float inc = end / 50;
    const cv::Mat_<float> values = lsfm::range<float>(0, end, inc);
    ASSERT_GE(values.cols, 50) << end;
    ASSERT_LE(values.cols, 51) << end;
    for (int k = 0; k != values.cols; ++k) {
      ASSERT_NEAR(values(0, k), inc * static_cast<float>(k), 1e-5F * end) << end << " at " << k;
    }
  }
}

TEST(MatlabRange, CountsWholeNumbers) {
  const cv::Mat_<int> values = lsfm::range<int>(2, 11, 3);
  ASSERT_EQ(values.cols, 4);
  EXPECT_EQ(values(0, 0), 2);
  EXPECT_EQ(values(0, 3), 11);
}

TEST(MatlabHist, CountsEveryPixelAboveZeroInTheGivenNumberOfBins) {
  for (int i = 1; i <= 2000; ++i) {
    const float maximum = 0.37F * static_cast<float>(i);
    const cv::Mat_<int> counts = lsfm::hist<float>(cv::Mat(peaked(maximum / 3, maximum)), 50);
    ASSERT_EQ(counts.cols, 50) << maximum;
    ASSERT_EQ(cv::sum(counts)[0], 64) << maximum;
    ASSERT_EQ(counts(0, 49), 1) << maximum;
  }
}

TEST(RayleighMode, IsTheCenterOfTheFullestBinForEveryMaximum) {
  for (int i = 1; i <= 2000; ++i) {
    const float maximum = 0.37F * static_cast<float>(i);
    // 0.333 is in the bin from 0.32 to 0.34 of the maximum.
    ASSERT_NEAR(lsfm::rayleighMode<float>(peaked(maximum * 0.333F, maximum)), maximum * 0.33F, 1e-4F * maximum)
        << maximum;
  }
}

TEST(RayleighMode, TakesTheLastBin) {
  for (int i = 1; i <= 2000; ++i) {
    const float maximum = 0.37F * static_cast<float>(i);
    const cv::Mat_<float> same(8, 8, maximum);
    ASSERT_NEAR(lsfm::rayleighMode<float>(same), maximum * 0.99F, 1e-4F * maximum) << maximum;
  }
}

TEST(RayleighMode, IsZeroWithoutAPixelAboveZero) {
  EXPECT_EQ(lsfm::rayleighMode<float>(cv::Mat_<float>(8, 8, 0.0F)), 0.0F);
}

TEST(MatlabMath, SinCosAndAtan2TakeEveryPixel) {
  const cv::Mat x = (cv::Mat_<float>(1, 3) << 0.0f, 1.0f, -2.0f), y = (cv::Mat_<float>(1, 3) << 1.0f, -1.0f, 0.5f);
  cv::Mat s, c, a;
  lsfm::sin<float>(x, s);
  lsfm::cos<float>(x, c);
  lsfm::atan2<float>(y, x, a);
  for (int i = 0; i != 3; ++i) {
    EXPECT_FLOAT_EQ(s.at<float>(i), std::sin(x.at<float>(i)));
    EXPECT_FLOAT_EQ(c.at<float>(i), std::cos(x.at<float>(i)));
    EXPECT_FLOAT_EQ(a.at<float>(i), std::atan2(y.at<float>(i), x.at<float>(i)));
  }
}
