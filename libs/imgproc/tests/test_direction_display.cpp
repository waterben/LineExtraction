//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_direction_display.cpp
/// @brief Tests of direction_to_display against the direction image mapped to 8 bit the plain way.

#include <imgproc/direction_display.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/utility.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <tuple>

namespace {

/// @brief What direction_to_display promises: atan2 of each pixel in double, mapped linearly to 8 bit.
std::tuple<cv::Mat, double, double> expected(const cv::Mat& gx, const cv::Mat& gy) {
  cv::Mat angles(gx.size(), CV_64F);
  for (int row = 0; row < gx.rows; ++row) {
    for (int col = 0; col < gx.cols; ++col) {
      angles.at<double>(row, col) =
          std::atan2(static_cast<double>(gy.at<short>(row, col)), static_cast<double>(gx.at<short>(row, col)));
    }
  }
  double lowest = 0;
  double highest = 0;
  cv::minMaxLoc(angles, &lowest, &highest);
  const double factor = highest > lowest ? 255.0 / (highest - lowest) : 0.0;
  cv::Mat out(gx.size(), CV_8U);
  for (int row = 0; row < gx.rows; ++row) {
    for (int col = 0; col < gx.cols; ++col) {
      out.at<uchar>(row, col) = cv::saturate_cast<uchar>((angles.at<double>(row, col) - lowest) * factor);
    }
  }
  return {out, lowest, highest};
}

void expect_the_mapped_direction(const cv::Mat& gx, const cv::Mat& gy) {
  const auto [image, lowest, highest] = lsfm::direction_to_display(gx, gy);
  const auto [wanted, wanted_lowest, wanted_highest] = expected(gx, gy);
  ASSERT_EQ(image.type(), CV_8U);
  ASSERT_EQ(image.size(), gx.size());
  EXPECT_EQ(cv::countNonZero(image != wanted), 0);
  EXPECT_EQ(lowest, wanted_lowest);
  EXPECT_EQ(highest, wanted_highest);
}

TEST(DirectionDisplayTest, EveryGradientOfA3x3SobelOfGrayImagesIsMappedAsItsDirection) {
  constexpr int limit = 1020;  // 4 * 255
  cv::Mat gx(2 * limit + 1, 2 * limit + 1, CV_16S);
  cv::Mat gy(gx.size(), CV_16S);
  for (int row = 0; row < gx.rows; ++row) {
    for (int col = 0; col < gx.cols; ++col) {
      gx.at<short>(row, col) = static_cast<short>(col - limit);
      gy.at<short>(row, col) = static_cast<short>(row - limit);
    }
  }
  expect_the_mapped_direction(gx, gy);
}

TEST(DirectionDisplayTest, RandomGradientsOfAnySizeAreMappedAsTheirDirection) {
  cv::RNG random(7);
  for (const int most : {1, 3, 1000, 32767}) {
    for (int i = 0; i < 50; ++i) {
      cv::Mat gx(random.uniform(1, 30), random.uniform(1, 30), CV_16S);
      cv::Mat gy(gx.size(), CV_16S);
      random.fill(gx, cv::RNG::UNIFORM, -most, most + 1);
      random.fill(gy, cv::RNG::UNIFORM, -most, most + 1);
      expect_the_mapped_direction(gx, gy);
    }
  }
}

TEST(DirectionDisplayTest, WithoutTheProcessorsExtensionsTheImageIsTheSame) {
  cv::Mat gx(64, 67, CV_16S);
  cv::Mat gy(gx.size(), CV_16S);
  cv::RNG random(11);
  random.fill(gx, cv::RNG::UNIFORM, -1020, 1021);
  random.fill(gy, cv::RNG::UNIFORM, -1020, 1021);
  const bool optimized = cv::useOptimized();
  cv::setUseOptimized(false);
  expect_the_mapped_direction(gx, gy);
  cv::setUseOptimized(optimized);
}

TEST(DirectionDisplayTest, APartOfAnImageIsReadRowByRow) {
  cv::Mat gx(20, 30, CV_16S);
  cv::Mat gy(20, 30, CV_16S);
  cv::RNG random(3);
  random.fill(gx, cv::RNG::UNIFORM, -100, 101);
  random.fill(gy, cv::RNG::UNIFORM, -100, 101);
  const cv::Rect part(4, 3, 11, 9);
  expect_the_mapped_direction(gx(part), gy(part));
}

TEST(DirectionDisplayTest, OneDirectionBecomesAll0) {
  const cv::Mat gx(3, 4, CV_16S, cv::Scalar(5));
  const cv::Mat gy = cv::Mat::zeros(3, 4, CV_16S);
  const auto [image, lowest, highest] = lsfm::direction_to_display(gx, gy);
  EXPECT_EQ(cv::countNonZero(image), 0);
  EXPECT_EQ(lowest, 0.0);
  EXPECT_EQ(highest, 0.0);
}

TEST(DirectionDisplayTest, OtherTypesSizesAndEmptyImagesAreRefused) {
  const cv::Mat good = cv::Mat::zeros(3, 4, CV_16S);
  EXPECT_THROW(lsfm::direction_to_display(cv::Mat(), cv::Mat()), std::invalid_argument);
  EXPECT_THROW(lsfm::direction_to_display(cv::Mat::zeros(3, 4, CV_32F), good), std::invalid_argument);
  EXPECT_THROW(lsfm::direction_to_display(good, cv::Mat::zeros(3, 4, CV_8U)), std::invalid_argument);
  EXPECT_THROW(lsfm::direction_to_display(good, cv::Mat::zeros(4, 3, CV_16S)), std::invalid_argument);
  EXPECT_THROW(lsfm::direction_to_display(cv::Mat::zeros(3, 4, CV_16SC2), good), std::invalid_argument);
}

}  // namespace
