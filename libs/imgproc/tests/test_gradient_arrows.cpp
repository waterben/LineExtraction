//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_gradient_arrows.cpp
/// @brief Tests of gradient_arrows and angle_arrows on images with known means.

#include <imgproc/gradient_arrows.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

/// @brief Row @p i of the arrows as x1, y1, x2, y2.
cv::Vec4f arrow(const cv::Mat& arrows, int i) {
  return {arrows.at<float>(i, 0), arrows.at<float>(i, 1), arrows.at<float>(i, 2), arrows.at<float>(i, 3)};
}

void expect_arrow(const cv::Mat& arrows, int i, const cv::Vec4f& expected) {
  const cv::Vec4f actual = arrow(arrows, i);
  for (int k = 0; k < 4; ++k) EXPECT_FLOAT_EQ(actual[k], expected[k]) << "arrow " << i << " value " << k;
}

TEST(GradientArrowsTest, AnArrowPerPixelRunsAlongTheGradientScaledByTheLargest) {
  cv::Mat gx = cv::Mat::zeros(1, 3, CV_16S);
  cv::Mat gy = cv::Mat::zeros(1, 3, CV_16S);
  cv::Mat mag = cv::Mat::zeros(1, 3, CV_32F);
  gx.at<short>(0, 1) = 40;
  gy.at<short>(0, 2) = -20;
  mag.at<float>(0, 1) = 40;
  mag.at<float>(0, 2) = 20;

  const cv::Mat arrows = lsfm::gradient_arrows(gx, gy, mag, 1, 10, true);

  ASSERT_EQ(arrows.type(), CV_32F);
  ASSERT_EQ(arrows.rows, 2);
  ASSERT_EQ(arrows.cols, 4);
  expect_arrow(arrows, 0, {0.5F, 0.0F, 1.5F, 0.0F});
  expect_arrow(arrows, 1, {2.0F, 0.25F, 2.0F, -0.25F});
}

TEST(GradientArrowsTest, ABlockAveragesThePixelsItHas) {
  // 3 x 3 pixels in blocks of 2: the right and the lower blocks are cut by the border
  const cv::Mat gx = (cv::Mat_<int>(3, 3) << 2, 4, 6, 6, 8, 6, 1, 3, 5);
  const cv::Mat gy = cv::Mat::zeros(3, 3, CV_32S);
  const cv::Mat mag = gx.clone();

  const cv::Mat arrows = lsfm::gradient_arrows(gx, gy, mag, 2, 0, true);

  ASSERT_EQ(arrows.rows, 4);
  // means 5, 6, 2, 5, each half a length of that over 6 around the center of the block's pixels
  expect_arrow(arrows, 0, {0.5F - 5.0F / 6, 0.5F, 0.5F + 5.0F / 6, 0.5F});
  expect_arrow(arrows, 1, {1.0F, 0.5F, 3.0F, 0.5F});
  expect_arrow(arrows, 2, {0.5F - 2.0F / 6, 2.0F, 0.5F + 2.0F / 6, 2.0F});
  expect_arrow(arrows, 3, {2.0F - 5.0F / 6, 2.0F, 2.0F + 5.0F / 6, 2.0F});
}

TEST(GradientArrowsTest, TheMeanMagnitudeMustBeAboveTheThreshold) {
  const cv::Mat gx(2, 4, CV_32F, cv::Scalar(3));
  const cv::Mat gy(2, 4, CV_32F, cv::Scalar(4));
  cv::Mat mag(2, 4, CV_32F, cv::Scalar(5));
  mag.colRange(0, 2).setTo(10);

  EXPECT_EQ(lsfm::gradient_arrows(gx, gy, mag, 2, 5, true).rows, 1);
  EXPECT_EQ(lsfm::gradient_arrows(gx, gy, mag, 2, 4.9, true).rows, 2);
  EXPECT_EQ(lsfm::gradient_arrows(gx, gy, mag, 2, 10, true).rows, 0);
}

TEST(GradientArrowsTest, ABlockWithoutAFiniteGradientHasNoArrow) {
  const cv::Mat gx = (cv::Mat_<float>(1, 2) << std::numeric_limits<float>::infinity(), 3);
  const cv::Mat gy = cv::Mat::zeros(1, 2, CV_32F);
  const cv::Mat mag(1, 2, CV_32F, cv::Scalar(50));

  const cv::Mat arrows = lsfm::gradient_arrows(gx, gy, mag, 1, 10, true);

  ASSERT_EQ(arrows.rows, 1);
  expect_arrow(arrows, 0, {0.5F, 0.0F, 1.5F, 0.0F});
}

TEST(GradientArrowsTest, AGradientThatCancelsOutHasNoArrow) {
  const cv::Mat gx = (cv::Mat_<double>(1, 2) << 50, -50);
  const cv::Mat gy = cv::Mat::zeros(1, 2, CV_64F);
  const cv::Mat mag(1, 2, CV_64F, cv::Scalar(50));

  const cv::Mat arrows = lsfm::gradient_arrows(gx, gy, mag, 2, 10, true);

  EXPECT_EQ(arrows.rows, 0);
  EXPECT_EQ(arrows.cols, 4);
  EXPECT_EQ(arrows.type(), CV_32F);
}

TEST(GradientArrowsTest, WithoutScalingAnArrowIsAsLongAsTheBlockIsWide) {
  const cv::Mat gx = (cv::Mat_<float>(2, 4) << 3, 3, 0, 0, 3, 3, 0, 0);
  const cv::Mat gy = (cv::Mat_<float>(2, 4) << 4, 4, -1, -1, 4, 4, -1, -1);
  const cv::Mat mag(2, 4, CV_32F, cv::Scalar(20));

  const cv::Mat arrows = lsfm::gradient_arrows(gx, gy, mag, 2, 10, false);

  ASSERT_EQ(arrows.rows, 2);
  expect_arrow(arrows, 0, {-0.1F, -0.3F, 1.1F, 1.3F});
  expect_arrow(arrows, 1, {2.5F, 1.5F, 2.5F, -0.5F});
}

TEST(GradientArrowsTest, TheScaleIsThatOfAllBlocksKeptOrNot) {
  const cv::Mat gx = (cv::Mat_<float>(1, 2) << 100, 50);
  const cv::Mat gy = cv::Mat::zeros(1, 2, CV_32F);
  const cv::Mat mag = (cv::Mat_<float>(1, 2) << 0, 50);

  const cv::Mat arrows = lsfm::gradient_arrows(gx, gy, mag, 1, 10, true);

  ASSERT_EQ(arrows.rows, 1);
  expect_arrow(arrows, 0, {0.75F, 0.0F, 1.25F, 0.0F});
}

TEST(GradientArrowsTest, ACellLargerThanTheImageIsOneBlock) {
  const cv::Mat gx(3, 5, CV_16S, cv::Scalar(2));
  const cv::Mat mag(3, 5, CV_16S, cv::Scalar(2));

  const cv::Mat arrows = lsfm::gradient_arrows(gx, gx, mag, 100, 0, false);

  ASSERT_EQ(arrows.rows, 1);
  const float half = 50.0F / std::sqrt(2.0F);
  expect_arrow(arrows, 0, {2 - half, 1 - half, 2 + half, 1 + half});
}

TEST(GradientArrowsTest, RejectsImagesThatDoNotFit) {
  const cv::Mat a = cv::Mat::zeros(4, 4, CV_32F);
  EXPECT_THROW(lsfm::gradient_arrows(a, a, a, 0, 10, true), std::invalid_argument);
  EXPECT_THROW(lsfm::gradient_arrows(a, cv::Mat::zeros(4, 5, CV_32F), a, 1, 10, true), std::invalid_argument);
  EXPECT_THROW(lsfm::gradient_arrows(a, a, cv::Mat::zeros(5, 4, CV_32F), 1, 10, true), std::invalid_argument);
  EXPECT_THROW(lsfm::gradient_arrows(cv::Mat::zeros(4, 4, CV_8U), a, a, 1, 10, true), std::invalid_argument);
  EXPECT_THROW(lsfm::gradient_arrows(a, cv::Mat::zeros(4, 4, CV_32FC3), a, 1, 10, true), std::invalid_argument);
}

TEST(AngleArrowsTest, AnArrowRunsAlongTheAngleScaledByTheLargestWeight) {
  const float quarter = static_cast<float>(CV_PI / 2);
  const cv::Mat angle = (cv::Mat_<float>(1, 3) << 0, quarter, 0);
  const cv::Mat weight = (cv::Mat_<float>(1, 3) << 40, 20, 5);

  const cv::Mat arrows = lsfm::angle_arrows(angle, weight, 1, 10, true);

  ASSERT_EQ(arrows.rows, 2);
  expect_arrow(arrows, 0, {-0.5F, 0.0F, 0.5F, 0.0F});
  const cv::Vec4f down = arrow(arrows, 1);
  EXPECT_NEAR(down[0], 1.0F, 1e-6F);
  EXPECT_NEAR(down[1], -0.25F, 1e-6F);
  EXPECT_NEAR(down[3], 0.25F, 1e-6F);
}

TEST(AngleArrowsTest, AnglesOnBothSidesOfAFullTurnDoNotCancel) {
  const double near = CV_PI - 0.1;
  const cv::Mat angle = (cv::Mat_<double>(1, 2) << near, -near);
  const cv::Mat weight(1, 2, CV_32F, cv::Scalar(3));

  const cv::Mat arrows = lsfm::angle_arrows(angle, weight, 2, 0, false);

  ASSERT_EQ(arrows.rows, 1);
  const cv::Vec4f left = arrow(arrows, 0);
  EXPECT_NEAR(left[0], 1.5F, 1e-5F);
  EXPECT_NEAR(left[2], -0.5F, 1e-5F);
  EXPECT_NEAR(left[1], 0.0F, 1e-5F);
}

TEST(AngleArrowsTest, AnglesThatCancelAndWeightlessBlocksHaveNoArrow) {
  const cv::Mat angle = (cv::Mat_<float>(1, 4) << 0, static_cast<float>(CV_PI), 1, 1);
  const cv::Mat weight = (cv::Mat_<float>(1, 4) << 8, 8, 0, 0);

  EXPECT_EQ(lsfm::angle_arrows(angle, weight, 2, -1, true).rows, 0);
}

TEST(AngleArrowsTest, RejectsImagesThatDoNotFit) {
  const cv::Mat a = cv::Mat::zeros(4, 4, CV_32F);
  EXPECT_THROW(lsfm::angle_arrows(a, a, 0, 10, true), std::invalid_argument);
  EXPECT_THROW(lsfm::angle_arrows(a, cv::Mat::zeros(4, 5, CV_32F), 1, 10, true), std::invalid_argument);
  EXPECT_THROW(lsfm::angle_arrows(cv::Mat::zeros(4, 4, CV_16S), a, 1, 10, true), std::invalid_argument);
  EXPECT_THROW(lsfm::angle_arrows(a, cv::Mat::zeros(4, 4, CV_8U), 1, 10, true), std::invalid_argument);
}

}  // namespace
