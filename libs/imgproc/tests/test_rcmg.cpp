//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_rcmg.cpp
/// @brief Unit tests for RCMG filtering.

#include <imgproc/rcmg.hpp>

#include <gtest/gtest.h>

static cv::Mat makeColorStep(int rows = 12, int cols = 12) {
  cv::Mat img(rows, cols, CV_8UC3, cv::Scalar(0, 0, 0));
  // left half blue, right half red
  img.colRange(cols / 2, cols).setTo(cv::Scalar(0, 0, 255));
  img.colRange(0, cols / 2).setTo(cv::Scalar(255, 0, 0));
  return img;
}

TEST(RCMGTest, Smoke) {
  using RCMG = lsfm::RCMGradient<uchar, 3, short, int, float>;
  RCMG rcmg(3, 0);  // mask 3x3, no rejection
  auto img = makeColorStep();
  cv::Mat gx, gy, mag, dir;
  rcmg.process(img, gx, gy, mag, dir);
  ASSERT_EQ(gx.type(), CV_16S);
  ASSERT_EQ(gy.type(), CV_16S);
  ASSERT_EQ(mag.type(), CV_32S);
  ASSERT_EQ(dir.type(), CV_32F);

  // energy along the step should be non-zero
  // Convert to double to avoid overflow in sum computation
  int stepCol = mag.cols / 2;
  cv::Mat magDouble;
  mag.convertTo(magDouble, CV_64F);
  cv::Scalar s = cv::sum(cv::abs(magDouble.col(stepCol)) + cv::abs(magDouble.col(stepCol - 1)));
  EXPECT_GT(s[0], 0.0);

  auto gr = rcmg.gradientRange();
  EXPECT_GT(gr.upper, 0);
  auto mr = rcmg.magnitudeRange();
  EXPECT_GT(mr.upper, 0);
}

// The second run writes into images of the size it already has. Without clearing them, the margin keeps what is there.
template <class RCMG>
static void expectMarginOfZeros(const cv::Mat& img, int mask) {
  RCMG rcmg(mask);
  rcmg.process(img);
  rcmg.magnitude().setTo(77);
  rcmg.gx().setTo(77);
  rcmg.gy().setTo(77);
  cv::Mat gx, gy, mag, dir;
  rcmg.process(img, gx, gy, mag, dir);

  const int half = (mask - 1) / 2;
  const cv::Rect inside(half, half, img.cols - 2 * half, img.rows - 2 * half - 1);
  EXPECT_GT(cv::countNonZero(mag(inside)), 0);
  for (const cv::Mat& result : {gx, gy, mag, dir}) {
    cv::Mat margin = result.clone();
    margin(inside).setTo(0);
    EXPECT_EQ(cv::countNonZero(margin), 0) << "mask " << mask;
  }
}

TEST(RCMGTest, MarginIsZero) {
  const cv::Mat color = makeColorStep(20, 24);
  cv::Mat gray(20, 24, CV_8U, cv::Scalar(10));
  gray.colRange(12, 24).setTo(200);
  for (const int mask : {3, 5, 7}) {
    expectMarginOfZeros<lsfm::RCMGradient<uchar, 3, short, int, float>>(color, mask);
    expectMarginOfZeros<lsfm::RCMGradient<uchar, 1, short, int, float>>(gray, mask);
  }
}
