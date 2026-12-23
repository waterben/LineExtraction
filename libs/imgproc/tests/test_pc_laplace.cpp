//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_pc_laplace.cpp
/// @brief Unit tests for phase congruency Laplace variants.

#include <imgproc/pc_sqf.hpp>

#include <gtest/gtest.h>

static cv::Mat makeSin(int rows = 32, int cols = 32, double period = 8.0) {
  cv::Mat img(rows, cols, CV_8U);
  for (int r = 0; r < rows; ++r)
    for (int c = 0; c < cols; ++c) {
      double v = 128.0 + 127.0 * std::sin(2.0 * CV_PI * r / period);
      img.at<uchar>(r, c) = static_cast<uchar>(std::clamp(v, 0.0, 255.0));
    }
  return img;
}

TEST(PCLSqfTest, Smoke) {
  using PCL = lsfm::PCLSqf<uchar, float>;
  PCL pcl(1.0f, 2.0f, 1.0f);
  auto img = makeSin();
  pcl.process(img);
  cv::Mat lx, ly;
  pcl.pcLaplace(lx, ly);
  ASSERT_FALSE(lx.empty());
  ASSERT_FALSE(ly.empty());
  EXPECT_EQ(lx.type(), CV_32F);
  EXPECT_EQ(ly.type(), CV_32F);
  auto mag = pcl.pclMag();
  ASSERT_FALSE(mag.empty());
  EXPECT_EQ(mag.type(), CV_32F);
  auto rr = pcl.pcLaplaceRange();
  EXPECT_GE(rr.upper, rr.lower);
  double vmin1, vmax1;
  cv::minMaxIdx(mag, &vmin1, &vmax1);
  EXPECT_GT(vmax1, 0.0);
}

TEST(PCLSqTest, Smoke) {
  using PCL = lsfm::PCLSq<uchar, float, float>;
  PCL pcl(1.0f, 2.0f, 1, 1.0f);  // scale, muls, k, spacing
  auto img = makeSin();
  pcl.process(img);
  cv::Mat lx, ly;
  pcl.pcLaplace(lx, ly);
  ASSERT_FALSE(lx.empty());
  ASSERT_FALSE(ly.empty());
  EXPECT_EQ(lx.type(), CV_32F);
  EXPECT_EQ(ly.type(), CV_32F);
  auto mag = pcl.pclMag();
  ASSERT_FALSE(mag.empty());
  EXPECT_EQ(mag.type(), CV_32F);
  auto rr = pcl.pcLaplaceRange();
  EXPECT_GE(rr.upper, rr.lower);
  // Some parameterizations can yield near-zero maps; type/shape suffices as smoke
}

// The constructor already sizes the base filter for 128x128, so a first image of that size is no change of size.
TEST(PCLSqfTest, TakesAFirstImageOf128x128) {
  using PCL = lsfm::PCLSqf<uchar, float>;
  cv::Mat img(128, 128, CV_8U, cv::Scalar(20));
  img.colRange(64, 128).setTo(200);
  PCL fresh;
  fresh.process(img);

  PCL used;
  used.process(img(cv::Rect(0, 0, 32, 32)));
  used.process(img);
  EXPECT_EQ(cv::norm(fresh.pclMag(), used.pclMag(), cv::NORM_INF), 0.0);
  EXPECT_GT(cv::norm(fresh.pclMag(), cv::NORM_INF), 0.0);
}

namespace {

cv::Mat stepImage() {
  cv::Mat img(128, 128, CV_8U, cv::Scalar(20));
  img.colRange(64, 128).setTo(200);
  return img;
}

}  // namespace

// A setter measures the response of the new filter, which also rebuilds the filters that only the derived class has.
// The image has the size of that measurement, so the next process() rebuilds nothing.
TEST(PCLSqfTest, SetterRebuildsTheScaleDerivatives) {
  using PCL = lsfm::PCLSqf<uchar, float>;
  const cv::Mat img = stepImage();
  PCL fresh(2.0f, 3.0f);
  fresh.process(img);

  PCL changed(1.0f, 3.0f);
  changed.process(img);
  changed.value("grad_scale", 2.0f);
  changed.process(img);
  EXPECT_EQ(cv::norm(fresh.pclMag(), changed.pclMag(), cv::NORM_INF), 0.0);
  EXPECT_GT(cv::norm(fresh.pclMag(), cv::NORM_INF), 0.0);
}

TEST(PCLSqTest, SetterRebuildsTheScaleDerivativesAndDropsTheResult) {
  using PCL = lsfm::PCLSq<uchar, float, float>;
  const cv::Mat img = stepImage();
  PCL fresh(2.0f, 3.0f);
  fresh.process(img);

  PCL changed(1.0f, 3.0f);
  changed.process(img);
  const cv::Mat before = changed.pclMag().clone();
  changed.value("grad_scale", 2.0f);
  // the measurement of the setter took the place of the image, so the result of the image is gone
  EXPECT_NE(changed.pclMag().size(), before.size());
  changed.process(img);
  EXPECT_EQ(cv::norm(fresh.pclMag(), changed.pclMag(), cv::NORM_INF), 0.0);
  EXPECT_GT(cv::norm(fresh.pclMag(), before, cv::NORM_INF), 0.0);
}
