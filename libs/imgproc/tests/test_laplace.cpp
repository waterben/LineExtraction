//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_laplace.cpp
/// @brief Unit tests for Laplace filtering.

#include <imgproc/laplace.hpp>

#include <gtest/gtest.h>

static cv::Mat makeDot(int rows = 5, int cols = 5) {
  cv::Mat img = cv::Mat::zeros(rows, cols, CV_8U);
  img.at<uchar>(rows / 2, cols / 2) = 255;
  return img;
}

TEST(LaplaceTest, LaplaceSimple) {
  lsfm::LaplaceSimple<uchar, short> lap;
  auto img = makeDot();
  lap.process(img);
  cv::Mat L = lap.laplace();
  ASSERT_EQ(L.type(), CV_16S);
  // center should be negative large, neighbors positive
  short c = L.at<short>(2, 2);
  EXPECT_LT(c, 0);
  EXPECT_GT(L.at<short>(2, 1), 0);
  auto r = lap.laplaceRange();
  EXPECT_GT(r.upper, 0);
  EXPECT_LT(r.lower, 0);
}

TEST(LaplaceTest, LaplaceCV) {
  lsfm::LaplaceCV<uchar, short> lap(3);
  auto img = makeDot();
  lap.process(img);
  auto L = lap.laplace();
  ASSERT_EQ(L.type(), CV_16S);
  auto r = lap.laplaceRange();
  EXPECT_GT(r.upper, 0);
  EXPECT_LT(r.lower, 0);
}

TEST(LaplaceTest, LoGKernelAndRange) {
  lsfm::LoG<uchar, float> log(5, 1.0, 1.0);
  cv::Mat k = log.kernel();
  ASSERT_EQ(k.rows, 5);
  ASSERT_EQ(k.cols, 5);
  // Kernel should sum to ~0 after DC zero fix
  double s = cv::sum(k)[0];
  EXPECT_NEAR(s, 0.0, 1e-4);
  auto r = log.laplaceRange();
  EXPECT_LT(r.lower, 0.0f);
  EXPECT_GT(r.upper, 0.0f);
}

/// Expect the correlation with a filter's kernel to be the filter's response.
template <class LAPLACE>
static void expectKernelGivesResponse(LAPLACE& laplace) {
  cv::Mat img(41, 57, CV_8U);
  cv::RNG rng(3);
  rng.fill(img, cv::RNG::UNIFORM, 0, 256);
  laplace.process(img);
  cv::Mat kernel, expected;
  laplace.kernel().convertTo(kernel, CV_64F);
  EXPECT_EQ(kernel.rows, kernel.cols);
  // From a double image, because OpenCV may correlate an 8-bit one with a DFT, which rounds.
  cv::Mat img64;
  img.convertTo(img64, CV_64F);
  cv::Mat response(img.size(), CV_64F, cv::Scalar(0));
  const int reach = kernel.rows / 2;
  cv::Mat framed;
  cv::copyMakeBorder(img64, framed, reach, reach, reach, reach, cv::BORDER_REFLECT_101);
  for (int row = 0; row < img.rows; ++row) {
    for (int col = 0; col < img.cols; ++col) {
      response.at<double>(row, col) = framed(cv::Rect(col, row, kernel.cols, kernel.rows)).dot(kernel);
    }
  }
  response.convertTo(expected, CV_16S);
  EXPECT_EQ(cv::norm(laplace.laplace(), expected, cv::NORM_INF), 0.0) << laplace.name() << " " << kernel.rows;
}

TEST(LaplaceTest, KernelGivesTheResponse) {
  lsfm::LaplaceSimple<uchar, short> simple;
  expectKernelGivesResponse(simple);
  for (const int size : {1, 3, 5, 7, 9}) {
    lsfm::LaplaceCV<uchar, short> laplace(size);
    expectKernelGivesResponse(laplace);
  }
  for (const int size : {3, 5, 11}) {
    lsfm::LoG<uchar, short> log(size, 0.8, 50);
    expectKernelGivesResponse(log);
  }
}
