//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_magnitude.cpp
/// @brief Unit tests for magnitude computations.

#include <imgproc/derivative.hpp>
#include <imgproc/magnitude.hpp>

#include <gtest/gtest.h>

#include <limits>

using lsfm::AbsoluteMagnitude;
using lsfm::Magnitude;
using lsfm::QuadraticMagnitude;

TEST(MagnitudeTest, QuadraticScalar) {
  using QMag = QuadraticMagnitude<short, int>;
  EXPECT_EQ((QMag::single(3)), 9);
  EXPECT_EQ((QMag::process(3, 4)), 25);
}

TEST(MagnitudeTest, QuadraticMat) {
  cv::Mat gx = (cv::Mat_<short>(1, 3) << 3, 0, -1);
  cv::Mat gy = (cv::Mat_<short>(1, 3) << 4, 5, 2);
  cv::Mat q;
  QuadraticMagnitude<short, int>::process(gx, gy, q);
  ASSERT_EQ(q.type(), CV_32S);
  EXPECT_EQ(q.at<int>(0, 0), 25);
  EXPECT_EQ(q.at<int>(0, 1), 25);
  EXPECT_EQ(q.at<int>(0, 2), 5);
}

TEST(MagnitudeTest, L2Scalar) {
  using L2 = Magnitude<short, float>;
  EXPECT_FLOAT_EQ((L2::single(3)), 3.0f);
  EXPECT_FLOAT_EQ((L2::process(3, 4)), 5.0f);
}

TEST(MagnitudeTest, L2Mat) {
  cv::Mat gx = (cv::Mat_<short>(1, 2) << 3, 0);
  cv::Mat gy = (cv::Mat_<short>(1, 2) << 4, 5);
  cv::Mat m;
  Magnitude<short, float>::process(gx, gy, m);
  ASSERT_EQ(m.type(), CV_32F);
  EXPECT_NEAR((m.at<float>(0, 0)), 5.0f, 1e-6f);
  EXPECT_NEAR((m.at<float>(0, 1)), 5.0f, 1e-6f);
}

TEST(MagnitudeTest, L2MatInteger) {
  // an odd number of elements in a non-square image; 1.4 and 3.6 are cut to 1 and 3
  const cv::Mat gx = (cv::Mat_<short>(3, 5) << 3, -6, 5, 0, 1,  //
                      2, 8, -12, 0, -3,                         //
                      100, 1000, -32768, 32767, 7);
  const cv::Mat gy = (cv::Mat_<short>(3, 5) << 4, 8, -12, 0, 1,  //
                      3, -15, 5, -9, -4,                         //
                      100, 1000, -32768, 32767, -24);
  const cv::Mat expected = (cv::Mat_<int>(3, 5) << 5, 10, 13, 0, 1,  //
                            3, 17, 13, 9, 5,                         //
                            141, 1414, 46340, 46339, 25);

  cv::Mat m;
  Magnitude<short, int>::process(gx, gy, m);

  ASSERT_EQ(m.type(), CV_32S);
  ASSERT_EQ(m.size(), gx.size());
  for (int y = 0; y < m.rows; ++y) {
    for (int x = 0; x < m.cols; ++x) {
      SCOPED_TRACE(cv::Point(x, y));
      EXPECT_EQ(m.at<int>(y, x), expected.at<int>(y, x));
      EXPECT_EQ((Magnitude<short, int>::process(gx.at<short>(y, x), gy.at<short>(y, x))), expected.at<int>(y, x));
    }
  }
}

TEST(MagnitudeTest, QuadraticSaturates) {
  using QMag = QuadraticMagnitude<short, int>;
  constexpr short kLow = std::numeric_limits<short>::lowest();
  constexpr short kHigh = std::numeric_limits<short>::max();
  constexpr int kMax = std::numeric_limits<int>::max();

  EXPECT_EQ(QMag::process(kLow, kLow), kMax);
  EXPECT_EQ(QMag::process(kLow, kHigh), 2147418113);
  EXPECT_EQ(QMag::process(kHigh, kHigh), 2147352578);

  // longer than a vector register, so that the vectorized and the remaining elements both saturate
  cv::Mat gx(3, 7, CV_16S, cv::Scalar(kLow));
  cv::Mat gy(3, 7, CV_16S, cv::Scalar(kLow));
  gy.row(1).setTo(kHigh);
  gx.row(2).setTo(kHigh);
  gy.row(2).setTo(kHigh);

  cv::Mat q;
  QMag::process(gx, gy, q);

  ASSERT_EQ(q.type(), CV_32S);
  for (int x = 0; x < q.cols; ++x) {
    SCOPED_TRACE(x);
    EXPECT_EQ(q.at<int>(0, x), kMax);
    EXPECT_EQ(q.at<int>(1, x), 2147418113);
    EXPECT_EQ(q.at<int>(2, x), 2147352578);
  }
}

TEST(MagnitudeTest, L1Scalar) {
  using L1 = AbsoluteMagnitude<short, int>;
  EXPECT_EQ((L1::single(-3)), 3);
  EXPECT_EQ((L1::process(-3, 4)), 7);
}

TEST(MagnitudeTest, L1Mat) {
  cv::Mat gx = (cv::Mat_<short>(1, 3) << -3, 1, -2);
  cv::Mat gy = (cv::Mat_<short>(1, 3) << 4, -5, 2);
  cv::Mat a;
  AbsoluteMagnitude<short, int>::process(gx, gy, a);
  ASSERT_EQ(a.type(), CV_32S);
  EXPECT_EQ(a.at<int>(0, 0), 7);
  EXPECT_EQ(a.at<int>(0, 1), 6);
  EXPECT_EQ(a.at<int>(0, 2), 4);
}

TEST(MagnitudeTest, L1MatHoldsTheLargestSum) {
  constexpr short kLow = std::numeric_limits<short>::lowest();
  constexpr short kHigh = std::numeric_limits<short>::max();
  // parts of larger images, whose rows do not follow one another
  cv::Mat gx(5, 24, CV_16S, cv::Scalar(1));
  cv::Mat gy(5, 24, CV_16S, cv::Scalar(1));
  const cv::Rect part(3, 1, 19, 3);
  gx(part).setTo(kLow);
  gy(part).setTo(kLow);
  gx(part).row(1).setTo(kHigh);
  gy(part).row(2).setTo(-5);

  cv::Mat wide, real, narrow;
  AbsoluteMagnitude<short, int>::process(gx(part), gy(part), wide);
  AbsoluteMagnitude<short, float>::process(gx(part), gy(part), real);
  AbsoluteMagnitude<short, short>::process(gx(part), gy(part), narrow);
  ASSERT_EQ(wide.type(), CV_32S);
  ASSERT_EQ(real.type(), CV_32F);
  ASSERT_EQ(narrow.type(), CV_16S);
  ASSERT_EQ(wide.size(), part.size());
  const int expected[] = {65536, 65535, 32773};
  for (int y = 0; y < part.height; ++y) {
    for (int x = 0; x < part.width; ++x) {
      SCOPED_TRACE(cv::Point(x, y));
      EXPECT_EQ(wide.at<int>(y, x), expected[y]);
      EXPECT_EQ(real.at<float>(y, x), static_cast<float>(expected[y]));
      EXPECT_EQ(narrow.at<short>(y, x), kHigh);
    }
  }

  // the output may be one of the inputs
  cv::Mat first = gx(part).clone();
  cv::Mat second = gy(part).clone();
  AbsoluteMagnitude<short, int>::process(first, second, first);
  EXPECT_EQ(cv::norm(first, wide, cv::NORM_INF), 0);
  first = gx(part).clone();
  AbsoluteMagnitude<short, int>::process(first, second, second);
  EXPECT_EQ(cv::norm(second, wide, cv::NORM_INF), 0);
}

TEST(MagnitudeTest, L1MaxScalesWithTheIntensity) {
  // the largest sum of a kernel whose response is stronger along an axis, and of one that is stronger on a diagonal
  EXPECT_EQ((AbsoluteMagnitude<short, int>::max({10, 2, 4}, 100)), 1400);
  EXPECT_EQ((AbsoluteMagnitude<short, int>::max({10, 9, 4}, 100)), 1800);
  EXPECT_EQ((AbsoluteMagnitude<float, float>::max({10, 2, 4}, 100)), 1400.F);
}
