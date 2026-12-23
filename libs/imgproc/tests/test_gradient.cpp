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
#include <limits>
#include <string>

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

namespace {

/// A derivative whose response to a full step exceeds short: 51000 across an edge and 25500 along it.
template <class IT, class GT>
struct WideDerivative : lsfm::ValueManager {
  void process(const cv::Mat& img, cv::Mat& gx, cv::Mat& gy) const {
    cv::Sobel(img, gx, cv::DataType<GT>::type, 1, 0, 3, 50);
    cv::Sobel(img, gy, cv::DataType<GT>::type, 0, 1, 3, 50);
  }
  lsfm::DerivativeMax<GT> max() const { return {200, 150, 100}; }
  std::string name() const { return "wide"; }
};

/// The largest value of a full step across the columns.
template <class GRAD>
double largest_gx(GRAD& grad) {
  cv::Mat step(70, 80, CV_8U, cv::Scalar(0));
  step.colRange(40, step.cols).setTo(255);
  grad.process(step);
  double largest = 0;
  cv::minMaxLoc(grad.gx(), nullptr, &largest);
  return largest;
}

}  // namespace

TEST(GradientTest, RangesDoNotWrap) {
  constexpr int kLimit = std::numeric_limits<short>::max();
  {
    lsfm::DerivativeGradient<uchar, short, int, float, WideDerivative, lsfm::QuadraticMagnitude> grad;
    EXPECT_EQ(grad.gradientRange().upper, kLimit);
    EXPECT_EQ(grad.gradientRange().lower, -kLimit);
    EXPECT_EQ(grad.magnitudeRange().upper, kLimit * kLimit + 25500 * 25500);
    EXPECT_EQ(largest_gx(grad), kLimit);
  }
  {
    const lsfm::DerivativeGradient<uchar, short, float, float, WideDerivative, lsfm::Magnitude> grad;
    EXPECT_FLOAT_EQ(grad.magnitudeRange().upper, std::sqrt(static_cast<float>(kLimit * kLimit + 25500 * 25500)));
  }
  {
    // a diagonal edge, with 38250 cut off in both directions
    const lsfm::DerivativeGradient<uchar, short, int, float, WideDerivative, lsfm::AbsoluteMagnitude> grad;
    EXPECT_EQ(grad.magnitudeRange().upper, 2 * kLimit);
  }
}

TEST(GradientTest, SobelRangeIsTheLargestResponse) {
  lsfm::DerivativeGradient<uchar, short, int, float, lsfm::SobelDerivative, lsfm::QuadraticMagnitude> grad;
  for (int taps = 3; taps <= 31; taps += 2) {
    SCOPED_TRACE(taps);
    grad.value("grad_kernel_size", taps);
    const int upper = grad.gradientRange().upper;
    EXPECT_EQ(upper, taps == 3 ? 1020 : (taps == 5 ? 12240 : 32640));
    EXPECT_EQ(largest_gx(grad), upper);
    const int along = 255 * grad.derivativeMax().max_3rd;
    EXPECT_EQ(grad.magnitudeRange().upper, upper * upper + along * along);
  }
}
