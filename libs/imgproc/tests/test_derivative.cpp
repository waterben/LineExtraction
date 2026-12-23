//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_derivative.cpp
/// @brief Unit tests for derivative operators.

#include <imgproc/derivative.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using lsfm::ColorSobelDerivative;
using lsfm::GaussianDerivative;
using lsfm::PrewittDerivative;
using lsfm::RobertsDerivative;
using lsfm::ScharrDerivative;
using lsfm::SobelDerivative;

static cv::Mat makeRamp3x3() {
  // 3x3 ramp image
  return (cv::Mat_<uchar>(3, 3) << 10, 20, 30, 40, 50, 60, 70, 80, 90);
}

static cv::Mat makeStep() {
  // Vertical step: left half 0, right half 255
  cv::Mat img(7, 8, CV_8U, cv::Scalar(0));
  img.colRange(img.cols / 2, img.cols).setTo(255);
  return img;
}

TEST(DerivativeTest, RobertsProcess) {
  RobertsDerivative<uchar, short> rob;
  cv::Mat gx, gy;
  rob.process(makeStep(), gx, gy);
  ASSERT_EQ(gx.type(), CV_16S);
  ASSERT_EQ(gy.type(), CV_16S);
  // x-gradient along step column should have non-zero energy
  int stepCol = gx.cols / 2;
  cv::Mat m =
      cv::abs(gx.col(stepCol)) + cv::abs(gy.col(stepCol)) + cv::abs(gx.col(stepCol - 1)) + cv::abs(gy.col(stepCol - 1));
  cv::Scalar s = cv::sum(m);
  EXPECT_GT(s[0], 0.0);
}

TEST(DerivativeTest, PrewittProcess) {
  PrewittDerivative<uchar, short> prew;
  cv::Mat gx, gy;
  prew.process(makeStep(), gx, gy);
  ASSERT_EQ(gx.type(), CV_16S);
  ASSERT_EQ(gy.type(), CV_16S);
  int stepCol2 = gx.cols / 2;
  cv::Scalar s2 = cv::sum(cv::abs(gx.col(stepCol2)));
  EXPECT_GT(s2[0], 0.0);
}

TEST(DerivativeTest, SobelProcessAndKernelSize) {
  SobelDerivative<uchar, short> sobel(2);  // even will be corrected
  EXPECT_EQ(sobel.kernelSize(), 3);

  cv::Mat gx, gy;
  sobel.process(makeRamp3x3(), gx, gy);
  ASSERT_EQ(gx.type(), CV_16S);
  ASSERT_EQ(gy.type(), CV_16S);
  ASSERT_EQ(gx.size(), gy.size());
  // central pixel should have some gradient
  EXPECT_NE(gx.at<short>(1, 1), 0);
  EXPECT_NE(gy.at<short>(1, 1), 0);
}

TEST(DerivativeTest, LargeSobelDoesNotSaturate) {
  // steps of every contrast in several directions, and noise
  cv::Mat img(80, 90, CV_8U);
  cv::RNG rng(7);
  rng.fill(img, cv::RNG::UNIFORM, 0, 256);
  img.rowRange(0, 40).setTo(0);
  img(cv::Rect(45, 0, 45, 40)).setTo(255);
  cv::circle(img, {22, 20}, 12, 255, cv::FILLED);
  cv::circle(img, {67, 20}, 12, 200, cv::FILLED);

  for (int taps = 3; taps <= 31; taps += 2) {
    SCOPED_TRACE(taps);
    const SobelDerivative<uchar, short> sobel(taps);
    const lsfm::DerivativeMax<short> max = sobel.max();
    cv::Mat gx, gy;
    sobel.process(img, gx, gy);
    ASSERT_EQ(gx.type(), CV_16S);
    ASSERT_EQ(gy.type(), CV_16S);

    cv::Mat kx, ky, expected_x, expected_y;
    cv::getDerivKernels(kx, ky, 1, 0, taps, false, CV_64F);
    // the response to a step of one gray value
    const double response = cv::sum(ky)[0] * cv::sum(kx.rowRange(taps / 2 + 1, taps))[0];
    const double scale = taps < 7 ? 1 : 128 / response;
    cv::sepFilter2D(img, expected_x, CV_64F, kx, ky * scale, {-1, -1}, 0, cv::BORDER_REFLECT_101);
    cv::sepFilter2D(img, expected_y, CV_64F, ky * scale, kx, {-1, -1}, 0, cv::BORDER_REFLECT_101);
    // half a unit of rounding, and the error of a filter that computes in float
    const double tolerance = taps < 7 ? 0 : 0.52;
    cv::Mat gx64, gy64;
    gx.convertTo(gx64, CV_64F);
    gy.convertTo(gy64, CV_64F);
    EXPECT_LE(cv::norm(gx64, expected_x, cv::NORM_INF), tolerance);
    EXPECT_LE(cv::norm(gy64, expected_y, cv::NORM_INF), tolerance);

    EXPECT_EQ(max.max_1st, taps == 3 ? 4 : (taps == 5 ? 48 : 128));
    EXPECT_NEAR(max.max_3rd, ky.at<double>(taps / 2) * response / cv::sum(ky)[0] * scale, 0.5);

    // the largest value is the response to the largest step
    cv::Mat step(70, 80, CV_8U, cv::Scalar(0));
    step.colRange(40, step.cols).setTo(255);
    sobel.process(step, gx, gy);
    double largest = 0;
    cv::minMaxLoc(gx, nullptr, &largest);
    EXPECT_EQ(largest, 255 * max.max_1st);
    EXPECT_EQ(cv::countNonZero(gy), 0);
  }
}

TEST(DerivativeTest, SobelScalesNoOtherType) {
  // a step of one gray value, which a kernel of 7 taps answers with 640
  const cv::Mat step = makeStep() / 255;
  cv::Mat gx, gy;
  const SobelDerivative<uchar, float> to_float(7);
  to_float.process(step, gx, gy);
  EXPECT_EQ(gx.at<float>(3, 4), 640.F);
  EXPECT_EQ(to_float.max().max_1st, 640.F);
  EXPECT_EQ(to_float.max().max_3rd, 200.F);

  cv::Mat wide;
  step.convertTo(wide, CV_16U);
  const SobelDerivative<ushort, short> from_wide(7);
  from_wide.process(wide, gx, gy);
  EXPECT_EQ(gx.at<short>(3, 4), 640);
  EXPECT_EQ(from_wide.max().max_1st, 640);
}

// Two colors of the same gray value, on either side of a vertical edge.
static cv::Mat makeColorStep() {
  cv::Mat img(8, 8, CV_8UC3, cv::Scalar(100, 100, 100));
  img.colRange(4, 8).setTo(cv::Scalar(100, 60, 178));
  return img;
}

TEST(DerivativeTest, ColorSobelOfEqualChannelsIsSobel) {
  cv::Mat gray(31, 29, CV_8U), color, gx, gy, cx, cy;
  cv::RNG rng(3);
  rng.fill(gray, cv::RNG::UNIFORM, 0, 256);
  cv::merge(std::vector<cv::Mat>{gray, gray, gray}, color);
  const SobelDerivative<uchar, short> sobel(5);
  const ColorSobelDerivative<uchar, short> color_sobel(5);
  sobel.process(gray, gx, gy);
  color_sobel.process(color, cx, cy);
  ASSERT_EQ(cx.type(), CV_16S);
  EXPECT_EQ(cv::norm(gx, cx, cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(gy, cy, cv::NORM_INF), 0.0);
  color_sobel.process(gray, cx, cy);
  EXPECT_EQ(cv::norm(gx, cx, cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(gy, cy, cv::NORM_INF), 0.0);
}

TEST(DerivativeTest, ColorSobelSeesAnEdgeWithoutGrayContrast) {
  const cv::Mat color = makeColorStep();
  cv::Mat gray, gx, gy;
  cv::cvtColor(color, gray, cv::COLOR_BGR2GRAY);
  SobelDerivative<uchar, short>().process(gray, gx, gy);
  EXPECT_EQ(cv::norm(gx, cv::NORM_INF), 0.0);

  ColorSobelDerivative<uchar, short>().process(color, gx, gy);
  // Green falls by 40, red rises by 78: the root mean square over three
  // channels, times the operator's weight of 4, with the sign of red.
  const double expected = 4 * std::sqrt((40.0 * 40.0 + 78.0 * 78.0) / 3.0);
  EXPECT_NEAR(gx.at<short>(4, 3), expected, 0.5);
  EXPECT_NEAR(gx.at<short>(4, 4), expected, 0.5);
  EXPECT_EQ(cv::norm(gy, cv::NORM_INF), 0.0);

  // The same edge, horizontal: only the other derivative answers.
  ColorSobelDerivative<uchar, short>().process(color.t(), gx, gy);
  EXPECT_NEAR(gy.at<short>(4, 4), expected, 0.5);
  EXPECT_EQ(cv::norm(gx, cv::NORM_INF), 0.0);
}

TEST(DerivativeTest, ColorSobelWhereNoDirectionChangesMost) {
  // Blue rises to the right and green, as fast, downwards.
  cv::Mat color(9, 9, CV_8UC3), gx, gy;
  for (int row = 0; row != color.rows; ++row)
    for (int col = 0; col != color.cols; ++col)
      color.at<cv::Vec3b>(row, col) = {static_cast<uchar>(10 * col), static_cast<uchar>(10 * row), 50};
  ColorSobelDerivative<uchar, short>().process(color, gx, gy);
  // Each channel's derivative is 80, one channel in three along any direction.
  EXPECT_NEAR(std::hypot(gx.at<short>(4, 4), gy.at<short>(4, 4)), 80 / std::sqrt(3.0), 1.0);
}

TEST(DerivativeTest, ColorSobelStaysInTheRangeOfSobel) {
  cv::Mat color(64, 64, CV_8UC3), gx, gy;
  cv::RNG rng(5);
  rng.fill(color, cv::RNG::UNIFORM, 0, 2);
  color *= 255;
  const ColorSobelDerivative<uchar, float> derivative;
  derivative.process(color, gx, gy);
  const double most = 255.0 * derivative.max().max_1st;
  EXPECT_LE(cv::norm(gx, cv::NORM_INF), most);
  EXPECT_LE(cv::norm(gy, cv::NORM_INF), most);

  // A pixel whose channels change in different directions: the length is at
  // most the strongest channel's, and at least the mean over the channels
  // allows for the best single direction.
  std::vector<cv::Mat> channels;
  cv::split(color, channels);
  cv::Mat strongest(color.size(), CV_32F, cv::Scalar(0));
  for (const cv::Mat& channel : channels) {
    cv::Mat x, y, length;
    SobelDerivative<uchar, float>().process(channel, x, y);
    cv::magnitude(x, y, length);
    strongest = cv::max(strongest, length);
  }
  cv::Mat length;
  cv::magnitude(gx, gy, length);
  // Counting the pixels that hold, so that a NaN fails.
  const int pixels = static_cast<int>(length.total());
  EXPECT_EQ(cv::countNonZero(length <= strongest + 0.01), pixels);
  EXPECT_EQ(cv::countNonZero(length >= strongest / std::sqrt(3.0) - 0.01), pixels);
  EXPECT_EQ(derivative.name(), "color_sobel");
}

TEST(DerivativeTest, ScharrProcess) {
  ScharrDerivative<uchar, short> scharr;
  cv::Mat gx, gy;
  scharr.process(makeRamp3x3(), gx, gy);
  ASSERT_EQ(gx.type(), CV_16S);
  ASSERT_EQ(gy.type(), CV_16S);
}

TEST(DerivativeTest, GaussianDerivativeParams) {
  GaussianDerivative<uchar, float> gauss(5, 3.0, 1.0);
  EXPECT_EQ(gauss.kernelSize(), 5);
  EXPECT_NEAR(gauss.range(), 3.0, 1e-9);
  EXPECT_NEAR(gauss.scale(), 1.0, 1e-9);

  // Changing parameters should not throw and should update
  gauss.kernelSize(6);
  EXPECT_EQ(gauss.kernelSize(), 7);
  gauss.range(2.0);
  EXPECT_NEAR(gauss.range(), 2.0, 1e-9);
  gauss.scale(2.0);
  EXPECT_NEAR(gauss.scale(), 2.0, 1e-9);
}

TEST(DerivativeTest, GaussianProcessOnStep) {
  GaussianDerivative<uchar, float> gauss(5, 3.0, 1.0);
  cv::Mat gx, gy;
  gauss.process(makeStep(), gx, gy);
  ASSERT_EQ(gx.type(), CV_32F);
  ASSERT_EQ(gy.type(), CV_32F);
  int stepCol3 = gx.cols / 2;
  cv::Mat m3 = cv::abs(gx.col(stepCol3)) + cv::abs(gy.col(stepCol3)) + cv::abs(gx.col(stepCol3 - 1)) +
               cv::abs(gy.col(stepCol3 - 1));
  cv::Scalar s3 = cv::sum(m3);
  EXPECT_GT(s3[0], 0.0);
}

namespace {

/// @brief Apply the exposed kernels the way `process` documents and compare.
template <class D>
void expectKernelsReproduce(const D& derivative) {
  cv::Mat img(24, 31, CV_8U);
  cv::randu(img, 0, 256);
  cv::Mat gx, gy;
  derivative.process(img, gx, gy);

  cv::Mat kx = derivative.derivativeKernel();
  cv::Mat ky = derivative.smoothingKernel();
  cv::Mat ex, ey;
  cv::sepFilter2D(img, ex, gx.type(), kx, ky, cv::Point(-1, -1), 0, cv::BORDER_REFLECT_101);
  cv::sepFilter2D(img, ey, gy.type(), ky, kx, cv::Point(-1, -1), 0, cv::BORDER_REFLECT_101);
  EXPECT_EQ(cv::countNonZero(gx != ex), 0);
  EXPECT_EQ(cv::countNonZero(gy != ey), 0);
  EXPECT_EQ(kx.total(), ky.total());
}

}  // namespace

TEST(DerivativeTest, KernelAccessorsReproduceSobel) {
  expectKernelsReproduce(SobelDerivative<uchar, short>(5));
  const SobelDerivative<uchar, short> sobel3(3);
  EXPECT_EQ(sobel3.derivativeKernel().total(), 3U);
}

TEST(DerivativeTest, KernelAccessorsReproduceScharr) { expectKernelsReproduce(ScharrDerivative<uchar, short>()); }

TEST(DerivativeTest, KernelAccessorsReproduceGaussian) {
  expectKernelsReproduce(GaussianDerivative<uchar, short>(7, 3.0, 100.0));
  expectKernelsReproduce(GaussianDerivative<uchar, float>(5, 3.0, 1.0));
}
