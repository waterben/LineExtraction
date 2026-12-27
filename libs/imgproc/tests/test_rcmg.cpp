//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_rcmg.cpp
/// @brief Unit tests for the robust color morphological gradient.

#include <imgproc/rcmg.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <tuple>
#include <utility>
#include <vector>

namespace {

cv::Mat makeColorStep(int rows = 12, int cols = 12) {
  cv::Mat img(rows, cols, CV_8UC3, cv::Scalar(0, 0, 0));
  // left half blue, right half red
  img.colRange(cols / 2, cols).setTo(cv::Scalar(0, 0, 255));
  img.colRange(0, cols / 2).setTo(cv::Scalar(255, 0, 0));
  return img;
}

cv::Mat makeNoise(int rows, int cols, int type, int levels) {
  cv::RNG rng(7);
  cv::Mat img(rows, cols, type);
  // few levels give many pairs with the same distance
  rng.fill(img, cv::RNG::UNIFORM, 0, levels);
  const int step = 255 / (levels - 1);
  return img * step;
}

struct Result {
  double mag = 0;
  int dx = 0;
  int dy = 0;
};

/// The operator as the paper defines it, for one window: compare all pairs, remove the furthest, repeat.
template <class V>
Result byDefinition(const cv::Mat_<V>& window, int rejection, int norm) {
  std::vector<cv::Point> left;
  for (int y = 0; y < window.rows; ++y)
    for (int x = 0; x < window.cols; ++x) left.emplace_back(x, y);

  for (int round = 0;; ++round) {
    double furthest = -1;
    std::size_t first = 0;
    std::size_t second = 0;
    for (std::size_t i = 0; i < left.size(); ++i) {
      for (std::size_t j = i + 1; j < left.size(); ++j) {
        const cv::Mat a = window(cv::Rect(left[i], cv::Size(1, 1)));
        const cv::Mat b = window(cv::Rect(left[j], cv::Size(1, 1)));
        const double dist = cv::norm(a, b, norm);
        if (dist > furthest) std::tie(furthest, first, second) = std::make_tuple(dist, i, j);
      }
    }
    if (round == rejection) {
      if (furthest <= 0) return {};
      cv::Point offset = left[second] - left[first];
      if (offset.x < 0 || (offset.x == 0 && offset.y < 0)) offset = -offset;
      return {furthest, offset.x, offset.y};
    }
    left.erase(left.begin() + static_cast<std::ptrdiff_t>(second));
    left.erase(left.begin() + static_cast<std::ptrdiff_t>(first));
  }
}

template <class RCMG, class V>
void expectDefinition(const cv::Mat& img, int mask, int rejection, int norm) {
  SCOPED_TRACE(testing::Message() << "mask " << mask << ", rejection " << rejection << ", norm " << norm);
  RCMG rcmg(mask, rejection, norm);
  cv::Mat gx, gy, mag;
  rcmg.process(img, gx, gy, mag);
  mag.convertTo(mag, CV_64F);
  gx.convertTo(gx, CV_64F);
  gy.convertTo(gy, CV_64F);

  const int before = (mask - 1) / 2;
  int wrong = 0;
  for (int y = 0; y < img.rows; ++y) {
    for (int x = 0; x < img.cols; ++x) {
      Result expected;
      const cv::Rect window(x - before, y - before, mask, mask);
      if ((window & cv::Rect(0, 0, img.cols, img.rows)) == window) {
        // the distance of single values does not depend on the norm
        const int used = img.channels() == 1 ? static_cast<int>(cv::NORM_L1) : norm;
        expected = byDefinition<V>(img(window), rejection, used);
      }
      // whole numbers cut the Euclidean distance
      const double tolerance = norm == cv::NORM_L2 ? 1 : 1e-6;
      const bool same = std::abs(mag.at<double>(y, x) - expected.mag) < tolerance &&
                        gx.at<double>(y, x) == expected.dx && gy.at<double>(y, x) == expected.dy;
      wrong += same ? 0 : 1;
    }
  }
  EXPECT_EQ(wrong, 0);
}

using Gray = lsfm::RCMGradient<uchar, 1, short, int, float>;
using Color = lsfm::RCMGradient<uchar, 3, short, int, float>;

}  // namespace

TEST(RCMGTest, Smoke) {
  Color rcmg(3, 0);  // mask 3x3, no rejection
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

TEST(RCMGTest, GrayFollowsDefinition) {
  for (const int levels : {4, 256}) {
    const cv::Mat img = makeNoise(14, 17, CV_8U, levels);
    for (const auto& [mask, rejection] : {std::pair{3, 0}, {3, 1}, {3, 3}, {4, 2}, {5, 3}})
      expectDefinition<Gray, uchar>(img, mask, rejection, cv::NORM_L2SQR);
  }
}

TEST(RCMGTest, ColorFollowsDefinition) {
  for (const int levels : {4, 256}) {
    const cv::Mat img = makeNoise(12, 13, CV_8UC3, levels);
    for (const int norm : {cv::NORM_L1, cv::NORM_L2, cv::NORM_L2SQR, cv::NORM_INF}) {
      expectDefinition<Color, cv::Vec3b>(img, 3, 1, norm);
      expectDefinition<Color, cv::Vec3b>(img, 4, 2, norm);
    }
    expectDefinition<Color, cv::Vec3b>(img, 5, 3, cv::NORM_L2SQR);
  }
}

TEST(RCMGTest, FloatFollowsDefinition) {
  cv::Mat img;
  makeNoise(12, 13, CV_8U, 256).convertTo(img, CV_32F, 1.0 / 128, -1);  // also below 0
  expectDefinition<lsfm::RCMGradient<float, 1, float, float, float>, float>(img, 3, 1, cv::NORM_L2SQR);
  expectDefinition<lsfm::RCMGradient<float, 1, float, float, float>, float>(img, 5, 3, cv::NORM_L2SQR);
}

// One wrong pixel reaches every window around it, unless one pair is removed.
TEST(RCMGTest, RejectionRemovesImpulse) {
  cv::Mat color(9, 9, CV_8UC3, cv::Scalar(20, 40, 60));
  color.at<cv::Vec3b>(4, 4) = cv::Vec3b(250, 0, 130);
  Color sensitive(3, 0);
  sensitive.process(color);
  EXPECT_EQ(cv::countNonZero(sensitive.magnitude()), 9);
  Color robust(3, 1);
  robust.process(color);
  EXPECT_EQ(cv::countNonZero(robust.magnitude()), 0);
}

// A step stays where it is and keeps its height and direction, whatever is removed.
TEST(RCMGTest, StepKeepsHeightAndDirection) {
  cv::Mat gray(12, 12, CV_8U, cv::Scalar(10));
  gray.colRange(6, 12).setTo(200);
  Gray vertical(3, 1);
  vertical.process(gray);
  Gray horizontal(3, 1);
  horizontal.process(gray.t());
  cv::Mat expected(12, 12, CV_32S, cv::Scalar(0));
  expected(cv::Rect(5, 1, 2, 10)).setTo(190);
  EXPECT_EQ(cv::countNonZero(vertical.magnitude() != expected), 0);
  EXPECT_EQ(cv::countNonZero(horizontal.magnitude() != expected.t()), 0);
  EXPECT_GT(vertical.gx().at<short>(5, 6), 0);
  EXPECT_GT(horizontal.gy().at<short>(6, 5), 0);
}

// The largest number of pairs that leaves one in a 3x3 window is 3.
TEST(RCMGTest, KeepsOnePair) {
  const cv::Mat img = makeNoise(12, 13, CV_8UC3, 256);
  Color most(3, 3);
  most.process(img);
  EXPECT_GT(cv::countNonZero(most.magnitude()), 0);
  for (const int rejection : {4, 100}) {
    Color more(3, rejection);
    more.process(img);
    EXPECT_EQ(cv::countNonZero(more.magnitude() != most.magnitude()), 0);
  }
  Color negative(3, -1);
  negative.process(img);
  Color none(3, 0);
  none.process(img);
  EXPECT_EQ(cv::countNonZero(negative.magnitude() != none.magnitude()), 0);
}

// The second run writes into images of the size it already has, and the last one into smaller ones.
template <class RCMG>
static void expectMarginOfZeros(const cv::Mat& img, int mask) {
  RCMG rcmg(mask);
  rcmg.process(img);
  rcmg.magnitude().setTo(77);
  rcmg.gx().setTo(77);
  rcmg.gy().setTo(77);
  cv::Mat gx, gy, mag, dir;
  rcmg.process(img, gx, gy, mag, dir);

  const int before = (mask - 1) / 2;
  const cv::Rect inside(before, before, img.cols - mask + 1, img.rows - mask + 1);
  EXPECT_GT(cv::countNonZero(mag(inside)), 0);
  EXPECT_GT(cv::countNonZero(mag.row(inside.br().y - 1)), 0) << "last row of the inside";
  for (const cv::Mat& result : {gx, gy, mag, dir}) {
    cv::Mat margin = result.clone();
    margin(inside).setTo(0);
    EXPECT_EQ(cv::countNonZero(margin), 0) << "mask " << mask;
  }

  rcmg.process(img(cv::Rect(0, 0, mask - 1, mask - 1)));
  EXPECT_EQ(rcmg.magnitude().size(), cv::Size(mask - 1, mask - 1));
  EXPECT_EQ(cv::countNonZero(rcmg.magnitude()), 0);
}

TEST(RCMGTest, MarginIsZero) {
  const cv::Mat color = makeColorStep(20, 24);
  cv::Mat gray(20, 24, CV_8U, cv::Scalar(10));
  gray.colRange(12, 24).setTo(200);
  for (const int mask : {3, 4, 5, 7}) {
    expectMarginOfZeros<Color>(color, mask);
    expectMarginOfZeros<Gray>(gray, mask);
  }
}

// A window costs the square of its pixels, so its size is bounded.
template <class RCMG>
static void expectBoundedMask() {
  EXPECT_NO_THROW(RCMG(15));
  EXPECT_THROW(RCMG(16), cv::Exception);
  RCMG rcmg(5);
  rcmg.value("grad_mask_size", 15);
  EXPECT_THROW(rcmg.value("grad_mask_size", 16), cv::Exception);
  EXPECT_EQ(rcmg.value("grad_mask_size").getInt(), 15);
  // a size below 3 still means 3
  rcmg.value("grad_mask_size", 0);
  EXPECT_EQ(rcmg.value("grad_mask_size").getInt(), 3);
  EXPECT_EQ(RCMG(-4).value("grad_mask_size").getInt(), 3);
}

TEST(RCMGTest, MaskSizeIsBounded) {
  expectBoundedMask<Color>();
  expectBoundedMask<Gray>();
}

// Every rejected pair is another search over all pairs of the window, so color
// images take only a few of them in a large window.
TEST(RCMGTest, ColorRejectionIsBoundedForLargeWindows) {
  const cv::Mat color = makeNoise(16, 17, CV_8UC3, 256);
  Color most(15, 4);
  EXPECT_NO_THROW(most.process(color));
  Color more(15, 5);
  EXPECT_THROW(more.process(color), cv::Exception);
  // up to 9 x 9 every number of pairs is taken, as before
  Color small(9, 1000);
  EXPECT_NO_THROW(small.process(color));
  // a gray window is searched pixel by pixel
  Gray gray(15, 1000);
  EXPECT_NO_THROW(gray.process(makeNoise(16, 17, CV_8U, 256)));
}
