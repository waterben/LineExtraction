//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_nfa.cpp
/// @brief Unit tests for the validation of edge segments by their number of false alarms.

#include <edge/nfa.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using lsfm::EdgeSegment;
using lsfm::EdgeSegmentVector;
using lsfm::Vec2i;

typedef lsfm::NfaBinom<float, double, Vec2i> Binom;
typedef lsfm::NfaBinom2<float, double, Vec2i> Binom2;

namespace {

/// @brief One row of directions in degrees, and the points of that row.
struct Row {
  /// @brief All directions are 90 degrees, but the ones from other_beg on, which alternate between 90 and 270.
  Row(int size, int other_beg) : dir(1, size, CV_64F), points() {
    for (int x = 0; x != size; ++x) {
      dir.at<double>(0, x) = x >= other_beg && x % 2 == 0 ? 270.0 : 90.0;
      points.emplace_back(x, 0);
    }
  }

  cv::Mat dir;
  std::vector<Vec2i> points;
};

template <class NFA>
class NfaTest : public ::testing::Test {};

typedef ::testing::Types<Binom, Binom2> Types;
TYPED_TEST_SUITE(NfaTest, Types);

}  // namespace

TYPED_TEST(NfaTest, ConstructorTakesTheMatricesLikeUpdate) {
  const Row row(40, 40);
  const cv::Mat gx = cv::Mat::zeros(row.dir.size(), CV_32F), gy = cv::Mat::ones(row.dir.size(), CV_32F);
  const EdgeSegment seg(0, row.points.size());

  TypeParam dir_updated, grad_updated;
  dir_updated.update(row.dir, 360);
  grad_updated.update(gx, gy);
  const TypeParam dir_given(row.dir, 360), grad_given(gx, gy);

  EXPECT_DOUBLE_EQ(dir_given.threshold(), 45);
  EXPECT_DOUBLE_EQ(grad_given.threshold(), 45);
  EXPECT_DOUBLE_EQ(dir_given.eval(seg, row.points), dir_updated.eval(seg, row.points));
  EXPECT_DOUBLE_EQ(grad_given.eval(seg, row.points), grad_updated.eval(seg, row.points));
  EXPECT_GT(dir_given.eval(seg, row.points), 20);
}

TYPED_TEST(NfaTest, ReadsThePointsOfTheSegment) {
  // the first 20 points are aligned, the others are not
  const Row row(40, 20);
  const TypeParam nfa(row.dir, 360);
  EXPECT_GT(nfa.eval(EdgeSegment(0, 20), row.points), 5);
  EXPECT_LT(nfa.eval(EdgeSegment(20, 40), row.points), 0);
}

TYPED_TEST(NfaTest, KeepsBothSidesOfABreak) {
  // 30 aligned points, 300 that are not, and 30 aligned ones again
  Row row(360, 30);
  row.dir.colRange(330, 360) = cv::Scalar(90);
  const TypeParam nfa(row.dir, 360, 15);

  EdgeSegmentVector out;
  std::vector<double> values;
  nfa.eval(EdgeSegmentVector(1, EdgeSegment(0, row.points.size())), row.points, out, values);
  ASSERT_EQ(out.size(), 2U);
  EXPECT_EQ(values.size(), 2U);
  EXPECT_EQ(out[0].begin(), 0U);
  EXPECT_NEAR(static_cast<double>(out[0].end()), 30, 2);
  EXPECT_NEAR(static_cast<double>(out[1].begin()), 330, 20);
  EXPECT_EQ(out[1].end(), 360U);
}

TYPED_TEST(NfaTest, NfaIsTheInverseOfItsLogarithm) {
  EXPECT_NEAR(TypeParam::nfa(10, 5, 0.125, 1000), std::pow(10.0, -TypeParam::log_nfa(10, 5, 0.125, 1000)), 1e-9);
  EXPECT_NEAR(TypeParam::nfa(4, 0, 0.125, 1000), 1000, 1e-6);
}

TYPED_TEST(NfaTest, NoPointsGiveNoDirections) {
  const Row row(4, 4);
  const TypeParam nfa(row.dir, 360);
  std::vector<double> dirs(3, 1.0);
  nfa.createDirVec(std::vector<Vec2i>(), dirs);
  EXPECT_TRUE(dirs.empty());
}

TEST(NfaBinom2Test, SumsTheTailOfTheBinomialDistribution) {
  // P(at least 1 of 2) and P(at least 2 of 3) with p = 1/4
  EXPECT_NEAR(Binom2::nfa(2, 1, 0.25, 1), 7.0 / 16, 1e-12);
  EXPECT_NEAR(Binom2::nfa(3, 2, 0.25, 1), 10.0 / 64, 1e-12);
  EXPECT_NEAR(Binom2::nfa(3, 3, 0.25, 1), 1.0 / 64, 1e-12);
  // lengths whose binomial coefficients do not fit into 64 bit
  const double tail = Binom2::nfa(1000, 125, 0.125, 1);
  EXPECT_GT(tail, 0.45);
  EXPECT_LT(tail, 0.55);
}

TEST(NfaBinom2Test, CountsTheTestsOfALargeImage) {
  // 2000 x 2000 pixels have 1.6e13 possible segments, more than an int holds
  const cv::Mat dir(2000, 2000, CV_64F, cv::Scalar(90));
  const std::vector<Vec2i> points(2, Vec2i(1, 1));
  const Binom2 nfa(dir, 360);
  // one aligned step of one: -log10(1.6e13 / 8)
  EXPECT_NEAR(nfa.eval(EdgeSegment(0, 2), points), -std::log10(1.6e13 / 8), 1e-9);
}

TEST(NfaContrastTest, DenseHistogramHoldsTheMaximum) {
  const cv::Mat mag = (cv::Mat_<uchar>(1, 5) << 0, 1, 2, 3, 3);
  std::vector<double> h;
  lsfm::NfaContrast<uchar, double, Vec2i>::getH(mag, 3, h);
  ASSERT_EQ(h.size(), 4U);
  // the part of the non-zero values that are at least as large
  EXPECT_DOUBLE_EQ(h[1], 1.0);
  EXPECT_DOUBLE_EQ(h[2], 0.75);
  EXPECT_DOUBLE_EQ(h[3], 0.5);
}

TEST(NfaContrastTest, KeepsTheSegmentsOfAStrongEdge) {
  // one strong edge in weak noise, found by a detector
  cv::Mat mag(40, 60, CV_32F);
  for (int y = 0; y != mag.rows; ++y) {
    for (int x = 0; x != mag.cols; ++x) mag.at<float>(y, x) = static_cast<float>(1 + (x * 7 + y * 13) % 5);
  }
  mag.row(20).colRange(10, 50) = 100;
  std::vector<lsfm::index_type> points;
  for (int x = 10; x != 50; ++x) points.push_back(static_cast<lsfm::index_type>(20 * 60 + x));
  for (int x = 10; x != 50; ++x) points.push_back(static_cast<lsfm::index_type>(30 * 60 + x));

  const lsfm::NfaContrast<float, float, lsfm::index_type> nfa(mag, 0);
  EdgeSegmentVector valid;
  std::vector<float> significance;
  nfa.eval({EdgeSegment(0, 40), EdgeSegment(40, 80)}, points, valid, significance);
  ASSERT_EQ(valid.size(), 1U);
  EXPECT_EQ(valid[0].begin(), 0U);
  EXPECT_EQ(valid[0].end(), 40U);
  EXPECT_GT(significance[0], 10);
}
