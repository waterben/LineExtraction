//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_global_rotation_filter.cpp
/// @brief Unit tests for the filter by the rotation between two images.

#include <lfd/GlobalRotationFilter.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

using namespace lsfm;

template <class FT>
class GlobalRotationFilterTest : public ::testing::Test {
 protected:
  typedef std::vector<LineSegment<FT>> LineVector;

  GlobalRotationFilterTest() : filter() {}

  /// @brief Create a line from its direction in degrees.
  static LineSegment<FT> line(double degrees, double length = 40) {
    const double a = degrees * std::numbers::pi / 180;
    return LineSegment<FT>(Vec2<FT>(100, 80), Vec2<FT>(static_cast<FT>(100 + length * std::cos(a)),
                                                       static_cast<FT>(80 + length * std::sin(a))));
  }

  /// @brief Create lines in few directions, all turned by the same angle.
  static LineVector lines(double turn) {
    LineVector ret;
    for (const double a : {1, 2, -1, 0, 62, 63, 118}) ret.push_back(line(a + turn));
    return ret;
  }

  GlobalRotationFilter<FT, LineVector> filter;
};

typedef ::testing::Types<float, double> FloatTypes;
TYPED_TEST_SUITE(GlobalRotationFilterTest, FloatTypes);

TYPED_TEST(GlobalRotationFilterTest, KeepsThePairsThatFitTheRotation) {
  // around the full circle, so that the directions of both images wrap
  for (int turn = -180; turn <= 180; turn += 15) {
    this->filter.train(this->lines(0), this->lines(turn));
    for (int i = 0; i != 7; ++i) EXPECT_FALSE(this->filter.filter(i, i)) << turn << " degrees, line " << i;
    // 60 degrees away from the rotation, to either side
    EXPECT_TRUE(this->filter.filter(0, 4)) << turn << " degrees";
    EXPECT_TRUE(this->filter.filter(4, 0)) << turn << " degrees";
  }
}

TYPED_TEST(GlobalRotationFilterTest, ToleratesAnAngleOf15Degrees) {
  auto left = this->lines(0), right = this->lines(0);
  left.push_back(this->line(0));
  for (const double a : {14, 16, -14, -16}) right.push_back(this->line(a));
  this->filter.train(left, right);
  EXPECT_FALSE(this->filter.filter(7, 7));
  EXPECT_TRUE(this->filter.filter(7, 8));
  EXPECT_FALSE(this->filter.filter(7, 9));
  EXPECT_TRUE(this->filter.filter(7, 10));
}

TYPED_TEST(GlobalRotationFilterTest, RejectsLinesOfVeryDifferentLength) {
  typename TestFixture::LineVector left{this->line(0, 10)}, right{this->line(0, 49), this->line(0, 51)};
  this->filter.train(left, right);
  EXPECT_FALSE(this->filter.filter(0, 0));
  EXPECT_TRUE(this->filter.filter(0, 1));
  this->filter.train(right, left);
  EXPECT_FALSE(this->filter.filter(0, 0));
  EXPECT_TRUE(this->filter.filter(1, 0));
}

// Four rotations bring the sides of a square together, and a line between them fits none.
TYPED_TEST(GlobalRotationFilterTest, KeepsThePairsOfEveryRotationThatFits) {
  const typename TestFixture::LineVector square{this->line(0), this->line(90), this->line(180), this->line(270)};
  typename TestFixture::LineVector right = square;
  right.push_back(this->line(45));
  this->filter.train(square, right);
  for (int j = 0; j != 4; ++j) EXPECT_FALSE(this->filter.filter(0, j)) << j;
  EXPECT_TRUE(this->filter.filter(0, 4));
  // the lengths still count
  right.back() = this->line(0, 400);
  this->filter.train(square, right);
  EXPECT_TRUE(this->filter.filter(0, 4));
}

// Lines in every direction fit every rotation, so none of the angles may reject a pair.
TYPED_TEST(GlobalRotationFilterTest, LeavesNoGapBetweenRotationsThatFit) {
  typename TestFixture::LineVector left, right;
  for (int a = 0; a != 360; a += 10) {
    left.push_back(this->line(a));
    right.push_back(this->line(a));
  }
  this->filter.train(left, right);
  for (int turn = 0; turn != 36; ++turn) EXPECT_FALSE(this->filter.filter(0, turn)) << turn * 10 << " degrees";
}

// Three rectangles, seen at half the size. The histograms fit at every right angle, and best without
// a turn; lengths a pixel off must not count as nearly as good as that.
TYPED_TEST(GlobalRotationFilterTest, KeepsOnlyTheRotationThatFitsClearlyBest) {
  typename TestFixture::LineVector left, right;
  const double directions[] = {90, 0, -90, 180};
  const double long_sides[] = {339, 279, 339, 277, 119, 159, 119, 157, 139, 159, 139, 157};
  const double short_sides[] = {168, 140, 169, 138, 59, 79, 60, 77, 69, 79, 70, 77};
  for (int i = 0; i != 12; ++i) {
    left.push_back(this->line(directions[i % 4], long_sides[i]));
    right.push_back(this->line(directions[i % 4], short_sides[i]));
  }
  this->filter.train(left, right);
  EXPECT_FALSE(this->filter.filter(4, 4));
  EXPECT_TRUE(this->filter.filter(4, 5)) << "a quarter turn back";
  EXPECT_TRUE(this->filter.filter(4, 6)) << "half a turn";
  EXPECT_TRUE(this->filter.filter(4, 7)) << "a quarter turn";
}

// The many short lines were not turned, but the long one was.
TYPED_TEST(GlobalRotationFilterTest, IgnoresTheAnglesIfNumbersAndLengthsDisagree) {
  typename TestFixture::LineVector left(5, this->line(0, 10)), right = left;
  left.push_back(this->line(60, 400));
  right.push_back(this->line(200, 400));
  this->filter.train(left, right);
  EXPECT_FALSE(this->filter.filter(0, 0));
  EXPECT_FALSE(this->filter.filter(5, 5));
}

TYPED_TEST(GlobalRotationFilterTest, RejectsLinesWithoutALength) {
  auto left = this->lines(0), right = this->lines(30);
  left.push_back(LineSegment<TypeParam>());
  right.push_back(LineSegment<TypeParam>(Vec2<TypeParam>(5, 5), Vec2<TypeParam>(5, 5)));
  this->filter.train(left, right);
  EXPECT_TRUE(this->filter.filter(7, 0));
  EXPECT_TRUE(this->filter.filter(0, 7));
  EXPECT_TRUE(this->filter.filter(7, 7));
  for (int i = 0; i != 7; ++i) EXPECT_FALSE(this->filter.filter(i, i)) << i;
}

TYPED_TEST(GlobalRotationFilterTest, TakesEmptyImages) {
  const typename TestFixture::LineVector none, some = this->lines(0);
  this->filter.train(none, none);
  this->filter.train(some, none);
  std::vector<FeatureMatch<TypeParam>> matches;
  this->filter.create(some.size(), 0, matches);
  EXPECT_TRUE(matches.empty());
  this->filter.train(none, some);
  EXPECT_THROW(this->filter.filter(0, 0), std::out_of_range);
  EXPECT_THROW(this->filter.filter(-1, 0), std::out_of_range);
}

TYPED_TEST(GlobalRotationFilterTest, ForgetsTheImagesItWasTrainedWithBefore) {
  this->filter.train(this->lines(0), this->lines(90));
  ASSERT_TRUE(this->filter.filter(0, 4));
  this->filter.train(this->lines(0), this->lines(-60));
  EXPECT_FALSE(this->filter.filter(0, 0));
  EXPECT_FALSE(this->filter.filter(4, 4));
}
