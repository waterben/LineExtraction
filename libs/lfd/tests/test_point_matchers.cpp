//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_point_matchers.cpp
/// @brief Unit tests for the motion and stereo point matchers.

// first, so that this file compiles only if the header does on its own
#include <lfd/MotionPointMatcher.hpp>
#include <lfd/StereoPointMatcher.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <utility>
#include <vector>

using namespace lsfm;

namespace {

/// @brief A descriptor of one number.
template <class FT>
struct Tag {
  explicit Tag(FT v = 0) : value(v) {}

  FT value;

  FT distance(const Tag& rhs) const { return std::abs(value - rhs.value); }
};

}  // namespace

template <class FT>
class PointMatcherTest : public ::testing::Test {
 protected:
  typedef std::vector<cv::KeyPoint> PointVector;
  typedef std::vector<Tag<FT>> TagVector;
  typedef std::vector<DescriptorMatch<FT>> MatchVector;

  PointMatcherTest() : points(), moved(), tags(), moved_tags() {
    // the second set holds the same points, moved and in reverse order
    for (int i = 0; i != 5; ++i) {
      points.emplace_back(60.0f + 5.0f * static_cast<float>(i), 20.0f + 20.0f * static_cast<float>(i), 1.0f);
      tags.emplace_back(static_cast<FT>(i));
    }
    for (int i = 4; i != -1; --i) {
      cv::KeyPoint p = points[static_cast<size_t>(i)];
      p.pt.x -= 6;
      moved.push_back(p);
      moved_tags.push_back(tags[static_cast<size_t>(i)]);
    }
  }

  void expectReversed(const MatchVector& matches) const {
    ASSERT_EQ(matches.size(), points.size());
    for (const auto& m : matches) EXPECT_EQ(m.matchIdx, 4 - m.queryIdx);
  }

  PointVector points, moved;
  TagVector tags, moved_tags;
};

typedef ::testing::Types<float, double> FloatTypes;
TYPED_TEST_SUITE(PointMatcherTest, FloatTypes);

TYPED_TEST(PointMatcherTest, MotionMatchesShiftedPoints) {
  MotionPointMatcher<TypeParam, typename TestFixture::PointVector, Tag<TypeParam>> matcher(120, 120);
  typename TestFixture::MatchVector matches;
  const std::pair<TypeParam, TypeParam> movement(static_cast<TypeParam>(6), static_cast<TypeParam>(0));
  matcher.match(this->points, this->moved, this->tags, this->moved_tags, movement, 120, 120, matches);
  this->expectReversed(matches);
}

TYPED_TEST(PointMatcherTest, MotionMatcherLimitsTheDistance) {
  MotionPointMatcher<TypeParam, typename TestFixture::PointVector, Tag<TypeParam>> matcher(120, 120);
  typename TestFixture::MatchVector matches;
  const auto match = [&](TypeParam movement) {
    matches.clear();
    matcher.match(this->points, this->moved, this->tags, this->moved_tags,
                  std::pair<TypeParam, TypeParam>(movement, static_cast<TypeParam>(0)), 120, 120, matches);
  };
  // the points have moved by 6 pixels
  matcher.setOption("distTh", 1);
  match(6);
  this->expectReversed(matches);
  match(4);
  EXPECT_TRUE(matches.empty());
  matcher.setOption("distTh", 0);
  match(4);
  const size_t unlimited = matches.size();
  EXPECT_GT(unlimited, 0u);
  matcher.setOption("distTh", 3);
  match(4);
  EXPECT_EQ(matches.size(), unlimited);
}

TYPED_TEST(PointMatcherTest, StereoMatcherLimitsTheDescriptorDistance) {
  StereoPointMatcher<TypeParam, typename TestFixture::PointVector, Tag<TypeParam>> matcher(120);
  typename TestFixture::MatchVector matches;
  // one pair differs far more than the others
  this->moved_tags.front().value += 40;
  this->moved_tags.back().value += static_cast<TypeParam>(0.25);
  matcher.match(this->points, this->moved, this->tags, this->moved_tags, 120, matches);
  EXPECT_EQ(matches.size(), 4u);
  matches.clear();
  matcher.setOption("distTh", 50);
  matcher.match(this->points, this->moved, this->tags, this->moved_tags, 120, matches);
  this->expectReversed(matches);
  matches.clear();
  matcher.setOption("distTh", 0.125);
  matcher.match(this->points, this->moved, this->tags, this->moved_tags, 120, matches);
  EXPECT_EQ(matches.size(), 3u);
}

TYPED_TEST(PointMatcherTest, MotionMatcherAppliesOptions) {
  MotionPointMatcher<TypeParam, typename TestFixture::PointVector, Tag<TypeParam>> matcher;
  matcher.setOption("distTh", 12);
  EXPECT_EQ(matcher.getOption("distTh").value, 12);
  EXPECT_EQ(matcher.getFilter().getOption("maxPixelDist").value, 12);
  matcher.getMatcher().setOption("k", 3);
  EXPECT_EQ(matcher.getMatcher().getOption("k").value, 3);
}

TEST(MotionPointFilterTest, RoundsTheMovedPointOnce) {
  typedef std::vector<cv::KeyPoint> PointVector;
  // the moved point lies on the edge of the second bin, where rounding the movement first puts it into the first one
  const PointVector points(1, cv::KeyPoint(66.6666641f, 50.0f, 1.0f));
  const PointVector previous(1, cv::KeyPoint(2.51000047f, 50.0f, 1.0f));
  MotionPointFilter<double, PointVector> filter(320, 320);
  std::vector<DescriptorMatch<double>> matches;
  std::vector<size_t> point_matches, previous_matches;
  filter.create(points, previous, std::pair<double, double>(24.15666652725769, 0), matches, point_matches,
                previous_matches);
  EXPECT_EQ(matches.size(), 1u);
}

TEST(MotionPointFilterTest, TakesPointsThatLeaveTheImage) {
  typedef std::vector<cv::KeyPoint> PointVector;
  const auto count = [](float now, float before, double movement) {
    MotionPointFilter<double, PointVector> filter(120, 120);
    std::vector<DescriptorMatch<double>> matches;
    std::vector<size_t> point_matches, previous_matches;
    filter.create(PointVector(1, cv::KeyPoint(now, 50.0f, 1.0f)), PointVector(1, cv::KeyPoint(before, 50.0f, 1.0f)),
                  std::pair<double, double>(movement, 0), matches, point_matches, previous_matches);
    return matches.size();
  };
  // cells of 10 pixels: up to one cell outside a point still counts at the border
  EXPECT_EQ(count(115.0f, 100.0f, 25), 1u);
  EXPECT_EQ(count(5.0f, 30.0f, -35), 1u);
  EXPECT_EQ(count(115.0f, 100.0f, 400), 0u);
  EXPECT_EQ(count(5.0f, 30.0f, -400), 0u);
  // the same cells for both frames, so the search reaches as far to the right as to the left
  EXPECT_EQ(count(95.0f, 85.0f, 0), 1u);
  EXPECT_EQ(count(95.0f, 105.0f, 0), 1u);
  EXPECT_EQ(count(95.0f, 75.0f, 0), 0u);
  EXPECT_EQ(count(95.0f, 115.0f, 0), 0u);
}

TYPED_TEST(PointMatcherTest, StereoMatchesShiftedPoints) {
  StereoPointMatcher<TypeParam, typename TestFixture::PointVector, Tag<TypeParam>> matcher(120);
  typename TestFixture::MatchVector matches;
  matcher.match(this->points, this->moved, this->tags, this->moved_tags, 120, matches);
  this->expectReversed(matches);
}

TYPED_TEST(PointMatcherTest, StereoFilterFollowsANewHeight) {
  typedef typename TestFixture::PointVector Points;
  typename TestFixture::MatchVector expected, matches;
  std::vector<size_t> left, right;
  StereoPointFilter<TypeParam, Points> built(120);
  built.create(this->points, this->moved, expected, left, right);

  // the first height allows fewer bins than the last one
  StereoPointFilter<TypeParam, Points> changed(2);
  changed.setOption("height", 120);
  left.clear();
  right.clear();
  changed.create(this->points, this->moved, matches, left, right);

  EXPECT_LT(expected.size(), this->points.size() * this->moved.size());
  ASSERT_EQ(matches.size(), expected.size());
  for (size_t i = 0; i != matches.size(); ++i) {
    EXPECT_EQ(matches[i].queryIdx, expected[i].queryIdx);
    EXPECT_EQ(matches[i].matchIdx, expected[i].matchIdx);
  }
}

TEST(StereoPointFilterTest, SearchesAsFarDownAsUp) {
  typedef std::vector<cv::KeyPoint> PointVector;
  const auto count = [](float left, float right) {
    StereoPointFilter<double, PointVector> filter(120);
    std::vector<DescriptorMatch<double>> matches;
    std::vector<size_t> left_matches, right_matches;
    filter.create(PointVector(1, cv::KeyPoint(50.0f, left, 1.0f)), PointVector(1, cv::KeyPoint(40.0f, right, 1.0f)),
                  matches, left_matches, right_matches);
    return matches.size();
  };
  // bins of 10 rows: the bin of the point and one on each side
  EXPECT_EQ(count(55.0f, 45.0f), 1u);
  EXPECT_EQ(count(55.0f, 55.0f), 1u);
  EXPECT_EQ(count(55.0f, 65.0f), 1u);
  EXPECT_EQ(count(55.0f, 35.0f), 0u);
  EXPECT_EQ(count(55.0f, 75.0f), 0u);
  // a point on the border or outside the image counts for the bin next to it
  EXPECT_EQ(count(115.0f, 120.0f), 1u);
  EXPECT_EQ(count(125.0f, 115.0f), 1u);
  EXPECT_EQ(count(5.0f, -3.0f), 1u);
}
