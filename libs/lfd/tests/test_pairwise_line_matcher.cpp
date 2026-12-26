//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_pairwise_line_matcher.cpp
/// @brief Unit tests for the pairwise line matcher.

#include <lfd/FeatureFilter.hpp>
#include <lfd/PairwiseLineMatcher.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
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
class PairwiseLineMatcherTest : public ::testing::Test {
 protected:
  typedef std::vector<LineSegment<FT>> LineVector;
  typedef std::vector<Tag<FT>> TagVector;
  typedef std::vector<DescriptorMatch<FT>> MatchVector;

  PairwiseLineMatcherTest() : left(), right(), tags(), candidates() {
    const FT ends[][4] = {{10, 10, 60, 14}, {70, 12, 74, 60}, {66, 70, 12, 64}, {8, 58, 6, 16}, {20, 20, 50, 50}};
    for (const auto& e : ends) {
      left.push_back(LineSegment<FT>(Vec2<FT>(e[0], e[1]), Vec2<FT>(e[2], e[3])));
      right.push_back(LineSegment<FT>(Vec2<FT>(e[0] + 15, e[1] + 5), Vec2<FT>(e[2] + 15, e[3] + 5)));
      // the descriptors alone tell the lines apart badly
      tags.emplace_back(static_cast<FT>(0.02) * static_cast<FT>(tags.size()));
    }
    for (int i = 0; i != 5; ++i) {
      for (int j = 0; j != 5; ++j) candidates.push_back(DescriptorMatch<FT>(i, j));
    }
  }

  /// @brief Turn a line around the origin.
  static LineSegment<FT> turned(const LineSegment<FT>& l, double degrees) {
    const double a = degrees * std::numbers::pi / 180;
    const FT c = static_cast<FT>(std::cos(a)), s = static_cast<FT>(std::sin(a));
    const Vec2<FT> b = l.startPoint(), e = l.endPoint();
    return LineSegment<FT>(Vec2<FT>(c * b.x() - s * b.y(), s * b.x() + c * b.y()),
                           Vec2<FT>(c * e.x() - s * e.y(), s * e.x() + c * e.y()));
  }

  LineVector left, right;
  TagVector tags;
  MatchVector candidates;
};

typedef ::testing::Types<float, double> FloatTypes;
TYPED_TEST_SUITE(PairwiseLineMatcherTest, FloatTypes);

TYPED_TEST(PairwiseLineMatcherTest, FindsTheConsistentMatches) {
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  ASSERT_EQ(matches.size(), this->left.size());
  for (const auto& m : matches) EXPECT_EQ(m.queryIdx, m.matchIdx);
}

TYPED_TEST(PairwiseLineMatcherTest, TakesCandidatesPerLine) {
  std::vector<typename TestFixture::MatchVector> lists(5);
  for (const auto& c : this->candidates) lists[static_cast<size_t>(c.queryIdx)].push_back(c);
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match2D(this->left, this->right, this->tags, this->tags, lists, matches);
  ASSERT_EQ(matches.size(), this->left.size());
  for (const auto& m : matches) EXPECT_EQ(m.queryIdx, m.matchIdx);
}

// The rules compare each image with itself, so the right image may be turned or scaled.
TYPED_TEST(PairwiseLineMatcherTest, MatchesATurnedImage) {
  for (LineSegment<TypeParam>& l : this->right) {
    const Vec2<TypeParam> b = l.startPoint(), e = l.endPoint();
    l = LineSegment<TypeParam>(Vec2<TypeParam>(b.y(), 100 - b.x()), Vec2<TypeParam>(e.y(), 100 - e.x()));
  }
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  ASSERT_EQ(matches.size(), this->left.size());
  for (const auto& m : matches) EXPECT_EQ(m.queryIdx, m.matchIdx);
}

TYPED_TEST(PairwiseLineMatcherTest, MatchesAScaledImage) {
  for (LineSegment<TypeParam>& l : this->right) {
    const Vec2<TypeParam> b = l.startPoint() / TypeParam(4), e = l.endPoint() / TypeParam(4);
    l = LineSegment<TypeParam>(b, e);
  }
  // only the start of the last line is found, so the rules depend on the other line of each pair
  const Vec2<TypeParam> b = this->right.back().startPoint(), e = this->right.back().endPoint();
  const Vec2<TypeParam> part = b + (e - b) / TypeParam(8);
  this->right.back() = LineSegment<TypeParam>(b, part);
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  ASSERT_EQ(matches.size(), this->left.size());
  for (const auto& m : matches) EXPECT_EQ(m.queryIdx, m.matchIdx);
}

TYPED_TEST(PairwiseLineMatcherTest, MatchesAnImageTurnedByAnyAngle) {
  const auto original = this->right;
  for (int degrees = 0; degrees < 360; degrees += 20) {
    for (size_t i = 0; i != original.size(); ++i) this->right[i] = this->turned(original[i], degrees);
    PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
    typename TestFixture::MatchVector matches;
    matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
    EXPECT_EQ(matches.size(), this->left.size()) << degrees;
    for (const auto& m : matches) EXPECT_EQ(m.queryIdx, m.matchIdx) << degrees;
  }
}

// The error of one end by less than a pixel puts the far line on the other side of the short one's extension.
TYPED_TEST(PairwiseLineMatcherTest, ToleratesASmallErrorOfAShortLineFarAway) {
  typedef Vec2<TypeParam> V;
  this->left.push_back(LineSegment<TypeParam>(V(100, 100), V(120, 100)));
  this->right.push_back(LineSegment<TypeParam>(V(115, 105), V(135, static_cast<TypeParam>(105.7))));
  this->left.push_back(LineSegment<TypeParam>(V(1100, 110), V(1140, 120)));
  this->right.push_back(LineSegment<TypeParam>(V(1115, 115), V(1155, 125)));
  this->candidates.clear();
  for (int i = 0; i != 7; ++i) this->candidates.push_back(DescriptorMatch<TypeParam>(i, i, TypeParam(0)));
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  EXPECT_EQ(matches.size(), 7U);
}

// The tolerance grows with the distance a line is extended, but not without limit.
TYPED_TEST(PairwiseLineMatcherTest, RejectsALineThatChangesSidesBeyondTheEnds) {
  typedef Vec2<TypeParam> P;
  this->left = {LineSegment<TypeParam>(P(0, 50), P(100, 50)), LineSegment<TypeParam>(P(200, 80), P(240, 80))};
  this->right = {this->left[0], LineSegment<TypeParam>(P(200, 20), P(240, 20))};
  this->candidates = {DescriptorMatch<TypeParam>(0, 0), DescriptorMatch<TypeParam>(1, 1)};
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  EXPECT_EQ(matches.size(), 1u);
  matcher.match1D(this->left, this->left, this->tags, this->tags, this->candidates, matches);
  EXPECT_EQ(matches.size(), 2u);
}

// Candidates are compared in blocks, so a count below, at and just above the size of one or two blocks.
TYPED_TEST(PairwiseLineMatcherTest, ComparesAnyNumberOfCandidates) {
  typedef Vec2<TypeParam> P;
  for (const int count : {2, 15, 16, 17, 31, 32, 33, 50}) {
    this->left.clear();
    this->right.clear();
    this->tags.clear();
    this->candidates.clear();
    for (int i = 0; i != count; ++i) {
      const int column = i % 7, row = i / 7;
      const P start(static_cast<TypeParam>(100 * column), static_cast<TypeParam>(100 * row));
      const double a = 0.9 * i;
      const P end(start.x() + static_cast<TypeParam>(40 * std::cos(a)),
                  start.y() + static_cast<TypeParam>(40 * std::sin(a)));
      this->left.push_back(LineSegment<TypeParam>(start, end));
      this->right.push_back(LineSegment<TypeParam>(P(start.x() + 15, start.y() + 5), P(end.x() + 15, end.y() + 5)));
      this->tags.emplace_back(TypeParam(0));
      this->candidates.push_back(DescriptorMatch<TypeParam>(i, i));
    }
    PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
    typename TestFixture::MatchVector matches;
    matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
    EXPECT_EQ(matches.size(), static_cast<size_t>(count)) << count;
    for (const auto& m : matches) EXPECT_EQ(m.queryIdx, m.matchIdx) << count;
  }
}

// Lines that are tilted to opposite sides in the two images cross far apart. That only counts from 5 degrees on.
TYPED_TEST(PairwiseLineMatcherTest, IgnoresTheCrossingOfNearlyParallelLines) {
  typedef Vec2<TypeParam> P;
  this->candidates = {DescriptorMatch<TypeParam>(0, 0), DescriptorMatch<TypeParam>(1, 1)};
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  for (const auto& [rise, expected] : {std::pair<int, size_t>{7, 2u}, std::pair<int, size_t>{14, 0u}}) {
    // 4 or 8 degrees
    const TypeParam r = static_cast<TypeParam>(rise);
    this->left = {LineSegment<TypeParam>(P(0, 0), P(100, 0)), LineSegment<TypeParam>(P(0, 20), P(100, 20 + r))};
    this->right = {this->left[0], LineSegment<TypeParam>(P(0, 20), P(100, 20 - r))};
    matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
    EXPECT_EQ(matches.size(), expected) << rise;
  }
}

// The directions of the lines jump from +180 to -180 degrees between the two images.
TYPED_TEST(PairwiseLineMatcherTest, ComparesDirectionsAcrossHalfATurn) {
  const auto first = this->left, second = this->right;
  for (int degrees = 170; degrees <= 190; ++degrees) {
    for (size_t i = 0; i != first.size(); ++i) {
      this->left[i] = this->turned(first[i], degrees);
      this->right[i] = this->turned(second[i], degrees + 3);
    }
    PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
    typename TestFixture::MatchVector matches;
    matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
    EXPECT_EQ(matches.size(), this->left.size()) << degrees;
    for (const auto& m : matches) EXPECT_EQ(m.queryIdx, m.matchIdx) << degrees;
  }
}

TYPED_TEST(PairwiseLineMatcherTest, StoresTheMissingDistances) {
  this->candidates[1].distance = static_cast<TypeParam>(0.3);
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  for (size_t i = 0; i != this->candidates.size(); ++i) {
    const auto& c = this->candidates[i];
    // the second one had a distance already
    const TypeParam expected =
        i == 1 ? static_cast<TypeParam>(0.3)
               : this->tags[static_cast<size_t>(c.queryIdx)].distance(this->tags[static_cast<size_t>(c.matchIdx)]);
    EXPECT_EQ(c.distance, expected) << i;
  }
  for (const auto& m : matches) EXPECT_EQ(m.distance, 0);
}

TYPED_TEST(PairwiseLineMatcherTest, UsesEachLineOnce) {
  // two more lines that both lie on the first one of the right image
  this->right.push_back(this->right[0]);
  this->right.push_back(this->right[0]);
  this->tags.push_back(this->tags[0]);
  this->tags.push_back(this->tags[0]);
  for (int i = 0; i != 5; ++i) {
    for (int j = 5; j != 7; ++j) this->candidates.push_back(DescriptorMatch<TypeParam>(i, j));
  }
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  std::vector<int> usedLeft(5), usedRight(7);
  for (const auto& m : matches) {
    ++usedLeft[static_cast<size_t>(m.queryIdx)];
    ++usedRight[static_cast<size_t>(m.matchIdx)];
  }
  for (const int n : usedLeft) EXPECT_EQ(n, 1);
  for (const int n : usedRight) EXPECT_LE(n, 1);
}

TYPED_TEST(PairwiseLineMatcherTest, SkipsCandidatesItMustNotUse) {
  // a wrong descriptor, a masked pair, a distance that is not a number
  this->tags[0] = Tag<TypeParam>(5);
  typename TestFixture::TagVector other = this->tags;
  other[0] = Tag<TypeParam>(0);
  for (auto& c : this->candidates) {
    if (c.queryIdx == 1) c.filterState = FS_MASKED;
    if (c.queryIdx == 2) c.distance = std::numeric_limits<TypeParam>::quiet_NaN();
  }
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, other, this->candidates, matches);
  ASSERT_EQ(matches.size(), 2u);
  for (const auto& m : matches) {
    EXPECT_EQ(m.queryIdx, m.matchIdx);
    EXPECT_GE(m.queryIdx, 3);
  }
}

TYPED_TEST(PairwiseLineMatcherTest, SkipsLinesWithoutALength) {
  this->left[4] = LineSegment<TypeParam>();
  this->right[3] = LineSegment<TypeParam>(Vec2<TypeParam>(9, 9), Vec2<TypeParam>(9, 9));
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  ASSERT_EQ(matches.size(), 3u);
  for (const auto& m : matches) {
    EXPECT_EQ(m.queryIdx, m.matchIdx);
    EXPECT_LT(m.queryIdx, 3);
  }
}

// Two matches agree in everything else, but one line has changed the side of the other.
TYPED_TEST(PairwiseLineMatcherTest, RejectsALineOnTheOtherSide) {
  typedef Vec2<TypeParam> P;
  this->left = {LineSegment<TypeParam>(P(0, 50), P(100, 50)), LineSegment<TypeParam>(P(20, 40), P(80, 40))};
  this->right = {LineSegment<TypeParam>(P(0, 50), P(100, 50)), LineSegment<TypeParam>(P(20, 60), P(80, 60))};
  this->candidates = {DescriptorMatch<TypeParam>(0, 0), DescriptorMatch<TypeParam>(1, 1)};
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  EXPECT_EQ(matches.size(), 1u);
  matcher.match1D(this->left, this->left, this->tags, this->tags, this->candidates, matches);
  EXPECT_EQ(matches.size(), 2u);
}

TYPED_TEST(PairwiseLineMatcherTest, MatchesParallelLines) {
  typedef Vec2<TypeParam> P;
  this->left.clear();
  this->right.clear();
  this->candidates.clear();
  for (int i = 0; i != 5; ++i) {
    const TypeParam y = static_cast<TypeParam>(10 * i * i);
    this->left.push_back(LineSegment<TypeParam>(P(0, y), P(60, y)));
    // tilted a little to alternating sides, so that the lines cross at another place far away
    this->right.push_back(LineSegment<TypeParam>(P(7, y), P(67, y + (i % 2 == 0 ? 1 : -1))));
    for (int j = 0; j != 5; ++j) this->candidates.push_back(DescriptorMatch<TypeParam>(i, j));
  }
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  ASSERT_EQ(matches.size(), 5u);
  for (const auto& m : matches) EXPECT_EQ(m.queryIdx, m.matchIdx);
}

TYPED_TEST(PairwiseLineMatcherTest, NeedsCandidatesThatAgree) {
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector none, matches{DescriptorMatch<TypeParam>(0, 0)};
  matcher.match1D(this->left, this->right, this->tags, this->tags, none, matches);
  EXPECT_TRUE(matches.empty());
  // nothing to compare the only candidate with
  this->candidates.resize(1);
  matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches);
  EXPECT_TRUE(matches.empty());
}

TYPED_TEST(PairwiseLineMatcherTest, RefusesALineThatDoesNotExist) {
  this->candidates.push_back(DescriptorMatch<TypeParam>(0, 5));
  PairwiseLineMatcher<TypeParam, Tag<TypeParam>> matcher;
  typename TestFixture::MatchVector matches;
  EXPECT_THROW(matcher.match1D(this->left, this->right, this->tags, this->tags, this->candidates, matches),
               std::out_of_range);
}
