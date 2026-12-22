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
