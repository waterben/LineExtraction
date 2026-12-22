//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_stereo_line_matcher.cpp
/// @brief Unit tests for the stereo line matcher.

#include <lfd/StereoLineMatcher.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

using namespace lsfm;

template <class FT>
class StereoLineMatcherTest : public ::testing::Test {
 protected:
  typedef std::vector<LineSegment<FT>> LineVector;
  typedef StereoLineMatcher<FT, LineVector> Matcher;
  typedef typename Matcher::descriptor_type Descriptor;

  StereoLineMatcherTest() : left(), right(), left_dsc(), right_dsc() {
    // four vertical lines below each other, 10 pixels of disparity
    for (int i = 0; i != 4; ++i) {
      const FT y = static_cast<FT>(5 + 25 * i);
      left.push_back(LineSegment<FT>(Vec2<FT>(50, y), Vec2<FT>(50, y + 20)));
      right.push_back(LineSegment<FT>(Vec2<FT>(40, y), Vec2<FT>(40, y + 20)));
      Descriptor l, r;
      std::fill_n(l.data, Descriptor::size(), static_cast<FT>(0));
      std::fill_n(r.data, Descriptor::size(), static_cast<FT>(0));
      // the distance is the product of the halves' distances: 0, 1, 4 and 9
      r.data[0] = static_cast<FT>(i);
      r.data[Descriptor::size() / 2] = static_cast<FT>(i);
      left_dsc.push_back(l);
      right_dsc.push_back(r);
    }
  }

  size_t count(Matcher& matcher) const {
    typename Matcher::match_vector matches;
    matcher.match(left, right, left_dsc, right_dsc, matches);
    for (const auto& m : matches) EXPECT_EQ(m.queryIdx, m.matchIdx);
    return matches.size();
  }

  LineVector left, right;
  typename Matcher::descriptor_vector left_dsc, right_dsc;
};

typedef ::testing::Types<float, double> FloatTypes;
TYPED_TEST_SUITE(StereoLineMatcherTest, FloatTypes);

TYPED_TEST(StereoLineMatcherTest, DistanceThresholdRejectsMatches) {
  typedef typename TestFixture::Matcher Stereo;
  typename Stereo::FdcPtr none;
  Stereo matcher(none, none, 110);
  // no limit by default
  EXPECT_EQ(this->count(matcher), 4u);
  matcher.setOption("distTh", 4.5);
  EXPECT_EQ(this->count(matcher), 3u);
  matcher.setOption("distTh", 0);
  EXPECT_EQ(this->count(matcher), 4u);

  Stereo strict(none, none, 110, 10000, 5, static_cast<TypeParam>(0.5), static_cast<TypeParam>(0.5));
  EXPECT_EQ(this->count(strict), 1u);
}
