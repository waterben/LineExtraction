//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_motion_line_matcher.cpp
/// @brief Unit tests for the motion line matcher.

#include <lfd/MotionLineMatcher.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <gtest/gtest.h>

#include <utility>
#include <vector>

using namespace lsfm;

template <class FT>
class MotionLineMatcherTest : public ::testing::Test {
 protected:
  typedef std::vector<LineSegment<FT>> LineVector;
  typedef MotionLineMatcher<FT> Matcher;
  typedef typename Matcher::descriptor_creator Creator;

  static constexpr int kSize = 120;
  static constexpr int kShift = 4;

  MotionLineMatcherTest() : lines(), previous() {
    for (int i = 0; i != 5; ++i) {
      const FT y = static_cast<FT>(20 + 18 * i);
      lines.push_back(LineSegment<FT>(Vec2<FT>(30, y), Vec2<FT>(80, y + 5)));
    }
    // the same lines, moved and in reverse order
    for (int i = 4; i != -1; --i) {
      const FT y = static_cast<FT>(20 + 18 * i);
      previous.push_back(LineSegment<FT>(Vec2<FT>(30 - kShift, y), Vec2<FT>(80 - kShift, y + 5)));
    }
  }

  /// @brief Gradients and image of a noise pattern that has moved by `shift` columns.
  static MatMap images(int shift) {
    cv::Mat noise(kSize, kSize + 2 * kShift, CV_8U);
    cv::RNG(7).fill(noise, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(noise, noise, cv::Size(5, 5), 1.5);
    MatMap ret;
    const cv::Mat img = noise.colRange(kShift - shift, kShift - shift + kSize).clone();
    cv::Mat gx, gy;
    cv::Sobel(img, gx, CV_16S, 1, 0);
    cv::Sobel(img, gy, CV_16S, 0, 1);
    ret["img"] = img;
    ret["gx"] = gx;
    ret["gy"] = gy;
    return ret;
  }

  void expectReversed(const typename Matcher::match_vector& matches) const {
    EXPECT_FALSE(matches.empty());
    for (const auto& m : matches) EXPECT_EQ(m.matchIdx, 4 - m.queryIdx);
  }

  LineVector lines, previous;
};

typedef ::testing::Types<float, double> FloatTypes;
TYPED_TEST_SUITE(MotionLineMatcherTest, FloatTypes);

TYPED_TEST(MotionLineMatcherTest, MatchesMovedLines) {
  typename TestFixture::Creator creator(this->images(TestFixture::kShift)), previous_creator(this->images(0));
  typename TestFixture::Matcher matcher(creator, previous_creator, TestFixture::kSize, TestFixture::kSize);
  typename TestFixture::Matcher::match_vector matches;
  const std::pair<TypeParam, TypeParam> movement(static_cast<TypeParam>(TestFixture::kShift),
                                                 static_cast<TypeParam>(0));
  matcher.match(this->lines, this->previous, movement, matches);
  this->expectReversed(matches);

  // descriptors the caller made
  typename TestFixture::Matcher::descriptor_vector dsc, previous_dsc;
  creator.createList(std::as_const(this->lines), dsc);
  previous_creator.createList(std::as_const(this->previous), previous_dsc);
  typename TestFixture::Matcher::match_vector given;
  matcher.match(this->lines, this->previous, movement, dsc, previous_dsc, given);
  this->expectReversed(given);
  EXPECT_EQ(given.size(), matches.size());
}

TYPED_TEST(MotionLineMatcherTest, NoLinesNoMatches) {
  typename TestFixture::Creator creator(this->images(0));
  typename TestFixture::Matcher matcher(creator, creator, TestFixture::kSize, TestFixture::kSize);
  typename TestFixture::Matcher::match_vector matches;
  matcher.match(this->lines, typename TestFixture::LineVector(), std::pair<TypeParam, TypeParam>(), matches);
  EXPECT_TRUE(matches.empty());
}

TYPED_TEST(MotionLineMatcherTest, FilterLooksAcrossTheZeroAngle) {
  typedef typename TestFixture::LineVector Lines;
  typedef DescriptorMatch<TypeParam> Match;
  // about 1 and 359 degrees, in the first and in the last angular bin
  const Lines first(1, LineSegment<TypeParam>(Vec2<TypeParam>(30, 50), Vec2<TypeParam>(80, 51)));
  const Lines second(1, LineSegment<TypeParam>(Vec2<TypeParam>(30, 51), Vec2<TypeParam>(80, 50)));
  MotionLineFilter<TypeParam, Lines> filter(200, 360, TestFixture::kSize, TestFixture::kSize);
  std::vector<Match> matches;
  std::vector<size_t> line_matches, previous_matches;
  filter.create(first, second, std::pair<TypeParam, TypeParam>(), matches, line_matches, previous_matches);
  EXPECT_EQ(matches.size(), 1u);
}

TYPED_TEST(MotionLineMatcherTest, FilterComparesAnglesAroundTheCircle) {
  typedef typename TestFixture::LineVector Lines;
  const auto line = [](TypeParam x1, TypeParam y1, TypeParam x2, TypeParam y2) {
    return LineSegment<TypeParam>(Vec2<TypeParam>(x1, y1), Vec2<TypeParam>(x2, y2));
  };
  // about 1, 359 and 351 degrees
  const Lines segments{line(30, 50, 80, 51), line(30, 51, 80, 50), line(30, 54, 80, 46)};
  MotionLineFilter<TypeParam, Lines> filter(200, 5, TestFixture::kSize, TestFixture::kSize);
  filter.train(segments, segments);
  EXPECT_FALSE(filter.filter(0, 1));
  EXPECT_FALSE(filter.filter(1, 0));
  EXPECT_TRUE(filter.filter(0, 2));
  EXPECT_TRUE(filter.filter(1, 2));

  std::vector<DescriptorMatch<TypeParam>> matches;
  std::vector<size_t> line_matches, previous_matches;
  filter.create(Lines(1, segments[0]), Lines(1, segments[1]), std::pair<TypeParam, TypeParam>(), matches, line_matches,
                previous_matches);
  EXPECT_EQ(matches.size(), 1u);
}

TYPED_TEST(MotionLineMatcherTest, FilterLimitsTheDistance) {
  typedef typename TestFixture::LineVector Lines;
  const auto line = [](TypeParam from, TypeParam to, TypeParam y) {
    return LineSegment<TypeParam>(Vec2<TypeParam>(from, y), Vec2<TypeParam>(to, y));
  };
  // the second line lies 6 pixels below the first one, the third one is a part of the first one
  const Lines segments{line(20, 90, 50), line(20, 90, 56), line(20, 40, 50)};
  MotionLineFilter<TypeParam, Lines> filter(5, 5, TestFixture::kSize, TestFixture::kSize);
  filter.train(segments, segments);
  EXPECT_TRUE(filter.filter(0, 1));
  EXPECT_FALSE(filter.filter(0, 2));
  filter.setOption("maxPixelDist", 6);
  EXPECT_FALSE(filter.filter(0, 1));

  // measured after the expected movement
  filter.setOption("maxPixelDist", 1);
  std::vector<DescriptorMatch<TypeParam>> matches;
  std::vector<size_t> line_matches, previous_matches;
  const Lines now(1, segments[1]), before(1, segments[0]);
  filter.create(now, before, std::pair<TypeParam, TypeParam>(), matches, line_matches, previous_matches);
  EXPECT_TRUE(matches.empty());
  const std::pair<TypeParam, TypeParam> movement(static_cast<TypeParam>(0), static_cast<TypeParam>(6));
  filter.create(now, before, movement, matches, line_matches, previous_matches);
  EXPECT_EQ(matches.size(), 1u);

  // no limit
  filter.setOption("maxPixelDist", 0);
  filter.create(now, before, std::pair<TypeParam, TypeParam>(), matches, line_matches, previous_matches);
  EXPECT_EQ(matches.size(), 1u);
}

TYPED_TEST(MotionLineMatcherTest, MatcherLimitsTheDistance) {
  typename TestFixture::Creator creator(this->images(TestFixture::kShift)), previous_creator(this->images(0));
  typename TestFixture::Matcher matcher(creator, previous_creator, TestFixture::kSize, TestFixture::kSize);
  typename TestFixture::Matcher::match_vector matches;
  matcher.setOption("distTh", TestFixture::kShift - 1);
  matcher.match(this->lines, this->previous, std::pair<TypeParam, TypeParam>(), matches);
  EXPECT_TRUE(matches.empty());
  matcher.setOption("distTh", TestFixture::kShift + 1);
  matcher.match(this->lines, this->previous, std::pair<TypeParam, TypeParam>(), matches);
  this->expectReversed(matches);
}
