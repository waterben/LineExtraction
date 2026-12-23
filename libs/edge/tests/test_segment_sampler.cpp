//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_segment_sampler.cpp
/// @brief Tests for the uniform and the adaptive sampling of edge segments.

#include <edge/segment_sampler.hpp>

#include <gtest/gtest.h>

using namespace lsfm;

namespace {

constexpr int COLS = 100;

index_type at(int x, int y) { return static_cast<index_type>(y) * COLS + static_cast<index_type>(x); }

/// Points (x, y) on a horizontal line of n points.
IndexVector horizontal(int n) {
  IndexVector ret;
  for (int i = 0; i != n; ++i) ret.push_back(at(i, 5));
  return ret;
}

/// Two diagonals that meet at (20, 20): down to the right, then up to the right.
IndexVector corner() {
  IndexVector ret;
  for (int i = 0; i <= 20; ++i) ret.push_back(at(i, i));
  for (int i = 21; i <= 40; ++i) ret.push_back(at(i, 40 - i));
  return ret;
}

}  // namespace

TEST(UniformSegmentSamplerTest, SamplesEveryDistancePoints) {
  UniformSegmentSampler<cv::Point> sampler(10, 15);
  sampler.process(horizontal(40), COLS);
  const std::vector<cv::Point> expected{{0, 5}, {10, 5}, {20, 5}, {30, 5}, {39, 5}};
  EXPECT_EQ(sampler.points(), expected);
  ASSERT_EQ(sampler.segments().size(), 1U);
  EXPECT_EQ(sampler.segments()[0].begin(), 0U);
  EXPECT_EQ(sampler.segments()[0].end(), 5U);
}

TEST(UniformSegmentSamplerTest, LeavesOutShortAndEmptySegments) {
  UniformSegmentSampler<cv::Point> sampler(10, 15);
  sampler.processV(std::vector<IndexVector>{horizontal(14), horizontal(15)}, COLS);
  EXPECT_EQ(sampler.segments().size(), 1U);

  sampler.minPoints(0);
  sampler.process(IndexVector(), COLS);
  EXPECT_TRUE(sampler.points().empty());
  EXPECT_TRUE(sampler.segments().empty());
}

TEST(UniformSegmentSamplerTest, TakesColumnsFromAnImageAndLeavesOutTheEndOfAClosedSegment) {
  UniformSegmentSampler<index_type> sampler(10, 15);
  const IndexVector points = horizontal(40);
  const cv::Mat image(10, COLS, CV_8U);
  sampler.process(EdgeSegmentVector{EdgeSegment(0, 20), EdgeSegment(20, 40, ES_CLOSED)}, points, image);
  EXPECT_EQ(sampler.points(), (IndexVector{at(0, 5), at(10, 5), at(19, 5), at(20, 5), at(30, 5)}));
  ASSERT_EQ(sampler.segments().size(), 2U);
  EXPECT_EQ(sampler.segments()[1].begin(), 3U);
  EXPECT_TRUE(sampler.segments()[1].closed());
}

TEST(AdaptiveSegmentSamplerTest, SplitsAtTheCornerForEveryPointType) {
  const IndexVector points = corner();
  AdaptiveSegmentSampler<cv::Point> pixels;
  pixels.process(points, COLS);
  EXPECT_EQ(pixels.points(), (std::vector<cv::Point>{{0, 0}, {20, 20}, {40, 0}}));

  AdaptiveSegmentSampler<index_type> indices;
  indices.process(points.begin(), points.end(), COLS);
  EXPECT_EQ(indices.points(), (IndexVector{at(0, 0), at(20, 20), at(40, 0)}));

  AdaptiveSegmentSampler<Vec2i> vectors;
  vectors.process(points, COLS);
  ASSERT_EQ(vectors.points().size(), 3U);
  EXPECT_EQ(vectors.points()[1], Vec2i(20, 20));
}

TEST(AdaptiveSegmentSamplerTest, KeepsAStraightDiagonalWhole) {
  IndexVector points;
  for (int i = 0; i != 40; ++i) points.push_back(at(i, i));
  AdaptiveSegmentSampler<cv::Point> sampler;
  sampler.process(points, COLS);
  EXPECT_EQ(sampler.points(), (std::vector<cv::Point>{{0, 0}, {39, 39}}));
}

TEST(AdaptiveSegmentSamplerTest, SamplesALongStraightPart) {
  AdaptiveSegmentSampler<cv::Point> sampler;
  sampler.value("max_dist", 20);
  EXPECT_EQ(sampler.maxDistance(), 20);
  sampler.process(horizontal(60), COLS);
  EXPECT_EQ(sampler.points(), (std::vector<cv::Point>{{0, 5}, {20, 5}, {40, 5}, {59, 5}}));
}

TEST(SegmentSamplerTest, SamplesEveryPointOnce) {
  std::vector<cv::Point> expected;
  for (int i = 0; i != 15; ++i) expected.emplace_back(i, 5);
  UniformSegmentSampler<cv::Point> uniform(1, 1);
  uniform.process(horizontal(15), COLS);
  EXPECT_EQ(uniform.points(), expected);
  uniform.process(horizontal(1), COLS);
  EXPECT_EQ(uniform.points(), (std::vector<cv::Point>{{0, 5}}));

  AdaptiveSegmentSampler<cv::Point> adaptive(1, 1);
  adaptive.process(horizontal(15), COLS);
  EXPECT_EQ(adaptive.points(), expected);
  adaptive.process(horizontal(1), COLS);
  EXPECT_EQ(adaptive.points(), (std::vector<cv::Point>{{0, 5}}));
}

TEST(SegmentSamplerTest, OptionsOutOfRangeAreRaisedToTheSmallestValue) {
  UniformSegmentSampler<cv::Point> uniform(0, 15);
  EXPECT_EQ(uniform.distance(), 1);
  uniform.value("distance", -3);
  EXPECT_EQ(uniform.distance(), 1);

  AdaptiveSegmentSampler<cv::Point> adaptive(100, 15, -1);
  EXPECT_EQ(adaptive.errorDistance(), 0);
  adaptive.value("err_dist", -1.0);
  EXPECT_EQ(adaptive.errorDistance(), 0);
  adaptive.process(horizontal(40), COLS);
  EXPECT_EQ(adaptive.points(), (std::vector<cv::Point>{{0, 5}, {39, 5}}));
}
