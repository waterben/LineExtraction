//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_split.cpp
/// @brief Unit tests for the splitting of edge segments into straight parts.

#include <edge/split.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

using lsfm::EdgeSegment;
using lsfm::EdgeSegmentVector;
using lsfm::Vec2i;

namespace {

typedef std::vector<Vec2i> Points;

/// @brief Points on two straight arms that meet at a right angle.
/// The first arm holds the points 0 to 20, the second the points 21 to 40.
Points corner() {
  Points points;
  for (int i = 0; i <= 20; ++i) points.emplace_back(i, 0);
  for (int i = 1; i <= 20; ++i) points.emplace_back(20, i);
  return points;
}

/// @brief Largest number of rows and columns one part spans in its narrow direction.
/// It is 0 for a part on one arm of the corner.
int width(const Points& points, const EdgeSegment& seg) {
  int min_x = points[seg.begin()].x(), max_x = min_x, min_y = points[seg.begin()].y(), max_y = min_y;
  for (size_t i = seg.begin(); i != seg.end(); ++i) {
    min_x = std::min(min_x, points[i].x());
    max_x = std::max(max_x, points[i].x());
    min_y = std::min(min_y, points[i].y());
    max_y = std::max(max_y, points[i].y());
  }
  return std::min(max_x - min_x, max_y - min_y);
}

/// @brief Expect the two arms of the corner, up to a few points around it.
void expectTwoArms(const Points& points, const EdgeSegmentVector& out) {
  ASSERT_EQ(out.size(), 2U);
  EXPECT_EQ(out[0].begin(), 0U);
  EXPECT_EQ(out[1].end(), points.size());
  EXPECT_LE(out[0].end(), out[1].begin());
  for (const EdgeSegment& seg : out) {
    EXPECT_GE(seg.size(), 15U);
    EXPECT_LE(width(points, seg), 2);
  }
}

/// @brief Units of five points each, as an edge detector with patterns gives them.
EdgeSegmentVector unitsOf(size_t size) {
  EdgeSegmentVector units;
  for (size_t beg = 0; beg < size; beg += 5) units.emplace_back(beg, std::min(beg + 5, size));
  return units;
}

template <class SPLIT>
void splitsCorner(const SPLIT& split) {
  const Points points = corner();
  EdgeSegmentVector out;
  split.apply(EdgeSegment(0, points.size()), points, out);
  expectTwoArms(points, out);
}

template <class SPLIT>
void splitsCornerOfUnits(const SPLIT& split) {
  const Points points = corner();
  const EdgeSegmentVector units = unitsOf(points.size());
  EdgeSegmentVector out;
  split.apply(EdgeSegment(0, units.size()), units, points, out);
  expectTwoArms(points, out);
}

template <class SPLIT>
void keepsStraightLine(const SPLIT& split) {
  Points points;
  for (int i = 0; i != 30; ++i) points.emplace_back(i, i);
  EdgeSegmentVector out;
  split.apply(EdgeSegment(0, points.size()), points, out);
  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].begin(), 0U);
  EXPECT_EQ(out[0].end(), points.size());

  // the shortest line that is long enough, and one that is a point too short
  split.apply(EdgeSegment(0, 5), points, out);
  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].size(), 5U);
  split.apply(EdgeSegment(0, 4), points, out);
  EXPECT_TRUE(out.empty());
}

/// @brief A zigzag has no straight part, and the search for one must not read past its end.
template <class SPLIT>
void findsNothingInZigzag(const SPLIT& split) {
  Points points;
  for (int i = 0; i != 20; ++i) points.emplace_back(i, i % 2 * 10);
  EdgeSegmentVector out;
  split.apply(EdgeSegment(0, points.size()), points, out);
  EXPECT_TRUE(out.empty());
}

}  // namespace

// one measures the distance to a line, the other to a normal and a centroid
typedef lsfm::LeastSquareSplit<float, Vec2i, true> LineSplit;
typedef lsfm::LeastSquareSplit<float, Vec2i, false> NormalSplit;
typedef lsfm::AdaptiveLeastSquareSplit<float, Vec2i> Adaptive;

TEST(SplitTest, LeastSquareSplitsAtCorner) {
  splitsCorner(LineSplit(1.0F, 5));
  splitsCorner(NormalSplit(1.0F, 5));
}

TEST(SplitTest, LeastSquareSplitsUnitsAtCorner) {
  splitsCornerOfUnits(LineSplit(1.0F, 5));
  splitsCornerOfUnits(NormalSplit(1.0F, 5));
  // two units for the first fit
  splitsCornerOfUnits(LineSplit(1.0F, 8));
  splitsCornerOfUnits(NormalSplit(1.0F, 8));
}

TEST(SplitTest, LeastSquareKeepsStraightLine) {
  keepsStraightLine(LineSplit(1.0F, 5));
  keepsStraightLine(NormalSplit(1.0F, 5));
}

TEST(SplitTest, LeastSquareFindsNothingInZigzag) {
  findsNothingInZigzag(LineSplit(1.0F, 5));
  findsNothingInZigzag(NormalSplit(1.0F, 5));
}

TEST(SplitTest, AdaptiveSplitsAtCorner) {
  splitsCorner(Adaptive(1.0F, 5));
  splitsCornerOfUnits(Adaptive(1.0F, 5));
  splitsCornerOfUnits(Adaptive(1.0F, 8));
}

TEST(SplitTest, AdaptiveKeepsStraightLine) { keepsStraightLine(Adaptive(1.0F, 5)); }

TEST(SplitTest, AdaptiveFindsNothingInZigzag) { findsNothingInZigzag(Adaptive(1.0F, 5)); }
