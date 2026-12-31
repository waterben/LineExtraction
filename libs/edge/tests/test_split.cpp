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

namespace {

/// @brief Magnitude and magnitude maximum of a gradient result, as ExtRamerSplit::setup() reads them.
struct Response {
  cv::Mat mag;
  short max;
  cv::Mat magnitude() const { return mag; }
  short magMax() const { return max; }
};

typedef lsfm::ExtSplitCheck<float, short, Vec2i> ShortCheck;

/// @brief A check with the largest distance of 3 in the middle of a chord of length 40.
bool splitsInTheMiddle(float mag_max, const cv::Mat& mag) {
  return ShortCheck::check(3.f, 1.f, 2.f, Vec2i(20, 2), Vec2i(0, 2), Vec2i(40, 2), 10.f, 6.f,
                           static_cast<ShortCheck::float_type>(mag_max), mag);
}

}  // namespace

// The rows of an image that is a part of a larger one are not adjacent in memory.
TEST(ExtSplitCheckTest, ReadsTheNeighborhoodByRows) {
  cv::Mat parent(10, 100, CV_16SC1, cv::Scalar(0));
  cv::Mat part = parent(cv::Rect(0, 0, 41, 5));
  part(cv::Rect(19, 1, 3, 3)).setTo(1000);
  const cv::Mat copy = part.clone();
  ASSERT_FALSE(part.isContinuous());

  EXPECT_EQ(splitsInTheMiddle(9500.f, part), splitsInTheMiddle(9500.f, copy));
  EXPECT_FALSE(splitsInTheMiddle(70000.f, part));
  EXPECT_TRUE(splitsInTheMiddle(9000.f, part));
}

// Seven times the largest magnitude does not fit into the magnitude type.
TEST(ExtRamerSplitTest, KeepsAMagnitudeMaximumThatTheMagnitudeTypeCannotHold) {
  lsfm::ExtRamerSplit<lsfm::NoMerge<ShortCheck>> split(2.f, 2, 6.f);
  Response response{cv::Mat(40, 120, CV_16SC1, cv::Scalar(1000)), 10000};
  split.setup(response, response);

  // two straight halves that meet 3 pixels off the chord between the ends
  Points points;
  for (int x = 10; x <= 110; ++x) points.emplace_back(x, 10 + 3 - (3 * std::abs(x - 60)) / 50);
  const EdgeSegmentVector in{EdgeSegment(0, points.size())};
  EdgeSegmentVector out;
  split.apply(in, points, out);

  EXPECT_EQ(out.size(), 1u);
}
