//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************

#include <algorithm/ground_truth_match.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

using namespace lsfm;

namespace {

LineSegment2d segment(double x1, double y1, double x2, double y2) {
  return LineSegment2d(cv::Point2d(x1, y1), cv::Point2d(x2, y2));
}

/// Number of matches of one line with one truth line.
std::size_t matches(const LineSegment2d& truth, const LineSegment2d& line, const GroundTruthCriteria& criteria = {}) {
  return match_ground_truth({truth}, {line}, criteria).size();
}

const LineSegment2d AXIS = segment(0, 0, 10, 0);

// =============================================================================
// Values of one pair
// =============================================================================

TEST(CompareToTruthTest, ParallelLineBesideTheTruthLine) {
  const auto above = compare_to_truth(AXIS, segment(0, 1, 10, 1));
  EXPECT_DOUBLE_EQ(above.error, 1.0);
  EXPECT_DOUBLE_EQ(above.angle_diff, 0.0);
  EXPECT_DOUBLE_EQ(above.length_diff, 0.0);
  EXPECT_DOUBLE_EQ(above.dist_start, 1.0);
  EXPECT_DOUBLE_EQ(above.dist_end, 1.0);
  EXPECT_EQ(matches(AXIS, segment(0, 1, 10, 1)), 1u);
}

TEST(CompareToTruthTest, DistancesOfOnePairAreSigned) {
  const auto below = compare_to_truth(AXIS, segment(0, -1, 8, -1));
  EXPECT_DOUBLE_EQ(below.error, 1.0);
  EXPECT_DOUBLE_EQ(below.length_diff, 2.0);
  EXPECT_DOUBLE_EQ(below.dist_start, -1.0);
  EXPECT_DOUBLE_EQ(below.dist_end, -1.0);
}

TEST(CompareToTruthTest, CrossingLineTakesTheWeightedValueOfTheTwoParts) {
  // Crosses at x = 2.5: 2.5 px at a distance of up to 1, 7.5 px at up to 3.
  const auto values = compare_to_truth(AXIS, segment(0, -1, 10, 3));
  EXPECT_NEAR(values.error, (1 * 2.5 + 3 * 7.5) / (2 * 10.0), 1e-12);
  EXPECT_NEAR(values.angle_diff, std::atan(0.4) * 180 / CV_PI, 1e-12);
  EXPECT_NEAR(values.length_diff, 10 - std::sqrt(116.0), 1e-12);
  EXPECT_NEAR(values.dist_start, -1.0, 1e-12);
  EXPECT_NEAR(values.dist_end, 3.0, 1e-12);
}

TEST(CompareToTruthTest, PerpendicularCrossingHasNoErrorValue) {
  // Both ends project onto the crossing point, so the two parts have no length.
  const LineSegment2d across = segment(5, -1, 5, 1);
  EXPECT_TRUE(std::isnan(compare_to_truth(AXIS, across).error));
  EXPECT_EQ(matches(AXIS, across, {std::nullopt, std::nullopt, 1.0}), 0u);
  EXPECT_EQ(matches(AXIS, across, {1.5, std::nullopt, std::nullopt}), 1u);
}

// =============================================================================
// Angle between orientations
// =============================================================================

TEST(CompareToTruthTest, OppositeDirectionsHaveNoAngleBetweenThem) {
  const LineSegment2d back = segment(10, 0, 0, 0);
  EXPECT_NEAR(compare_to_truth(AXIS, back).angle_diff, 0.0, 1e-12);
  EXPECT_NEAR(compare_to_truth(back, AXIS).angle_diff, 0.0, 1e-12);
  EXPECT_EQ(matches(AXIS, back), 1u);
  EXPECT_EQ(matches(back, AXIS), 1u);
}

TEST(CompareToTruthTest, NearlyEqualLinesWithAnglesOfDifferentSigns) {
  const double expected = 2 * std::atan(0.001) * 180 / CV_PI;
  // Angles just below and above 0 degrees.
  EXPECT_NEAR(compare_to_truth(segment(0, 0.01, 10, 0), segment(0, 0, 10, 0.01)).angle_diff, expected, 1e-9);
  // Angles just below 180 and just above -180 degrees.
  EXPECT_NEAR(compare_to_truth(segment(10, 0, 0, 0.01), segment(10, 0.01, 0, 0)).angle_diff, expected, 1e-9);
  EXPECT_EQ(matches(segment(0, 0.01, 10, 0), segment(0, 0, 10, 0.01)), 1u);
}

TEST(CompareToTruthTest, AngleIsAtMost90Degrees) {
  EXPECT_NEAR(compare_to_truth(AXIS, segment(0, 0, 0, 10)).angle_diff, 90.0, 1e-9);
  EXPECT_NEAR(compare_to_truth(AXIS, segment(0, 10, 0, 0)).angle_diff, 90.0, 1e-9);
  const double x = 10 * std::cos(150 * CV_PI / 180), y = 10 * std::sin(150 * CV_PI / 180);
  EXPECT_NEAR(compare_to_truth(AXIS, segment(0, 0, x, y)).angle_diff, 30.0, 1e-9);
  EXPECT_NEAR(compare_to_truth(AXIS, segment(0, 0, x, -y)).angle_diff, 30.0, 1e-9);
}

// =============================================================================
// Matching
// =============================================================================

TEST(MatchGroundTruthTest, DefaultCriteria) {
  const GroundTruthCriteria criteria;
  EXPECT_EQ(criteria.max_distance, std::optional<double>(1.5));
  EXPECT_EQ(criteria.max_angle, std::optional<double>(4.0));
  EXPECT_EQ(criteria.max_error, std::optional<double>(1.0));
}

TEST(MatchGroundTruthTest, DistanceCheckLeftOut) {
  // Ends 2 px away on both sides: 2.3 degrees and an error of 1.
  const LineSegment2d truth = segment(0, 0, 100, 0), line = segment(0, -2, 100, 2);
  EXPECT_EQ(matches(truth, line), 0u);
  EXPECT_EQ(matches(truth, line, {std::nullopt, 4.0, 1.0}), 1u);
  // A line 3 px away, without the error check.
  EXPECT_EQ(matches(AXIS, segment(0, 3, 10, 3), {std::nullopt, 4.0, std::nullopt}), 1u);
}

TEST(MatchGroundTruthTest, AngleCheckLeftOut) {
  // Ends 1 px away on both sides: 11 degrees and an error of 0.5.
  const LineSegment2d line = segment(0, -1, 10, 1);
  EXPECT_EQ(matches(AXIS, line), 0u);
  EXPECT_EQ(matches(AXIS, line, {1.5, std::nullopt, 1.0}), 1u);
}

TEST(MatchGroundTruthTest, ErrorCheckLeftOut) {
  const LineSegment2d line = segment(0, 1.2, 10, 1.2);
  EXPECT_EQ(matches(AXIS, line), 0u);
  EXPECT_EQ(matches(AXIS, line, {1.5, 4.0, std::nullopt}), 1u);
}

TEST(MatchGroundTruthTest, BothEndsMustBeNear) {
  const LineSegment2d truth = segment(0, 0, 100, 0);
  EXPECT_EQ(matches(truth, segment(0, 0, 100, 2), {1.5, std::nullopt, std::nullopt}), 0u);
  EXPECT_EQ(matches(truth, segment(0, 2, 100, 0), {1.5, std::nullopt, std::nullopt}), 0u);
}

TEST(MatchGroundTruthTest, EveryLineForEveryTruthLineInOrder) {
  const std::vector<LineSegment2d> truth = {AXIS, segment(0, 20, 10, 20)};
  const std::vector<LineSegment2d> lines = {segment(0, 20.5, 10, 20.5), segment(0, -0.5, 10, -0.5),
                                            segment(0, 100, 10, 100), segment(0, 0.25, 10, 0.25)};
  const auto result = match_ground_truth(truth, lines);
  ASSERT_EQ(result.size(), 3u);
  EXPECT_EQ(result[0].truth, 0u);
  EXPECT_EQ(result[0].line, 1u);
  EXPECT_EQ(result[1].truth, 0u);
  EXPECT_EQ(result[1].line, 3u);
  EXPECT_EQ(result[2].truth, 1u);
  EXPECT_EQ(result[2].line, 0u);
  // The end distances of a match carry no sign.
  EXPECT_DOUBLE_EQ(result[0].values.dist_start, 0.5);
  EXPECT_DOUBLE_EQ(result[0].values.dist_end, 0.5);
  EXPECT_DOUBLE_EQ(result[0].values.error, 0.5);
}

TEST(MatchGroundTruthTest, MoreMatchesThanAllowedAreRefused) {
  const std::vector<LineSegment2d> twice = {AXIS, AXIS};
  EXPECT_EQ(match_ground_truth(twice, twice, {}, 4).size(), 4u);
  EXPECT_THROW(match_ground_truth(twice, twice, {}, 3), std::length_error);
}

TEST(MatchGroundTruthTest, EmptySets) {
  EXPECT_TRUE(match_ground_truth({}, {AXIS}).empty());
  EXPECT_TRUE(match_ground_truth({AXIS}, {}).empty());
}

}  // namespace
