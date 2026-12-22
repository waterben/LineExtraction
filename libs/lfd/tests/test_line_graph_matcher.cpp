//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_graph_matcher.cpp
/// @brief Tests of the descriptor that describes a segment by the segments around it.

#include <geometry/line.hpp>
#include <geometry/point.hpp>
#include <lfd/LineGraphDescriptor.hpp>
#include <lsd/line_graph.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <random>
#include <stdexcept>
#include <vector>

namespace {

/// A segment from its first point to its second, as its graph edge sees it.
struct Directed {
  double x1{0};
  double y1{0};
  double x2{0};
  double y2{0};
};

/// Segments and their graph, built from directed segments.
template <class FT>
struct Scene {
  std::vector<lsfm::LineSegment<FT>> segments{};
  lsfm::LineGraph<FT> graph{};
};

/// Stores segment i with swapped end points and a reversed edge where swapped(i) is true.
template <class FT, class Swapped>
Scene<FT> makeScene(const std::vector<Directed>& directed, Swapped swapped) {
  Scene<FT> scene;
  std::vector<lsfm::LineEdge<FT>> edges(directed.size());
  for (std::size_t i = 0; i != directed.size(); ++i) {
    const Directed& d = directed[i];
    const lsfm::Vec2<FT> from(static_cast<FT>(d.x1), static_cast<FT>(d.y1));
    const lsfm::Vec2<FT> to(static_cast<FT>(d.x2), static_cast<FT>(d.y2));
    edges[i].reversed = swapped(i);
    scene.segments.emplace_back(edges[i].reversed ? to : from, edges[i].reversed ? from : to);
  }
  scene.graph = lsfm::LineGraph<FT>({}, edges, {});
  return scene;
}

template <class FT = double>
Scene<FT> makeScene(const std::vector<Directed>& directed) {
  return makeScene<FT>(directed, [](std::size_t) { return false; });
}

/// The segment of a given length around (x, y) in the direction of an angle in degrees.
Directed around(double x, double y, double degrees, double length) {
  const double angle = degrees * std::numbers::pi / 180;
  const double dx = std::cos(angle) * length / 2, dy = std::sin(angle) * length / 2;
  return {x - dx, y - dy, x + dx, y + dy};
}

std::vector<Directed> randomSegments(std::size_t count, unsigned int seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> position(0, 200), degrees(0, 360), length(10, 40);
  std::vector<Directed> ret;
  ret.reserve(count);
  for (std::size_t i = 0; i != count; ++i) {
    const double x = position(rng), y = position(rng), angle = degrees(rng);
    ret.push_back(around(x, y, angle, length(rng)));
  }
  return ret;
}

/// Turns segments about the origin and moves them.
std::vector<Directed> moved(const std::vector<Directed>& segments, double degrees, double tx, double ty) {
  const double angle = degrees * std::numbers::pi / 180;
  const double c = std::cos(angle), s = std::sin(angle);
  std::vector<Directed> ret;
  ret.reserve(segments.size());
  for (const Directed& d : segments)
    ret.push_back(
        {c * d.x1 - s * d.y1 + tx, s * d.x1 + c * d.y1 + ty, c * d.x2 - s * d.y2 + tx, s * d.x2 + c * d.y2 + ty});
  return ret;
}

template <class FT = double>
cv::Mat describe(const Scene<FT>& scene, const lsfm::LineGraphDescriptorOptions<FT>& options = {}) {
  return lsfm::LineGraphDescriptor<FT>(options).compute(scene.segments, scene.graph);
}

double distance(const cv::Mat& a, int row_a, const cv::Mat& b, int row_b) {
  return cv::norm(a.row(row_a), b.row(row_b), cv::NORM_L2);
}

template <class FT>
void expectSameRowsInMovedViews(double tolerance) {
  const std::vector<Directed> segments = randomSegments(60, 7);
  const cv::Mat reference = describe(makeScene<FT>(segments, [](std::size_t i) { return i % 3 == 0; }));
  ASSERT_EQ(reference.rows, 60);
  ASSERT_EQ(reference.cols, 192);
  ASSERT_EQ(reference.type(), CV_32F);
  for (int i = 0; i != reference.rows; ++i) EXPECT_NEAR(cv::norm(reference.row(i)), 1, 1e-5) << "segment " << i;

  for (const double degrees : {17.0, 90.0, 180.0, 263.0}) {
    // Other segments are stored with swapped end points than in the reference.
    const auto scene = makeScene<FT>(moved(segments, degrees, 35, -12), [](std::size_t i) { return i % 2 == 0; });
    const cv::Mat rows = describe(scene);
    ASSERT_EQ(rows.size(), reference.size());
    for (int i = 0; i != rows.rows; ++i)
      EXPECT_LT(distance(reference, i, rows, i), tolerance) << "segment " << i << " at " << degrees << " degrees";
  }
}

TEST(LineGraphDescriptor, IgnoresRotationAndTranslation) {
  expectSameRowsInMovedViews<double>(1e-5);
  expectSameRowsInMovedViews<float>(2e-2);
}

TEST(LineGraphDescriptor, TakesTheDirectionFromTheGraph) {
  const std::vector<Directed> segments = randomSegments(30, 11);
  Scene<double> scene = makeScene(segments);
  const cv::Mat rows = describe(scene);

  std::vector<lsfm::LineEdge<double>> edges = scene.graph.edges();
  edges[0].reversed = true;
  scene.graph = lsfm::LineGraph<double>({}, edges, {});
  EXPECT_GT(distance(rows, 0, describe(scene), 0), 0.1);
}

TEST(LineGraphDescriptor, TellsEqualLookingSegmentsApart) {
  // All segments have the same length and direction, only their surroundings differ.
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> position(0, 200), noise(-0.3, 0.3);
  std::vector<Directed> first, second;
  for (int i = 0; i != 30; ++i) {
    const double x = position(rng), y = position(rng);
    first.push_back(around(x, y, 0, 20));
  }
  for (const Directed& d : first)
    second.push_back({d.x1 + noise(rng), d.y1 + noise(rng), d.x2 + noise(rng), d.y2 + noise(rng)});

  const cv::Mat a = describe(makeScene(first));
  const cv::Mat b = describe(makeScene(moved(second, 40, 20, 30)));
  double same = 0, other = 0;
  for (int i = 0; i != a.rows; ++i) {
    for (int j = 0; j != b.rows; ++j) {
      if (i == j) continue;
      EXPECT_LT(distance(a, i, b, i), distance(a, i, b, j)) << "segments " << i << " and " << j;
      other += distance(a, i, b, j);
    }
    same += distance(a, i, b, i);
  }
  EXPECT_LT(same / a.rows, 0.25 * other / (a.rows * (a.rows - 1)));
}

TEST(LineGraphDescriptor, SharesOneNeighborBetweenBins) {
  lsfm::LineGraphDescriptorOptions<double> options;
  options.rings = 1;
  options.position_bins = 4;
  options.direction_bins = 4;
  // The neighbor lies 22.5 degrees off the first segment and is turned by 90.
  const double angle = std::numbers::pi / 8;
  const cv::Mat rows =
      describe(makeScene({around(0, 0, 0, 20), around(20 * std::cos(angle), 20 * std::sin(angle), 90, 20)}), options);
  ASSERT_EQ(rows.rows, 2);
  ASSERT_EQ(rows.cols, 16);

  // Columns are position bin * 4 + direction bin. Seen from the first segment,
  // the neighbor is at position 0.25 and direction 1; seen from the second, the
  // first is at position 1.25 and direction 3.
  cv::Mat expected(2, 16, CV_32F, cv::Scalar(0));
  expected.at<float>(0, 1) = static_cast<float>(std::sqrt(0.75));
  expected.at<float>(0, 5) = 0.5F;
  expected.at<float>(1, 7) = static_cast<float>(std::sqrt(0.75));
  expected.at<float>(1, 11) = 0.5F;
  EXPECT_LT(cv::norm(rows, expected, cv::NORM_INF), 1e-6) << rows;
}

TEST(LineGraphDescriptor, WeighsNeighborsByTheRootOfTheirLength) {
  lsfm::LineGraphDescriptorOptions<double> options;
  options.rings = 1;
  options.position_bins = 4;
  options.direction_bins = 1;
  const cv::Mat rows = describe(makeScene({around(0, 0, 0, 20), around(30, 0, 90, 16), around(0, 30, 0, 64)}), options);
  // Weights 4 and 8, then the square root and unit length.
  EXPECT_NEAR(rows.at<float>(0, 0), std::sqrt(1.0 / 3), 1e-6);
  EXPECT_NEAR(rows.at<float>(0, 1), std::sqrt(2.0 / 3), 1e-6);
  EXPECT_EQ(rows.at<float>(0, 2), 0.F);
  EXPECT_EQ(rows.at<float>(0, 3), 0.F);
}

TEST(LineGraphDescriptor, PutsNeighborsIntoRingsByDistance) {
  lsfm::LineGraphDescriptorOptions<double> options;
  options.position_bins = 1;
  options.direction_bins = 1;
  // Rings end at 25, 50 and 100 pixels. A distance of 1 or less does not count.
  const struct {
    double distance{0};
    int ring{0};
  } cases[] = {{0.5, -1}, {2, 0}, {24, 0}, {26, 1}, {49, 1}, {51, 2}, {99, 2}, {101, -1}};
  for (const auto& c : cases) {
    const cv::Mat rows = describe(makeScene({around(0, 0, 0, 20), around(c.distance, 0, 0, 20)}), options);
    for (int ring = 0; ring != 3; ++ring)
      EXPECT_EQ(rows.at<float>(0, ring), ring == c.ring ? 1.F : 0.F) << "distance " << c.distance;
  }
}

TEST(LineGraphDescriptor, ReturnsNoRowsForNoSegments) {
  const cv::Mat rows = describe(makeScene({}));
  EXPECT_EQ(rows.rows, 0);
  EXPECT_EQ(rows.cols, 192);
  EXPECT_EQ(rows.type(), CV_32F);
}

TEST(LineGraphDescriptor, LeavesALoneSegmentZero) {
  const cv::Mat rows = describe(makeScene({around(50, 50, 30, 20)}));
  ASSERT_EQ(rows.rows, 1);
  EXPECT_EQ(cv::countNonZero(rows), 0);
}

TEST(LineGraphDescriptor, DoesNotCountShortSegments) {
  std::vector<Directed> segments = randomSegments(20, 5);
  const cv::Mat rows = describe(makeScene(segments));
  segments.push_back(around(100, 100, 45, 7.9));
  const cv::Mat with_short = describe(makeScene(segments));
  ASSERT_EQ(with_short.rows, 21);
  EXPECT_EQ(cv::norm(rows, with_short.rowRange(0, 20), cv::NORM_INF), 0);
  // The short segment is still described.
  EXPECT_NEAR(cv::norm(with_short.row(20)), 1, 1e-5);
}

TEST(LineGraphDescriptor, SkipsSegmentsWithoutGeometry) {
  lsfm::LineGraphDescriptorOptions<double> options;
  options.min_length = 0;
  std::vector<Directed> segments = randomSegments(20, 9);
  const cv::Mat rows = describe(makeScene(segments), options);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  segments.push_back({nan, 100, 120, 100});
  segments.push_back({100, 100, inf, 100});
  segments.push_back({100, 100, 100, 100});
  const cv::Mat with_bad = describe(makeScene(segments), options);
  ASSERT_EQ(with_bad.rows, 23);
  EXPECT_TRUE(cv::checkRange(with_bad));
  EXPECT_EQ(cv::norm(rows, with_bad.rowRange(0, 20), cv::NORM_INF), 0);
  EXPECT_EQ(cv::countNonZero(with_bad.rowRange(20, 23)), 0);
}

TEST(LineGraphDescriptor, RejectsAGraphOfOtherSegments) {
  const Scene<double> scene = makeScene(randomSegments(3, 1));
  const lsfm::LineGraphDescriptor<double> descriptor;
  EXPECT_THROW((void)descriptor.compute(scene.segments, lsfm::LineGraph<double>()), std::invalid_argument);
  EXPECT_THROW((void)descriptor.compute({}, scene.graph), std::invalid_argument);
}

TEST(LineGraphDescriptor, RejectsBadOptions) {
  using Options = lsfm::LineGraphDescriptorOptions<double>;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const int huge = std::numeric_limits<int>::max();
  const std::vector<Options> bad = {{1, 3, 8, 8, 8},     {nan, 3, 8, 8, 8},    {inf, 3, 8, 8, 8},   {100, 0, 8, 8, 8},
                                    {100, 3, 0, 8, 8},   {100, 3, 8, 0, 8},    {100, 3, 8, 8, -1},  {100, 3, 8, 8, nan},
                                    {100, 3, 8, 8, inf}, {100, 2, huge, 1, 8}, {100, 2, 8, huge, 8}};
  for (std::size_t i = 0; i != bad.size(); ++i)
    EXPECT_THROW(lsfm::LineGraphDescriptor<double>{bad[i]}, std::invalid_argument) << "case " << i;

  const lsfm::LineGraphDescriptor<double> descriptor(Options{50, 2, 4, 6, 0});
  EXPECT_EQ(descriptor.size(), 48U);
  EXPECT_EQ(descriptor.options().direction_bins, 6);
}

}  // namespace
