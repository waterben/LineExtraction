//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_graph_matcher.cpp
/// @brief Tests of the descriptor that describes a segment by the segments around it, and of the matcher of two
/// line graphs.

#include <geometry/line.hpp>
#include <geometry/point.hpp>
#include <lfd/LineGraphDescriptor.hpp>
#include <lfd/LineGraphMatcher.hpp>
#include <lsd/line_graph.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <numeric>
#include <random>
#include <set>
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

std::vector<Directed> randomSegments(std::size_t count, unsigned int seed, double shortest = 10) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> position(0, 200), degrees(0, 360), length(shortest, 40);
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

TEST(LineGraphDescriptor, DescribesChosenSegmentsByAllOthers) {
  const Scene<double> scene = makeScene(randomSegments(20, 13));
  const lsfm::LineGraphDescriptor<double> descriptor;
  const cv::Mat all = descriptor.compute(scene.segments, scene.graph);
  const cv::Mat some = descriptor.compute(scene.segments, scene.graph, {7, 2});
  ASSERT_EQ(some.rows, 2);
  EXPECT_EQ(cv::norm(some.row(0), all.row(7), cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(some.row(1), all.row(2), cv::NORM_INF), 0);
  EXPECT_THROW((void)descriptor.compute(scene.segments, scene.graph, {20}), std::out_of_range);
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

/// Appearance rows that are all the same.
cv::Mat equalRows(std::size_t count) { return {static_cast<int>(count), 8, CV_32F, cv::Scalar(std::sqrt(0.125))}; }

/// Appearance rows of unit length that are all different.
cv::Mat randomRows(std::size_t count, unsigned int seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<float> value(0, 1);
  cv::Mat rows(static_cast<int>(count), 16, CV_32F);
  for (int i = 0; i != rows.rows; ++i) {
    for (int c = 0; c != rows.cols; ++c) rows.at<float>(i, c) = value(rng);
    cv::normalize(rows.row(i), rows.row(i));
  }
  return rows;
}

/// A second view of some segments: changed, moved a little and in another order.
struct SecondView {
  std::vector<Directed> segments{};
  /// Position of segment i of the first view in the second one.
  std::vector<std::size_t> to{};
};

/// Maps the end points by a 2x3 matrix, adds up to noise pixels and shuffles.
SecondView secondView(const std::vector<Directed>& first,
                      const cv::Matx23d& map,
                      double noise,
                      unsigned int seed = 17) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> offset(-noise, noise);
  SecondView view;
  view.to.resize(first.size());
  std::iota(view.to.begin(), view.to.end(), std::size_t{0});
  std::shuffle(view.to.begin(), view.to.end(), rng);
  view.segments.resize(first.size());
  for (std::size_t i = 0; i != first.size(); ++i) {
    const Directed& d = first[i];
    const cv::Vec2d from = map * cv::Vec3d(d.x1, d.y1, 1), to = map * cv::Vec3d(d.x2, d.y2, 1);
    view.segments[view.to[i]] = {from[0] + offset(rng), from[1] + offset(rng), to[0] + offset(rng),
                                 to[1] + offset(rng)};
  }
  return view;
}

/// Turns by an angle in degrees about the origin and moves.
cv::Matx23d turned(double degrees, double tx, double ty) {
  const double angle = degrees * std::numbers::pi / 180;
  return {std::cos(angle), -std::sin(angle), tx, std::sin(angle), std::cos(angle), ty};
}

/// Reorders rows of the first view as the second view has its segments.
cv::Mat reordered(const cv::Mat& rows, const std::vector<std::size_t>& to) {
  cv::Mat ret = rows.clone();
  for (std::size_t i = 0; i != to.size(); ++i) rows.row(static_cast<int>(i)).copyTo(ret.row(static_cast<int>(to[i])));
  return ret;
}

template <class FT>
lsfm::LineGraphMatches<FT> match(const Scene<FT>& a,
                                 const cv::Mat& rows_a,
                                 const Scene<FT>& b,
                                 const cv::Mat& rows_b,
                                 const lsfm::LineGraphMatcherOptions<FT>& options = {}) {
  return lsfm::LineGraphMatcher<FT>(options).match(a.segments, a.graph, rows_a, b.segments, b.graph, rows_b);
}

/// Distances ascend from at least 0, and nothing is matched twice.
template <class FT>
void expectRanked(const std::vector<lsfm::DescriptorMatch<FT>>& matches) {
  std::set<int> first, second;
  FT last = 0;
  for (const auto& m : matches) {
    EXPECT_GE(m.distance, last);
    last = m.distance;
    EXPECT_TRUE(first.insert(m.queryIdx).second) << "segment " << m.queryIdx << " twice";
    EXPECT_TRUE(second.insert(m.matchIdx).second) << "partner " << m.matchIdx << " twice";
  }
}

/// Number of matches that pair a segment with itself in the second view.
template <class FT>
std::size_t countRight(const std::vector<lsfm::DescriptorMatch<FT>>& matches, const std::vector<std::size_t>& to) {
  return static_cast<std::size_t>(std::count_if(matches.begin(), matches.end(), [&to](const auto& m) {
    const auto i = static_cast<std::size_t>(m.queryIdx);
    return i < to.size() && to[i] == static_cast<std::size_t>(m.matchIdx);
  }));
}

template <class FT>
void expectSameMatches(const std::vector<lsfm::DescriptorMatch<FT>>& a,
                       const std::vector<lsfm::DescriptorMatch<FT>>& b) {
  ASSERT_EQ(a.size(), b.size());
  for (std::size_t i = 0; i != a.size(); ++i) {
    EXPECT_EQ(a[i].queryIdx, b[i].queryIdx) << "match " << i;
    EXPECT_EQ(a[i].matchIdx, b[i].matchIdx) << "match " << i;
    EXPECT_EQ(a[i].distance, b[i].distance) << "match " << i;
  }
}

/// All segments look the same, and every one is a candidate of every other, so
/// that only the support of the neighbors can tell them apart.
template <class FT>
void expectEqualLookingSegmentsToBeMatched() {
  const std::vector<Directed> segments = randomSegments(60, 7, 16);
  const SecondView view = secondView(segments, turned(40, 35, -12), 0.3);
  const auto a = makeScene<FT>(segments, [](std::size_t i) { return i % 3 == 0; });
  const auto b = makeScene<FT>(view.segments, [](std::size_t i) { return i % 2 == 0; });
  const cv::Mat rows = equalRows(segments.size());

  lsfm::LineGraphMatcherOptions<FT> options;
  options.context_weight = 0;
  options.candidates = 60;
  const lsfm::LineGraphMatches<FT> matches = match(a, rows, b, rows, options);
  expectRanked(matches.lines);
  EXPECT_GE(countRight(matches.lines, view.to), 58U);
  EXPECT_EQ(countRight(matches.lines, view.to), matches.lines.size());
  EXPECT_TRUE(matches.nodes.empty());
}

TEST(LineGraphMatcher, TellsEqualLookingSegmentsApart) {
  expectEqualLookingSegmentsToBeMatched<float>();
  expectEqualLookingSegmentsToBeMatched<double>();
}

TEST(LineGraphMatcher, ChoosesCandidatesByTheGraphDescriptor) {
  // Without the descriptor a third of the segments at most would be candidates.
  const std::vector<Directed> segments = randomSegments(60, 23, 16);
  const SecondView view = secondView(segments, turned(110, 5, 80), 0.3);
  const Scene<double> a = makeScene(segments), b = makeScene(view.segments);
  const cv::Mat rows = equalRows(segments.size());
  const auto matches = match(a, rows, b, rows);
  expectRanked(matches.lines);
  EXPECT_GE(countRight(matches.lines, view.to), 58U);
  EXPECT_EQ(countRight(matches.lines, view.to), matches.lines.size());
  // Missing appearance rows and equal ones say the same.
  expectSameMatches(match(a, cv::Mat(), b, cv::Mat()).lines, matches.lines);
}

/// Distance of the match of the first segment after one round. Every segment has a row of its own, so that its
/// distance to the right partner is 0.
double firstDistance(const std::vector<Directed>& first,
                     const std::vector<Directed>& second,
                     const cv::Mat& rows_a,
                     const cv::Mat& rows_b) {
  lsfm::LineGraphMatcherOptions<double> options;
  options.context_weight = 0;
  options.iterations = 1;
  const auto matches = match(makeScene(first), rows_a, makeScene(second), rows_b, options);
  const auto found =
      std::find_if(matches.lines.begin(), matches.lines.end(), [](const auto& m) { return m.queryIdx == 0; });
  if (found == matches.lines.end() || found->matchIdx != 0) return std::numeric_limits<double>::quiet_NaN();
  return found->distance;
}

/// Distance of a match whose neighbors give it a certain support, with the default settings.
double distanceOfSupport(double support) { return -std::log((0.05 + support) / 25.05); }

TEST(LineGraphMatcher, WeighsTheNeighborByItsDirectionAndPlace) {
  const cv::Mat rows = cv::Mat::eye(2, 2, CV_32F);
  const std::vector<Directed> first = {around(0, 0, 20, 30), around(40, 0, 70, 30)};
  // The belief in the neighbor's only good candidate.
  const double belief = 1 / 1.001;
  EXPECT_NEAR(firstDistance(first, first, rows, rows), distanceOfSupport(belief), 1e-5);

  for (const double turn : {-20.0, 10.0, 30.0}) {
    const double error = turn / 15;
    EXPECT_NEAR(firstDistance(first, {first[0], around(40, 0, 70 + turn, 30)}, rows, rows),
                distanceOfSupport(belief * std::exp(-error * error / 2)), 1e-5)
        << "turned by " << turn;
  }
  // The other way round, the neighbor does not fit at all.
  EXPECT_NEAR(firstDistance(first, {first[0], around(40, 0, 250, 30)}, rows, rows), distanceOfSupport(0), 1e-5);

  for (const double shift : {-8.0, 12.0}) {
    const double error = std::abs(shift) / ((40 + 40 + shift) / 2 + 5) / 0.35;
    EXPECT_NEAR(firstDistance(first, {first[0], around(40 + shift, 0, 70, 30)}, rows, rows),
                distanceOfSupport(belief * std::exp(-error * error / 2)), 1e-5)
        << "moved by " << shift;
  }
}

TEST(LineGraphMatcher, SharesTheBeliefBetweenEqualCandidates) {
  const std::vector<Directed> first = {around(0, 0, 20, 30), around(40, 0, 70, 30)};
  // The neighbor is there twice, so each of the two gets half of the belief.
  const std::vector<Directed> second = {first[0], first[1], first[1]};
  const cv::Mat rows_a = cv::Mat::eye(2, 2, CV_32F);
  cv::Mat rows_b;
  cv::vconcat(rows_a, rows_a.row(1), rows_b);
  EXPECT_NEAR(firstDistance(first, second, rows_a, rows_b), distanceOfSupport(1 / 2.001), 1e-5);
}

TEST(LineGraphMatcher, GivesTheSameDistancesHoweverTheImageIsTurned) {
  const std::vector<Directed> segments = randomSegments(30, 25, 16);
  const cv::Mat rows = cv::Mat::eye(30, 30, CV_32F);
  const Scene<double> scene = makeScene(segments);
  lsfm::LineGraphMatcherOptions<double> options;
  options.context_weight = 0;
  const auto byLine = [&](double degrees) {
    std::vector<double> ret(segments.size(), std::numeric_limits<double>::quiet_NaN());
    const auto matches = match(scene, rows, makeScene(moved(segments, degrees, 5, 9)), rows, options);
    for (const auto& m : matches.lines) {
      if (m.queryIdx == m.matchIdx) ret[static_cast<std::size_t>(m.queryIdx)] = m.distance;
    }
    return ret;
  };
  const std::vector<double> reference = byLine(0);
  for (const double degrees : {90.0, 170.0, 275.0}) {
    const std::vector<double> distances = byLine(degrees);
    for (std::size_t i = 0; i != segments.size(); ++i)
      EXPECT_NEAR(distances[i], reference[i], 1e-5) << "segment " << i << " at " << degrees << " degrees";
  }
}

TEST(LineGraphMatcher, KeepsMatchesAmongSegmentsOfOneViewOnly) {
  std::vector<Directed> first = randomSegments(50, 31, 16);
  SecondView view = secondView(first, turned(-25, 10, 20), 0.5);
  for (const Directed& d : randomSegments(15, 32, 16)) first.push_back(d);
  for (const Directed& d : randomSegments(15, 33, 16)) view.segments.push_back(d);
  const auto matches =
      match(makeScene(first), equalRows(first.size()), makeScene(view.segments), equalRows(view.segments.size()));
  expectRanked(matches.lines);
  const std::size_t right = countRight(matches.lines, view.to);
  EXPECT_GE(right, 45U);
  // Few of the segments that are in both views are matched wrongly.
  const auto common =
      std::count_if(matches.lines.begin(), matches.lines.end(), [](const auto& m) { return m.queryIdx < 50; });
  EXPECT_LE(static_cast<std::size_t>(common) - right, 2U);
}

TEST(LineGraphMatcher, MatchesUnderAMildAffineChange) {
  const std::vector<Directed> segments = randomSegments(60, 41, 18);
  const SecondView view = secondView(segments, {1.08, 0.08, 12, -0.05, 0.93, -7}, 0.5);
  const cv::Mat rows = equalRows(segments.size());
  const auto matches = match(makeScene(segments), rows, makeScene(view.segments), rows);
  expectRanked(matches.lines);
  const std::size_t right = countRight(matches.lines, view.to);
  EXPECT_GE(right, 54U);
  EXPECT_LE(matches.lines.size() - right, 2U);
}

/// One node of a graph built by hand.
struct Junction {
  lsfm::LineNodeType type{lsfm::LineNodeType::L};
  bool validated{true};
  std::vector<std::size_t> lines{};
};

/// The graph of some segments with the given nodes.
lsfm::LineGraph<double> withNodes(const lsfm::LineGraph<double>& graph, const std::vector<Junction>& junctions) {
  std::vector<lsfm::LineNode<double>> nodes;
  std::vector<lsfm::LineIncidence<double>> incidences;
  for (const Junction& junction : junctions) {
    lsfm::LineNode<double> node;
    node.type = junction.type;
    node.validated = junction.validated;
    node.first = incidences.size();
    node.count = junction.lines.size();
    nodes.push_back(node);
    for (const std::size_t line : junction.lines) incidences.push_back({line, lsfm::LineNodeRole::Through, 0, 0});
  }
  return {nodes, graph.edges(), incidences};
}

TEST(LineGraphMatcher, MatchesJunctionsOfMatchedSegments) {
  using Type = lsfm::LineNodeType;
  const std::vector<Directed> segments = randomSegments(20, 51, 16);
  const SecondView view = secondView(segments, turned(15, 3, 4), 0.2);
  Scene<double> a = makeScene(segments), b = makeScene(view.segments);
  // One row of its own per segment, so that the line matches are certain.
  const cv::Mat rows_a = cv::Mat::eye(20, 20, CV_32F);
  const cv::Mat rows_b = reordered(rows_a, view.to);

  a.graph = withNodes(a.graph, {{Type::L, true, {0, 1}},
                                {Type::T, true, {2, 3, 4}},
                                {Type::L, false, {5, 6}},
                                {Type::Bend, true, {7, 8}},
                                {Type::L, true, {9, 10}},
                                {Type::X, true, {11, 12}},
                                {Type::Y, true, {14, 15, 16}},
                                // Shares two segments with the junction above and loses.
                                {Type::Corner, true, {14, 15}},
                                // One segment twice is one segment.
                                {Type::Multi, true, {17, 17}}});
  const auto to = [&view](std::initializer_list<std::size_t> lines) {
    std::vector<std::size_t> ret;
    for (const std::size_t line : lines) ret.push_back(view.to[line]);
    return ret;
  };
  // The same junctions in reverse order, with what keeps some of them apart.
  b.graph = withNodes(b.graph, {{Type::Multi, true, to({17, 18})},
                                {Type::Y, true, to({14, 15, 16})},
                                {Type::X, true, to({11, 13})},
                                {Type::Endpoint, true, to({9, 10})},
                                {Type::L, true, to({7, 8})},
                                {Type::L, true, to({5, 6})},
                                {Type::T, true, to({4, 3, 2})},
                                {Type::L, true, to({1, 0})}});

  const auto matches = match(a, rows_a, b, rows_b);
  ASSERT_EQ(matches.lines.size(), segments.size());
  EXPECT_EQ(countRight(matches.lines, view.to), segments.size());
  expectRanked(matches.nodes);
  std::set<std::pair<int, int>> pairs;
  for (const auto& m : matches.nodes) pairs.emplace(m.queryIdx, m.matchIdx);
  EXPECT_EQ(pairs, (std::set<std::pair<int, int>>{{0, 7}, {1, 6}, {6, 1}}));

  // The distance of a junction is the mean of its line matches.
  std::vector<double> of_line(segments.size());
  for (const auto& m : matches.lines) of_line[static_cast<std::size_t>(m.queryIdx)] = m.distance;
  for (const auto& m : matches.nodes) {
    if (m.queryIdx == 0) {
      EXPECT_DOUBLE_EQ(m.distance, (of_line[0] + of_line[1]) / 2);
    }
    if (m.queryIdx == 6) {
      EXPECT_DOUBLE_EQ(m.distance, (of_line[14] + of_line[15] + of_line[16]) / 3);
    }
  }

  lsfm::LineGraphMatcherOptions<double> options;
  options.min_common = 1;
  const auto loose = match(a, rows_a, b, rows_b, options);
  std::set<int> found;
  for (const auto& m : loose.nodes) found.insert(m.queryIdx);
  EXPECT_EQ(found, (std::set<int>{0, 1, 5, 6, 8}));
}

/// Midpoint and direction of a directed segment.
struct Pose {
  double x{0};
  double y{0};
  double angle{0};
};

std::vector<Pose> poses(const std::vector<Directed>& segments) {
  std::vector<Pose> ret;
  ret.reserve(segments.size());
  for (const Directed& d : segments)
    ret.push_back({(d.x1 + d.x2) / 2, (d.y1 + d.y2) / 2, std::atan2(d.y2 - d.y1, d.x2 - d.x1)});
  return ret;
}

/// How well neighbor k of segment i fits segment l beside segment j, with the default settings.
double compatibility(const Pose& i, const Pose& k, const Pose& j, const Pose& l) {
  const double turn = j.angle - i.angle;
  const double dx = k.x - i.x, dy = k.y - i.y;
  const double x = std::cos(turn) * dx - std::sin(turn) * dy, y = std::sin(turn) * dx + std::cos(turn) * dy;
  const double rx = l.x - j.x, ry = l.y - j.y;
  const double angle = std::remainder(k.angle + turn - l.angle, 2 * std::numbers::pi) / (std::numbers::pi / 12);
  const double offset = std::hypot(x - rx, y - ry) / ((std::hypot(dx, dy) + std::hypot(rx, ry)) / 2 + 5) / 0.35;
  const double value = std::exp(-(angle * angle + offset * offset) / 2);
  return value < 1e-3 ? 0 : value;
}

/// The score of every pair of segments as the matcher's description states it, calculated without any shortcut. All
/// segments of the second image are candidates, and all others of the first are neighbors.
cv::Mat directScores(const std::vector<Pose>& a, const std::vector<Pose>& b, const cv::Mat& distance, int iterations) {
  const int rows = distance.rows, cols = distance.cols;
  cv::Mat row_min, column_min;
  cv::reduce(distance, row_min, 1, cv::REDUCE_MIN);
  cv::reduce(distance, column_min, 0, cv::REDUCE_MIN);
  cv::Mat base(rows, cols, CV_64F);
  for (int i = 0; i != rows; ++i)
    for (int j = 0; j != cols; ++j) {
      const double d = distance.at<double>(i, j);
      const double excess = 2 * d - row_min.at<double>(i) - column_min.at<double>(j);
      base.at<double>(i, j) = std::exp(-excess / 0.2 - d / 0.5);
    }

  cv::Mat scores = base.clone();
  for (int round = 0; round != iterations; ++round) {
    cv::Mat row_sum, column_sum, belief(rows, cols, CV_64F);
    cv::reduce(scores, row_sum, 1, cv::REDUCE_SUM);
    cv::reduce(scores, column_sum, 0, cv::REDUCE_SUM);
    for (int i = 0; i != rows; ++i)
      for (int j = 0; j != cols; ++j)
        belief.at<double>(i, j) =
            scores.at<double>(i, j) / (std::max(row_sum.at<double>(i), column_sum.at<double>(j)) + 1e-3);
    for (int i = 0; i != rows; ++i)
      for (int j = 0; j != cols; ++j) {
        double support = 0.05;
        for (int k = 0; k != rows; ++k) {
          double best = 0;
          for (int l = 0; l != cols; ++l)
            if (k != i && l != j)
              best = std::max(best, compatibility(a[static_cast<std::size_t>(i)], a[static_cast<std::size_t>(k)],
                                                  b[static_cast<std::size_t>(j)], b[static_cast<std::size_t>(l)]) *
                                        belief.at<double>(k, l));
          support += best;
        }
        scores.at<double>(i, j) = base.at<double>(i, j) * support;
      }
  }
  return scores;
}

/// Runs a function with a number of OpenCV threads, and puts the old number back. A run that fixes the number, as the
/// one under ThreadSanitizer does because of a race in OpenCV's own pool, keeps it.
template <class Function>
auto withThreads(int threads, Function function) {
  const int before = cv::getNumThreads();
  if (std::getenv("OPENCV_FOR_THREADS_NUM") == nullptr) cv::setNumThreads(threads);
  auto ret = function();
  cv::setNumThreads(before);
  return ret;
}

TEST(LineGraphMatcher, AgreesWithADirectCalculation) {
  // More segments than one block of rows holds, all long enough to be matched in both views, and appearance rows that
  // leave several candidates open.
  const std::vector<Directed> first = randomSegments(45, 91, 30);
  const SecondView view = secondView(first, turned(130, 35, -12), 4);
  const std::size_t count = first.size();
  const cv::Mat rows_a = randomRows(count, 92) * 0.2;
  const cv::Mat rows_b = reordered(rows_a, view.to) + randomRows(count, 93) * 0.2;
  cv::Mat distance(rows_a.rows, rows_b.rows, CV_64F);
  for (int i = 0; i != distance.rows; ++i)
    for (int j = 0; j != distance.cols; ++j)
      distance.at<double>(i, j) = cv::norm(rows_a.row(i), rows_b.row(j), cv::NORM_L2);

  const Scene<double> a = makeScene(first), b = makeScene(view.segments);
  lsfm::LineGraphMatcherOptions<double> options;
  options.context_weight = 0;
  options.candidates = 45;
  options.neighbors = 44;
  for (const int iterations : {1, 5}) {
    options.iterations = iterations;
    const cv::Mat scores = directScores(poses(first), poses(view.segments), distance, iterations);
    const auto matches = withThreads(1, [&] { return match(a, rows_a, b, rows_b, options); });
    EXPECT_GE(matches.lines.size(), 30U);
    for (const auto& m : matches.lines) {
      // A match is the best pair of its row and of its column.
      double row_max = 0, column_max = 0;
      cv::minMaxLoc(scores.row(m.queryIdx), nullptr, &row_max);
      cv::minMaxLoc(scores.col(m.matchIdx), nullptr, &column_max);
      const double score = scores.at<double>(m.queryIdx, m.matchIdx);
      EXPECT_EQ(score, row_max) << "segment " << m.queryIdx;
      EXPECT_EQ(score, column_max) << "segment " << m.queryIdx;
      EXPECT_NEAR(m.distance, -std::log(score / 44.05), 1e-5) << "segment " << m.queryIdx;
    }
    for (const int threads : {2, 4})
      expectSameMatches(withThreads(threads, [&] { return match(a, rows_a, b, rows_b, options); }).lines,
                        matches.lines);
  }
}

TEST(LineGraphMatcher, GivesTheSameMatchesOnAnyNumberOfThreads) {
  // More segments than there are neighbors and candidates, so that both are chosen.
  const std::vector<Directed> first = randomSegments(90, 101, 10);
  const SecondView view = secondView(first, turned(20, 3, 8), 1);
  const Scene<double> a = makeScene(first), b = makeScene(view.segments);
  const cv::Mat rows_a = randomRows(first.size(), 102);
  const cv::Mat rows_b = reordered(rows_a, view.to) + randomRows(first.size(), 103);
  const cv::Mat context = withThreads(1, [&] { return describe(a); });
  const auto matches = withThreads(1, [&] { return match(a, rows_a, b, rows_b); });
  EXPECT_GE(matches.lines.size(), 40U);
  for (const int threads : {2, 4}) {
    EXPECT_EQ(cv::norm(withThreads(threads, [&] { return describe(a); }), context, cv::NORM_INF), 0);
    expectSameMatches(withThreads(threads, [&] { return match(a, rows_a, b, rows_b); }).lines, matches.lines);
  }
}

TEST(LineGraphMatcher, TakesTheNearestNeighbors) {
  // Beside the pair itself, every segment has one neighbor that fits. With one neighbor asked for, it counts only
  // where it is the nearest one.
  const cv::Mat rows = cv::Mat::eye(3, 3, CV_32F);
  lsfm::LineGraphMatcherOptions<double> options;
  options.context_weight = 0;
  options.iterations = 1;
  options.neighbors = 1;
  const std::vector<Directed> first = {around(0, 0, 20, 30), around(40, 0, 70, 30), around(0, -41, 0, 30)};
  // The third segment is somewhere else, so it supports nothing.
  const std::vector<Directed> second = {first[0], first[1], around(900, 900, 0, 30)};
  const auto matches = match(makeScene(first), rows, makeScene(second), rows, options);
  ASSERT_EQ(matches.lines.size(), 3U);
  for (const auto& m : matches.lines) {
    // The first two are each other's nearest, the third's nearest is the first, which does not fit.
    const double support = m.queryIdx == 2 ? 0 : 1 / 1.001;
    EXPECT_NEAR(m.distance, -std::log((0.05 + support) / 1.05), 1e-5) << "segment " << m.queryIdx;
  }
}

TEST(LineGraphMatcher, MatchesPreparedViews) {
  const std::vector<Directed> segments = randomSegments(60, 95, 10);
  const SecondView moved_view = secondView(segments, turned(15, 3, 4), 0.5);
  const SecondView turned_view = secondView(segments, turned(-70, 90, 14), 0.5, 18);
  Scene<double> a = makeScene(segments), b = makeScene(moved_view.segments), c = makeScene(turned_view.segments);
  std::vector<Junction> of_a, of_b;
  for (std::size_t i = 0; i + 1 < segments.size(); i += 2) {
    of_a.push_back({lsfm::LineNodeType::L, true, {i, i + 1}});
    of_b.push_back({lsfm::LineNodeType::L, true, {moved_view.to[i], moved_view.to[i + 1]}});
  }
  a.graph = withNodes(a.graph, of_a);
  b.graph = withNodes(b.graph, of_b);
  const cv::Mat rows_a = randomRows(segments.size(), 96);
  const cv::Mat rows_b = reordered(rows_a, moved_view.to), rows_c = reordered(rows_a, turned_view.to);

  const lsfm::LineGraphMatcher<double> matcher;
  const auto view_b = matcher.prepare(b.segments, b.graph, rows_b);
  const auto view_c = matcher.prepare(c.segments, c.graph, rows_c);
  // A view does not need what it was made from.
  const auto view_a = [&] {
    Scene<double> copy = a;
    cv::Mat rows = rows_a.clone();
    auto view = matcher.prepare(copy.segments, copy.graph, rows);
    copy = Scene<double>();
    rows.setTo(0);
    return view;
  }();

  const auto expectSame = [](const auto& prepared, const auto& direct) {
    EXPECT_FALSE(direct.lines.empty());
    expectSameMatches(prepared.lines, direct.lines);
    expectSameMatches(prepared.nodes, direct.nodes);
  };
  const auto direct = match(a, rows_a, b, rows_b);
  EXPECT_FALSE(direct.nodes.empty());
  expectSame(matcher.match(view_a, view_b), direct);
  expectSame(matcher.match(view_a, view_c), match(a, rows_a, c, rows_c));
  // Either way round, and again.
  expectSame(matcher.match(view_b, view_a), match(b, rows_b, a, rows_a));
  expectSame(matcher.match(view_a, view_b), direct);
}

TEST(LineGraphMatcher, RejectsViewsThatDoNotFit) {
  const Scene<double> scene = makeScene(randomSegments(4, 97, 16));
  using Matcher = lsfm::LineGraphMatcher<double>;
  const Matcher matcher;
  const Matcher::View view = matcher.prepare(scene.segments, scene.graph, equalRows(4));
  EXPECT_THROW((void)matcher.prepare(scene.segments, scene.graph, equalRows(3)), std::invalid_argument);
  EXPECT_THROW((void)matcher.prepare({}, scene.graph, cv::Mat()), std::invalid_argument);
  EXPECT_THROW((void)matcher.match(view, matcher.prepare(scene.segments, scene.graph, cv::Mat())),
               std::invalid_argument);
  EXPECT_THROW(
      (void)matcher.match(view, matcher.prepare(scene.segments, scene.graph, cv::Mat(4, 9, CV_32F, cv::Scalar(0)))),
      std::invalid_argument);

  lsfm::LineGraphMatcherOptions<double> options;
  options.context.radius = 50;
  const Matcher other(options);
  EXPECT_THROW((void)other.match(view, view), std::invalid_argument);
  // An image without segments has no settings to disagree with.
  EXPECT_TRUE(matcher.match(view, Matcher::View()).lines.empty());
  EXPECT_TRUE(other.match(Matcher::View(), Matcher::View()).lines.empty());
}

TEST(LineGraphMatcher, ReturnsNothingForEmptyViews) {
  const Scene<double> none = makeScene({});
  const Scene<double> some = makeScene(randomSegments(5, 61, 16));
  const cv::Mat rows = equalRows(5);
  EXPECT_TRUE(match(none, cv::Mat(), none, cv::Mat()).lines.empty());
  EXPECT_TRUE(match(none, cv::Mat(), some, rows).lines.empty());
  EXPECT_TRUE(match(some, rows, none, cv::Mat()).lines.empty());
  EXPECT_TRUE(match(some, rows, none, equalRows(0)).nodes.empty());
  // Segments that are all too short.
  const Scene<double> small = makeScene({around(0, 0, 0, 5), around(20, 0, 90, 6)});
  EXPECT_TRUE(match(small, cv::Mat(), some, cv::Mat()).lines.empty());
}

TEST(LineGraphMatcher, MatchesASingleSegment) {
  const Scene<double> a = makeScene({around(50, 50, 30, 20)});
  const Scene<double> b = makeScene({around(80, 40, 75, 20)});
  const auto matches = match(a, equalRows(1), b, equalRows(1));
  ASSERT_EQ(matches.lines.size(), 1U);
  EXPECT_EQ(matches.lines[0].queryIdx, 0);
  EXPECT_EQ(matches.lines[0].matchIdx, 0);
  // Without a neighbor the score is the isolated support.
  EXPECT_NEAR(matches.lines[0].distance, -std::log(0.05 / 25.05), 1e-6);
}

TEST(LineGraphMatcher, NeverMatchesUnusableSegments) {
  std::vector<Directed> first = randomSegments(40, 71, 16);
  SecondView view = secondView(first, turned(60, 10, 5), 0.5);
  cv::Mat rows_a = randomRows(first.size(), 72);
  cv::Mat rows_b = reordered(rows_a, view.to);
  const auto reference = match(makeScene(first), rows_a, makeScene(view.segments), rows_b);
  EXPECT_EQ(countRight(reference.lines, view.to), first.size());

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  // No geometry, too short, and two far from all others with an appearance that is not finite.
  const std::vector<Directed> bad = {{nan, 100, 120, 100},    {100, 100, inf, 100},      {100, 100, 100, 100},
                                     around(100, 100, 45, 7), around(5000, 5000, 0, 30), around(5030, 5000, 90, 30)};
  cv::Mat bad_rows = randomRows(bad.size(), 73);
  bad_rows.at<float>(4, 0) = std::numeric_limits<float>::quiet_NaN();
  bad_rows.at<float>(5, 3) = std::numeric_limits<float>::infinity();
  first.insert(first.end(), bad.begin(), bad.end());
  view.segments.insert(view.segments.end(), bad.begin(), bad.end());
  cv::vconcat(rows_a.clone(), bad_rows, rows_a);
  cv::vconcat(rows_b.clone(), bad_rows, rows_b);

  expectSameMatches(match(makeScene(first), rows_a, makeScene(view.segments), rows_b).lines, reference.lines);
}

TEST(LineGraphMatcher, TakesAppearanceRowsOfAnyFloatType) {
  const std::vector<Directed> segments = randomSegments(30, 75, 16);
  const SecondView view = secondView(segments, turned(8, 1, 2), 0.5);
  const cv::Mat rows_a = randomRows(segments.size(), 76);
  const cv::Mat rows_b = reordered(rows_a, view.to);
  cv::Mat wide_a, wide_b;
  rows_a.convertTo(wide_a, CV_64F);
  rows_b.convertTo(wide_b, CV_64F);
  const Scene<double> a = makeScene(segments), b = makeScene(view.segments);
  expectSameMatches(match(a, wide_a, b, wide_b).lines, match(a, rows_a, b, rows_b).lines);
}

TEST(LineGraphMatcher, RejectsInputsThatDoNotFit) {
  const Scene<double> scene = makeScene(randomSegments(4, 81, 16));
  const Scene<double> other = makeScene(randomSegments(3, 82, 16));
  const cv::Mat rows = equalRows(4);
  const lsfm::LineGraphMatcher<double> matcher;
  const auto expectRejected = [&](const cv::Mat& a, const cv::Mat& b) {
    EXPECT_THROW((void)match(scene, a, scene, b), std::invalid_argument);
  };
  expectRejected(equalRows(3), rows);
  expectRejected(rows, equalRows(5));
  expectRejected(rows, cv::Mat());
  expectRejected(cv::Mat(), rows);
  expectRejected(rows, cv::Mat(4, 9, CV_32F, cv::Scalar(0)));
  expectRejected(cv::Mat(4, 8, CV_32FC3, cv::Scalar(0)), rows);
  const int sizes[] = {4, 2, 2};
  expectRejected(rows, cv::Mat(3, sizes, CV_32F, cv::Scalar(0)));
  EXPECT_THROW((void)matcher.match(scene.segments, other.graph, rows, scene.segments, scene.graph, rows),
               std::invalid_argument);
  EXPECT_THROW((void)matcher.match(scene.segments, scene.graph, rows, scene.segments, other.graph, rows),
               std::invalid_argument);
  // A node that names a segment the view does not have.
  Scene<double> broken = scene;
  broken.graph = withNodes(scene.graph, {{lsfm::LineNodeType::L, true, {0, 4}}});
  EXPECT_THROW((void)match(broken, rows, scene, rows), std::invalid_argument);
}

/// The midpoints of the segments of both views, as points both images show.
lsfm::LineGraphMatcher<double>::PointMatchVector midpoints(const std::vector<Directed>& first, const SecondView& view) {
  lsfm::LineGraphMatcher<double>::PointMatchVector ret;
  ret.reserve(first.size());
  for (std::size_t i = 0; i != first.size(); ++i) {
    const Directed& a = first[i];
    const Directed& b = view.segments[view.to[i]];
    ret.push_back({{(a.x1 + a.x2) / 2, (a.y1 + a.y2) / 2}, {(b.x1 + b.x2) / 2, (b.y1 + b.y2) / 2}});
  }
  return ret;
}

/// The same group of segments twice, far apart, so that neither looks nor neighbors tell the two apart.
std::vector<Directed> twice(std::size_t count, unsigned int seed) {
  std::vector<Directed> ret = randomSegments(count, seed, 16);
  for (const Directed& d : randomSegments(count, seed, 16)) ret.push_back({d.x1 + 600, d.y1, d.x2 + 600, d.y2});
  return ret;
}

TEST(LineGraphMatcher, TellsRepeatedSurroundingsApartByMatchedPoints) {
  const std::vector<Directed> segments = twice(30, 61);
  const SecondView view = secondView(segments, turned(25, 35, -12), 0.3);
  const Scene<double> a = makeScene(segments), b = makeScene(view.segments);
  const cv::Mat rows = equalRows(segments.size());
  const lsfm::LineGraphMatcher<double> matcher;

  const auto without = matcher.match(a.segments, a.graph, rows, b.segments, b.graph, rows);
  EXPECT_LT(countRight(without.lines, view.to), 45U);

  const auto points = midpoints(segments, view);
  const auto with = matcher.match(a.segments, a.graph, rows, b.segments, b.graph, rows, points);
  expectRanked(with.lines);
  EXPECT_GE(countRight(with.lines, view.to), 58U);
  EXPECT_EQ(countRight(with.lines, view.to), with.lines.size());

  // Half of the points being wrong changes little.
  auto mixed = points;
  for (std::size_t i = 0; i < points.size(); i += 2) mixed.push_back({points[i].first, points[(i + 7) % 60].second});
  const auto noisy = matcher.match(a.segments, a.graph, rows, b.segments, b.graph, rows, mixed);
  EXPECT_GE(countRight(noisy.lines, view.to), 55U);
}

TEST(LineGraphMatcher, TakesCandidatesThatMatchedPointsSpeakFor) {
  const std::vector<Directed> segments = randomSegments(60, 67, 16);
  const SecondView view = secondView(segments, turned(10, 5, 8), 0.3);
  const Scene<double> a = makeScene(segments), b = makeScene(view.segments);
  // Rows that say nothing about which segment is which.
  const cv::Mat rows_a = randomRows(segments.size(), 68), rows_b = randomRows(segments.size(), 69);
  const auto points = midpoints(segments, view);

  lsfm::LineGraphMatcherOptions<double> options;
  options.context_weight = 0;
  options.candidates = 1;
  options.point_temperature = 10;
  options.point_candidates = 0;
  const lsfm::LineGraphMatcher<double> without(options);
  const auto few = without.match(a.segments, a.graph, rows_a, b.segments, b.graph, rows_b, points);
  EXPECT_LT(countRight(few.lines, view.to), 10U);

  options.point_candidates = 3;
  const lsfm::LineGraphMatcher<double> with(options);
  const auto found = with.match(a.segments, a.graph, rows_a, b.segments, b.graph, rows_b, points);
  expectRanked(found.lines);
  EXPECT_GE(countRight(found.lines, view.to), 55U);
}

TEST(LineGraphMatcher, WeighsAMatchedPointByItsPlace) {
  const cv::Mat row = cv::Mat::eye(1, 1, CV_32F);
  const Scene<double> scene = makeScene({around(0, 0, 0, 30)});
  const lsfm::LineGraphMatcher<double> matcher;
  // Weight 4, at most 5 points, beside 25 neighbors.
  const auto expected = [](double support) { return -std::log((0.05 + 4 * support) / 45.05); };
  const auto distanceWith = [&](double x, double y) {
    const auto matches =
        matcher.match(scene.segments, scene.graph, row, scene.segments, scene.graph, row, {{{10, 5}, {x, y}}});
    return matches.lines.size() == 1 ? matches.lines.front().distance : std::numeric_limits<double>::quiet_NaN();
  };

  EXPECT_NEAR(distanceWith(10, 5), expected(1), 1e-9);
  for (const auto& [dx, dy] : {std::pair{4.0, 0.0}, std::pair{0.0, 3.0}, std::pair{0.0, -10.0}}) {
    const double reach = 0.5 * (std::hypot(10, 5) + std::hypot(10 + dx, 5 + dy)) + 5;
    const double error = std::hypot(dx, dy) / reach / 0.35;
    EXPECT_NEAR(distanceWith(10 + dx, 5 + dy), expected(std::exp(-error * error / 2)), 1e-9) << dx << ", " << dy;
  }
  // Too far from its place for a neighbor, so it supports nothing.
  EXPECT_NEAR(distanceWith(10, -55), expected(0), 1e-9);
}

TEST(LineGraphMatcher, IgnoresPointsWithoutWeightOrPlace) {
  const std::vector<Directed> segments = randomSegments(60, 71, 10);
  const SecondView view = secondView(segments, turned(15, 3, 4), 1);
  const Scene<double> a = makeScene(segments), b = makeScene(view.segments);
  const cv::Mat rows_a = randomRows(segments.size(), 72);
  const cv::Mat rows_b = reordered(rows_a, view.to) + randomRows(segments.size(), 73);
  const auto plain = match(a, rows_a, b, rows_b);

  lsfm::LineGraphMatcherOptions<double> options;
  options.point_weight = 0;
  const lsfm::LineGraphMatcher<double> weightless(options);
  expectSameMatches(
      weightless.match(a.segments, a.graph, rows_a, b.segments, b.graph, rows_b, midpoints(segments, view)).lines,
      plain.lines);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const lsfm::LineGraphMatcher<double> matcher;
  expectSameMatches(matcher.match(a.segments, a.graph, rows_a, b.segments, b.graph, rows_b, {{{nan, 1}, {2, 3}}}).lines,
                    plain.lines);
}

TEST(LineGraphMatcher, GivesTheSameMatchesWithPointsHoweverItRuns) {
  const std::vector<Directed> segments = randomSegments(90, 81, 16);
  const SecondView view = secondView(segments, turned(20, 3, 8), 1);
  const Scene<double> a = makeScene(segments), b = makeScene(view.segments);
  const cv::Mat rows_a = randomRows(segments.size(), 82);
  const cv::Mat rows_b = reordered(rows_a, view.to) + randomRows(segments.size(), 83);
  const auto points = midpoints(segments, view);
  const lsfm::LineGraphMatcher<double> matcher;
  const auto matches =
      withThreads(1, [&] { return matcher.match(a.segments, a.graph, rows_a, b.segments, b.graph, rows_b, points); });
  EXPECT_GE(matches.lines.size(), 80U);
  for (const int threads : {2, 4}) {
    const auto again = withThreads(threads, [&] {
      return matcher.match(matcher.prepare(a.segments, a.graph, rows_a), matcher.prepare(b.segments, b.graph, rows_b),
                           points);
    });
    expectSameMatches(again.lines, matches.lines);
  }
}

TEST(LineGraphMatcher, RejectsBadOptions) {
  using Options = lsfm::LineGraphMatcherOptions<double>;
  const std::vector<void (*)(Options&)> bad = {
      [](Options& o) { o.min_length = -1; },
      [](Options& o) { o.min_length = std::numeric_limits<double>::quiet_NaN(); },
      [](Options& o) { o.candidates = 0; },
      [](Options& o) { o.neighbors = 0; },
      [](Options& o) { o.context_weight = -0.5; },
      [](Options& o) { o.context_weight = std::numeric_limits<double>::infinity(); },
      [](Options& o) { o.context_weight = 1e39; },
      [](Options& o) { o.temperature = 0; },
      [](Options& o) { o.distance_scale = 0; },
      [](Options& o) { o.angle_std = 0; },
      [](Options& o) { o.offset_std = -1; },
      [](Options& o) { o.offset_slack = 0; },
      [](Options& o) { o.isolated_support = -0.1; },
      [](Options& o) { o.iterations = 0; },
      [](Options& o) { o.min_common = 0; },
      [](Options& o) { o.context.radius = 0; },
      [](Options& o) { o.point_neighbors = 0; },
      [](Options& o) { o.point_candidates = -1; },
      [](Options& o) { o.point_weight = -1; },
      [](Options& o) { o.point_temperature = 0; },
  };
  for (std::size_t i = 0; i != bad.size(); ++i) {
    Options options;
    bad[i](options);
    EXPECT_THROW(lsfm::LineGraphMatcher<double>{options}, std::invalid_argument) << "case " << i;
  }
  Options options;
  options.context_weight = 0;
  options.isolated_support = 0;
  options.min_length = 0;
  EXPECT_EQ(lsfm::LineGraphMatcher<double>(options).options().isolated_support, 0);
}

template <class FT>
void expectDirectedSegments() {
  const std::vector<Directed> directed = randomSegments(20, 91);
  const auto scene = makeScene<FT>(directed, [](std::size_t i) { return i % 2 == 0; });
  const auto ret = lsfm::directedSegments(scene.segments, scene.graph);
  ASSERT_EQ(ret.size(), scene.segments.size());
  for (std::size_t i = 0; i != ret.size(); ++i) {
    const auto& segment = scene.segments[i];
    const bool swapped = i % 2 == 0;
    EXPECT_EQ(ret[i].startPoint(), swapped ? segment.endPoint() : segment.startPoint()) << "segment " << i;
    EXPECT_EQ(ret[i].endPoint(), swapped ? segment.startPoint() : segment.endPoint()) << "segment " << i;
    EXPECT_NEAR(ret[i].startPoint()[0], directed[i].x1, 1e-3) << "segment " << i;
    EXPECT_NEAR(ret[i].startPoint()[1], directed[i].y1, 1e-3) << "segment " << i;
  }
}

TEST(LineGraphMatcher, DirectsSegmentsAlongTheirEdges) {
  expectDirectedSegments<float>();
  expectDirectedSegments<double>();
  const Scene<double> scene = makeScene(randomSegments(3, 92));
  EXPECT_THROW((void)lsfm::directedSegments(scene.segments, lsfm::LineGraph<double>()), std::invalid_argument);
}

}  // namespace
