//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_graph.cpp
/// @brief Tests of the line segment graph on images with known corners.

#include <edge/edge_segment.hpp>
#include <edge/fit.hpp>
#include <geometry/line.hpp>
#include <lsd/line_graph.hpp>
#include <lsd/line_uncertainty.hpp>
#include <lsd/lsd_base.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_cp.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <utility/value_manager.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace {

using Graph = lsfm::LineGraph<double>;
using Builder = lsfm::LineGraphBuilder<double>;
using Options = lsfm::LineGraphOptions<double>;
using Segment = lsfm::LineSegment<double>;
using Detector = lsfm::LsdEL<double>;
using lsfm::LineNodeRole;
using lsfm::LineNodeType;
using Polygon = std::vector<cv::Point2d>;

Segment segment(double x1, double y1, double x2, double y2) {
  return Segment(lsfm::Vec2<double>(x1, y1), lsfm::Vec2<double>(x2, y2));
}

/// Convex polygons painted one over the other, with exact pixel coverage up to
/// 1/16, blur and noise. Pixel centers have integer coordinates.
cv::Mat render(const std::vector<Polygon>& polygons,
               const std::vector<int>& grays,
               cv::Size size,
               double blur = 0.7,
               double noise = 0,
               std::uint64_t seed = 1) {
  constexpr int kScale = 4, kShift = 8;
  cv::Mat large(size * kScale, CV_8UC1, cv::Scalar(grays.at(0)));
  for (std::size_t i = 0; i != polygons.size(); ++i) {
    std::vector<cv::Point> points;
    for (const cv::Point2d& p : polygons[i])
      points.emplace_back(cvRound(((p.x + 0.5) * kScale - 0.5) * (1 << kShift)),
                          cvRound(((p.y + 0.5) * kScale - 0.5) * (1 << kShift)));
    cv::fillConvexPoly(large, points, cv::Scalar(grays.at(i + 1)), cv::LINE_8, kShift);
  }
  cv::Mat image;
  large.convertTo(image, CV_32F);
  cv::resize(image, image, size, 0, 0, cv::INTER_AREA);
  if (blur > 0) cv::GaussianBlur(image, image, cv::Size(0, 0), blur);
  if (noise > 0) {
    cv::Mat error(size, CV_32F);
    cv::RNG rng(seed);
    rng.fill(error, cv::RNG::NORMAL, 0, noise);
    image += error;
  }
  cv::Mat ret;
  image.convertTo(ret, CV_8U);
  return ret;
}

Polygon rectangle(cv::Point2d center, double width, double height, double degrees) {
  const double a = degrees * CV_PI / 180, c = std::cos(a), s = std::sin(a);
  Polygon ret;
  for (const cv::Point2d& p : {cv::Point2d(-1, -1), cv::Point2d(1, -1), cv::Point2d(1, 1), cv::Point2d(-1, 1)}) {
    const double x = p.x * width / 2, y = p.y * height / 2;
    ret.emplace_back(center.x + c * x - s * y, center.y + s * x + c * y);
  }
  return ret;
}

bool inside(const Polygon& polygon, const cv::Point2d& p) {
  for (std::size_t i = 0; i != polygon.size(); ++i) {
    const cv::Point2d e = polygon[(i + 1) % polygon.size()] - polygon[i];
    if (e.cross(p - polygon[i]) < 0) return false;
  }
  return true;
}

/// Whether a point is far enough from the border for its branches to be seen.
bool isInterior(double x, double y, cv::Size size) {
  constexpr double kBorder = 6;
  return x >= kBorder && y >= kBorder && x <= size.width - 1 - kBorder && y <= size.height - 1 - kBorder;
}

/// The corners and T junctions a painted stack of polygons shows, with all that lie outside the image.
std::vector<cv::Point2d> visibleJunctions(const std::vector<Polygon>& polygons) {
  std::vector<cv::Point2d> ret;
  const auto covered = [&](const cv::Point2d& p, std::size_t from, std::size_t skip) {
    for (std::size_t k = from; k < polygons.size(); ++k)
      if (k != skip && inside(polygons[k], p)) return true;
    return false;
  };
  for (std::size_t i = 0; i != polygons.size(); ++i) {
    for (std::size_t a = 0; a != polygons[i].size(); ++a) {
      const cv::Point2d p = polygons[i][a], d = polygons[i][(a + 1) % polygons[i].size()] - p;
      if (!covered(p, i + 1, i)) ret.push_back(p);
      for (std::size_t j = i + 1; j < polygons.size(); ++j) {
        for (std::size_t b = 0; b != polygons[j].size(); ++b) {
          const cv::Point2d q = polygons[j][b], e = polygons[j][(b + 1) % polygons[j].size()] - q;
          const double cross = d.cross(e);
          if (std::abs(cross) < 1e-9) continue;
          const double s = (q - p).cross(e) / cross, t = (q - p).cross(d) / cross;
          if (s <= 0 || s >= 1 || t <= 0 || t >= 1) continue;
          if (!covered(p + s * d, i + 1, j)) ret.push_back(p + s * d);
        }
      }
    }
  }
  return ret;
}

struct Score {
  std::size_t spurious{0}, known{0}, found{0};
  std::size_t separate{0}, separate_found{0};  ///< Known junctions at least 10 pixels from the next, and those found.
  double normalized_error{0};                  ///< Sum of squared errors measured in the reported covariance.
  double precision() const { return static_cast<double>(found) / static_cast<double>(found + spurious); }
  double recall() const { return static_cast<double>(found) / static_cast<double>(known); }
  double separateRecall() const { return static_cast<double>(separate_found) / static_cast<double>(separate); }
  double meanNormalizedError() const { return normalized_error / static_cast<double>(found); }
};

/// Matches validated junctions to known ones, closest first and each once.
/// Known junctions at the border count neither when found nor when missed.
void score(const Graph& graph, const std::vector<cv::Point2d>& known, cv::Size size, double tolerance, Score& total) {
  struct Pair {
    double distance;
    std::size_t node, point;
  };
  const auto constraints = graph.constraints();
  std::vector<Pair> pairs;
  for (std::size_t i = 0; i != constraints.positions.size(); ++i)
    for (std::size_t k = 0; k != known.size(); ++k) {
      const double d = std::hypot(constraints.positions[i][0] - known[k].x, constraints.positions[i][1] - known[k].y);
      if (d <= tolerance) pairs.push_back(Pair{d, i, k});
    }
  std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.distance < b.distance; });
  std::vector<bool> node_used(constraints.positions.size()), point_used(known.size());
  for (const Pair& p : pairs) {
    if (node_used[p.node] || point_used[p.point]) continue;
    node_used[p.node] = point_used[p.point] = true;
    if (!isInterior(known[p.point].x, known[p.point].y, size)) continue;
    ++total.found;
    const double ex = constraints.positions[p.node][0] - known[p.point].x;
    const double ey = constraints.positions[p.node][1] - known[p.point].y;
    const auto& c = constraints.covariances[p.node];
    total.normalized_error += (ex * ex * c[2] - 2 * ex * ey * c[1] + ey * ey * c[0]) / (c[0] * c[2] - c[1] * c[1]);
  }
  total.spurious += static_cast<std::size_t>(std::count(node_used.begin(), node_used.end(), false));
  for (std::size_t k = 0; k != known.size(); ++k) {
    if (!isInterior(known[k].x, known[k].y, size)) continue;
    ++total.known;
    const bool close = std::any_of(known.begin(), known.end(), [&](const cv::Point2d& q) {
      return &q != &known[k] && std::hypot(q.x - known[k].x, q.y - known[k].y) < 10;
    });
    if (close) continue;
    ++total.separate;
    if (point_used[k]) ++total.separate_found;
  }
}

/// The junctions found on scenes of five overlapping rectangles, drawn from a seed, blurred by 0.7 px and with
/// gray-value noise of the given standard deviation.
Score renderedScenes(std::uint32_t seed, int scenes, double noise) {
  const cv::Size size(320, 260);
  Score total;
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> uniform(0, 1);
  for (int scene = 0; scene != scenes; ++scene) {
    std::vector<Polygon> polygons;
    std::vector<int> grays{30 + cvRound(40 * uniform(rng))};
    for (int i = 0; i != 5; ++i) {
      const cv::Point2d center(50 + 220 * uniform(rng), 50 + 160 * uniform(rng));
      const double width = 40 + 70 * uniform(rng), height = 40 + 70 * uniform(rng);
      polygons.push_back(rectangle(center, width, height, 180 * uniform(rng)));
      grays.push_back((i % 2 == 0 ? 170 : 90) + cvRound(60 * uniform(rng)));
    }
    Detector detector;
    if (noise > 0) detector.value({lsfm::NV("nms_th_low", 0.02), lsfm::NV("nms_th_high", 0.04)});
    detector.detect(render(polygons, grays, size, 0.7, noise, static_cast<std::uint64_t>(scene) + 1));
    score(Builder().build(detector), visibleJunctions(polygons), size, 2, total);
  }
  return total;
}

/// The only junction of a graph of hand-made segments, tested without gradients.
LineNodeType onlyJunction(const std::vector<Segment>& segments, std::size_t branches) {
  const Graph graph = Builder().build(segments);
  const auto constraints = graph.constraints(false);
  EXPECT_EQ(constraints.types.size(), 1U);
  if (constraints.types.empty()) return LineNodeType::Endpoint;
  EXPECT_NEAR(constraints.positions[0][0], 50, 0.05);
  EXPECT_NEAR(constraints.positions[0][1], 50, 0.05);
  EXPECT_FALSE(graph.nodes()[constraints.nodes[0]].validated);
  std::size_t count = 0;
  for (LineNodeRole role : constraints.roles) count += role == LineNodeRole::Through ? 2 : 1;
  EXPECT_EQ(count, branches);
  return constraints.types[0];
}

}  // namespace

TEST(LineUncertainty, MatchesMonteCarloScatter) {
  using Point = lsfm::Vec2<double>;
  constexpr double kStd = 0.4;
  constexpr int kRuns = 4000, kPoints = 40;
  lsfm::LineUncertaintyOptions<double> options;
  options.correlation_length = 1;
  options.common_std = 0;
  // the line x + y = 100, whose true position is known everywhere
  const lsfm::LineSegment<double> truth(Point(70, 30), Point(30, 70));
  const auto pointAt = [&](double shift, double position) {
    const double d = truth.originDist() + shift;
    return Point(truth.normalX() * d + truth.normalY() * position, truth.normalY() * d - truth.normalX() * position);
  };
  std::mt19937 rng(3);
  std::normal_distribution<double> error(0, kStd);
  lsfm::FitLine<lsfm::EigenFit<double, Point>> fit;

  const std::array<double, 3> positions{truth.center(), truth.start(), truth.end() + 20};
  std::array<double, 3> scatter{}, predicted{};
  for (int run = 0; run != kRuns; ++run) {
    std::vector<Point> points;
    for (int i = 0; i != kPoints; ++i) {
      const double shift = error(rng), position = truth.start() + truth.length() * i / (kPoints - 1);
      points.push_back(pointAt(shift, position));
    }
    lsfm::Line<double> line;
    fit.apply(points.data(), points.data() + points.size(), line);
    const lsfm::LineSegment<double> fitted(line, points.front(), points.back());
    const auto uncertainty = lsfm::estimateLineUncertainty(fitted, points.begin(), points.end(), options);
    for (std::size_t k = 0; k != positions.size(); ++k) {
      const Point p = pointAt(0, positions[k]);
      const double distance = fitted.distance(p);
      scatter[k] += distance * distance / kRuns;
      predicted[k] += uncertainty.varianceAt(fitted.project(p)) / kRuns;
    }
  }
  for (std::size_t k = 0; k != positions.size(); ++k)
    EXPECT_NEAR(predicted[k] / scatter[k], 1, 0.12) << "position " << k;
}

TEST(LineUncertainty, KeepsAFloorWithoutScatter) {
  const Segment line = segment(0, 5, 20, 5);
  std::vector<cv::Point> points;
  for (int x = 0; x <= 20; ++x) points.emplace_back(x, 5);
  const lsfm::LineUncertaintyOptions<double> options;
  const auto fitted = lsfm::estimateLineUncertainty(line, points.begin(), points.end());
  EXPECT_GT(fitted.offset_variance, options.common_std * options.common_std);
  EXPECT_GT(fitted.angle_variance, 0);
  // two points leave no residual to measure, so the prior of a segment of that length stands in
  const auto pair = lsfm::estimateLineUncertainty(line, points.begin(), points.begin() + 2);
  const auto prior = lsfm::estimateLineUncertainty(line);
  EXPECT_DOUBLE_EQ(pair.offset_variance, prior.offset_variance);
  EXPECT_DOUBLE_EQ(pair.angle_variance, prior.angle_variance);
  EXPECT_NEAR(prior.angle_variance, fitted.angle_variance, 1e-12);
}

TEST(LineGraph, TypesEveryJunction) {
  const Segment west = segment(10, 50, 49, 50), east = segment(51, 50, 90, 50);
  const Segment north = segment(50, 10, 50, 49), south = segment(50, 51, 50, 90);
  const Segment diagonal = segment(51, 51, 90, 90);
  EXPECT_EQ(onlyJunction({west, north}, 2), LineNodeType::L);
  EXPECT_EQ(onlyJunction({west, east, south}, 3), LineNodeType::T);
  EXPECT_EQ(onlyJunction({segment(10, 50, 90, 50), north}, 3), LineNodeType::T);
  EXPECT_EQ(onlyJunction({west, north, diagonal}, 3), LineNodeType::Y);
  EXPECT_EQ(onlyJunction({segment(10, 50, 90, 50), segment(50, 10, 50, 90)}, 4), LineNodeType::X);
  EXPECT_EQ(onlyJunction({west, east, north, south}, 4), LineNodeType::X);
  EXPECT_EQ(onlyJunction({west, east, north, south, diagonal}, 5), LineNodeType::Multi);
}

TEST(LineGraph, TellsBendsAndCornersOfAChain) {
  // one chain of points: along x, up by 5 degrees, then straight up
  std::vector<cv::Point2d> points;
  for (int i = 0; i <= 40; ++i) points.emplace_back(10 + i, 50);
  for (int i = 1; i <= 40; ++i) points.emplace_back(50 + i, 50 + i * std::tan(5 * CV_PI / 180));
  const double top = points.back().y;
  for (int i = 1; i <= 40; ++i) points.emplace_back(90, top + i);
  const std::vector<Segment> segments{segment(10, 50, 50, 50), segment(50, 50, 90, top),
                                      segment(90, top, 90, top + 40)};
  const lsfm::EdgeSegmentVector supports{lsfm::EdgeSegment(0, 41), lsfm::EdgeSegment(41, 81),
                                         lsfm::EdgeSegment(81, 121)};
  const lsfm::EdgeSegmentVector chains{lsfm::EdgeSegment(0, 121)};
  const Graph graph = Builder().build(segments, supports, points, chains);

  ASSERT_EQ(graph.nodes().size(), 4U);
  EXPECT_EQ(graph.nodes()[0].type, LineNodeType::Bend);
  EXPECT_NEAR(graph.nodes()[0].position[0], 50, 1);
  EXPECT_EQ(graph.nodes()[1].type, LineNodeType::Corner);
  EXPECT_NEAR(graph.nodes()[1].position[0], 90, 0.1);
  EXPECT_NEAR(graph.nodes()[1].position[1], top, 0.1);
  EXPECT_EQ(graph.nodes()[2].type, LineNodeType::Endpoint);
  EXPECT_EQ(graph.nodes()[3].type, LineNodeType::Endpoint);
  for (const auto& edge : graph.edges()) EXPECT_EQ(edge.chain, 0);
  // a bend fixes no point, so it constrains nothing
  EXPECT_EQ(graph.constraints(false).nodes, std::vector<std::size_t>{1});
}

TEST(LineGraph, KeepsSeparateLinesApart) {
  const auto junctions = [](const std::vector<Segment>& segments) {
    return Builder().build(segments).constraints(false).nodes.size();
  };
  EXPECT_EQ(junctions({segment(10, 50, 90, 50), segment(10, 53, 90, 53)}), 0U) << "parallel lines";
  EXPECT_EQ(junctions({segment(10, 50, 40, 50), segment(50, 10, 50, 90)}), 0U) << "a gap of ten pixels";
  // three lines that form a small triangle have no common point
  EXPECT_EQ(junctions({segment(10, 50, 90, 50), segment(20, 20, 80, 80), segment(20, 72, 72, 20)}), 3U);
  EXPECT_EQ(junctions({}), 0U);
}

TEST(LineGraph, FindsEveryCrossingOfLongLines) {
  // every pair of lines shares several cells of the search, and lines far apart in the list must still meet
  std::vector<Segment> segments;
  for (int k = 0; k != 10; ++k) segments.push_back(segment(0, 20 + 40 * k, 400, 20 + 40 * k));
  for (int k = 0; k != 10; ++k) segments.push_back(segment(20 + 40 * k, 0, 20 + 40 * k, 400));
  const auto found = Builder().build(segments).constraints(false);
  ASSERT_EQ(found.nodes.size(), 100U);
  for (const LineNodeType type : found.types) EXPECT_EQ(type, LineNodeType::X);
}

TEST(LineGraph, RejectsAMeetingWithoutEdges) {
  const std::vector<Polygon> scene{rectangle({50, 50}, 40, 40, 0)};
  Detector detector;
  detector.detect(render(scene, {60, 180}, {100, 100}));
  const cv::Mat gx = detector.imageData("gx"), gy = detector.imageData("gy");

  const std::vector<Segment> real{segment(33, 30, 67, 30), segment(30, 33, 30, 67)};
  const Graph kept = Builder().build(real, gx, gy);
  ASSERT_EQ(kept.constraints().nodes.size(), 1U);
  EXPECT_TRUE(kept.nodes()[0].validated);
  EXPECT_GE(kept.nodes()[0].log_nfa, Options().log_eps);

  // the same segments in the flat middle of the square meet by chance
  const std::vector<Segment> imagined{segment(48, 45, 60, 45), segment(45, 48, 45, 60)};
  const Graph dissolved = Builder().build(imagined, gx, gy);
  EXPECT_EQ(dissolved.nodes().size(), 4U);
  EXPECT_TRUE(dissolved.constraints(false).nodes.empty());

  Options options;
  options.validate = false;
  const Graph marked = Builder(options).build(imagined, gx, gy);
  EXPECT_EQ(marked.constraints(false).nodes.size(), 1U);
  EXPECT_TRUE(marked.constraints().nodes.empty());

  // noise has gradients everywhere, but not across the branches
  cv::Mat nx(100, 100, CV_32F), ny(100, 100, CV_32F);
  cv::RNG rng(5);
  rng.fill(nx, cv::RNG::NORMAL, 0, 10);
  rng.fill(ny, cv::RNG::NORMAL, 0, 10);
  EXPECT_TRUE(Builder().build(imagined, nx, ny).constraints(false).nodes.empty());
}

TEST(LineGraph, DropsOnlyTheBranchWithoutEdges) {
  // one horizontal edge at y = 50 and nothing else
  cv::Mat image(100, 100, CV_8U, cv::Scalar(40));
  image.rowRange(50, 100).setTo(200);
  cv::Mat gx, gy;
  cv::Sobel(image, gx, CV_32F, 1, 0);
  cv::Sobel(image, gy, CV_32F, 0, 1);
  const Segment stem = segment(50, 20, 50, 48);

  // the stem goes, and the bar and a duplicate of its right half are no junction without it
  const Graph doubled = Builder().build({segment(10, 50, 90, 50), segment(50, 50.6, 90, 50.6), stem}, gx, gy);
  EXPECT_TRUE(doubled.constraints(false).nodes.empty());
  for (const auto& edge : doubled.edges()) EXPECT_FALSE(edge.occluder);

  // the stem goes, and the two pieces of the bent bar stay joined
  std::vector<cv::Point2d> points;
  for (int i = 0; i <= 40; ++i) points.emplace_back(10 + i, 50);
  for (int i = 1; i <= 40; ++i) points.emplace_back(50 + i, 50 + 0.02 * i);
  for (int i = 0; i <= 28; ++i) points.emplace_back(50, 20 + i);
  const lsfm::EdgeSegmentVector supports{lsfm::EdgeSegment(0, 41), lsfm::EdgeSegment(41, 81),
                                         lsfm::EdgeSegment(81, 110)};
  const lsfm::EdgeSegmentVector chains{lsfm::EdgeSegment(0, 81), lsfm::EdgeSegment(81, 110)};
  const Graph bent =
      Builder().build({segment(10, 50, 50, 50), segment(50, 50, 90, 50.8), stem}, supports, points, chains, gx, gy);
  ASSERT_EQ(bent.nodes().size(), 5U);
  EXPECT_EQ(bent.nodes()[0].type, LineNodeType::Bend);
  EXPECT_TRUE(bent.nodes()[0].validated);
  EXPECT_EQ(bent.nodes()[0].count, 2U);
}

TEST(LineGraph, SetsUnusableSegmentsApart) {
  const double nan = std::numeric_limits<double>::quiet_NaN(), infinity = std::numeric_limits<double>::infinity();
  const lsfm::Line<double> broken(nan, nan, nan);
  const std::vector<Segment> segments{segment(10, 50, 49, 50), Segment(), segment(50, 10, 50, 49),
                                      Segment(broken, 0.0, 10.0),
                                      Segment(lsfm::Line<double>(1.0, 0.0, 5.0), 0.0, infinity)};
  const cv::Mat flat = cv::Mat::zeros(100, 100, CV_32F);
  EXPECT_EQ(Builder().build(segments, flat, flat).nodes().size(), 10U);

  const Graph graph = Builder().build(segments);
  EXPECT_EQ(graph.constraints(false).lines, (std::vector<std::size_t>{0, 2}));
  ASSERT_EQ(graph.nodes().size(), 9U);
  for (std::size_t line : {1U, 3U, 4U}) {
    const auto& node = graph.nodes()[graph.edges()[line].start];
    EXPECT_EQ(node.type, LineNodeType::Endpoint);
    EXPECT_TRUE(std::isnan(node.position[0]));
    EXPECT_EQ(node.covariance[0], infinity);
  }
}

TEST(LineGraph, LeavesShortSegmentsOutOfJunctions) {
  // A corner of two long segments, and a short one that ends at it too.
  const std::vector<Segment> segments{segment(10, 50, 50, 50), segment(50, 50, 50, 90), segment(50, 50, 55, 45)};

  EXPECT_EQ(Builder().build(segments).constraints(false).lines, (std::vector<std::size_t>{0, 1, 2}));

  Options longer;
  longer.min_length = 8;
  const Graph graph = Builder(longer).build(segments);
  EXPECT_EQ(graph.constraints(false).lines, (std::vector<std::size_t>{0, 1}));
  // The short segment keeps its edge, between two endpoints of its own.
  ASSERT_EQ(graph.edges().size(), 3U);
  EXPECT_EQ(graph.nodes()[graph.edges()[2].start].type, LineNodeType::Endpoint);
  EXPECT_EQ(graph.nodes()[graph.edges()[2].end].type, LineNodeType::Endpoint);
}

TEST(LineGraph, TakesSegmentsWithSwappedEndPoints) {
  const std::vector<Segment> segments{segment(10, 50, 49, 50), segment(50, 10, 50, 49), segment(51, 51, 90, 90)};
  std::vector<Segment> swapped = segments;
  for (Segment& s : swapped) s.endPointSwap();
  // bright below the horizontal segment, so that its edge has a direction of its own
  const cv::Mat flat = cv::Mat::zeros(100, 100, CV_32F);
  cv::Mat gy = flat.clone();
  gy(cv::Rect(0, 48, 48, 5)) = 1;

  for (const bool gradients : {false, true}) {
    const Graph expected = gradients ? Builder().build(segments, flat, gy) : Builder().build(segments);
    const Graph graph = gradients ? Builder().build(swapped, flat, gy) : Builder().build(swapped);
    ASSERT_EQ(graph.nodes().size(), expected.nodes().size());
    EXPECT_EQ(graph.constraints(false).lines, expected.constraints(false).lines);
    for (std::size_t i = 0; i != segments.size(); ++i) {
      const auto &edge = graph.edges()[i], &other = expected.edges()[i];
      EXPECT_EQ(edge.uncertainty.angle_variance, other.uncertainty.angle_variance);
      // the contrast directs an edge whatever the segment's own direction, which decides without one
      const bool directed = other.contrast > 0;
      EXPECT_EQ(directed, gradients && i == 0);
      EXPECT_EQ(edge.reversed, directed != other.reversed);
      const auto &from = graph.nodes()[edge.start].position,
                 &to = expected.nodes()[directed ? other.start : other.end].position;
      EXPECT_NEAR(from[0], to[0], 1e-9);
      EXPECT_NEAR(from[1], to[1], 1e-9);
      // the start point named by `reversed` is the one next to the edge's start node
      const auto start = edge.reversed ? swapped[i].endPoint() : swapped[i].startPoint();
      EXPECT_LT(std::hypot(start[0] - from[0], start[1] - from[1]), 2);
    }
  }
}

TEST(LineGraph, FindsRenderedCorners) {
  for (double noise : {0.0, 5.0}) {
    const Score total = renderedScenes(21, 12, noise);
    SCOPED_TRACE(testing::Message() << "noise " << noise << ", precision " << total.precision() << ", recall "
                                    << total.recall() << ", of separate junctions " << total.separateRecall()
                                    << ", mean normalized squared error " << total.meanNormalizedError() << ", known "
                                    << total.known);
    EXPECT_GE(total.known, 200U);
    EXPECT_GE(total.precision(), 0.9);
    EXPECT_GE(total.recall(), 0.75) << "junctions a few pixels apart included";
    EXPECT_GE(total.separateRecall(), 0.9);
    // two coordinates, so 2 if the covariance is right
    EXPECT_GE(total.meanNormalizedError(), 1);
    EXPECT_LE(total.meanNormalizedError(), 4);
  }
}

// Prints the figures of libs/lsd/README.md for three further sets of scenes.
TEST(LineGraph, ReportsFurtherRenderedScenes) {
  std::printf("| Set | Noise | Precision | Recall | Of separate junctions | Normalized squared error |\n");
  std::printf("| ---: | ---: | ---: | ---: | ---: | ---: |\n");
  for (const std::uint32_t seed : {1U, 2U, 3U}) {
    for (const double noise : {0.0, 5.0}) {
      const Score total = renderedScenes(seed, 48, noise);
      std::printf("| %u | %.0f | %.1f %% | %.1f %% | %.1f %% | %.2f |\n", seed, noise, 100 * total.precision(),
                  100 * total.recall(), 100 * total.separateRecall(), total.meanNormalizedError());
      EXPECT_GE(total.precision(), 0.9);
      EXPECT_GE(total.separateRecall(), 0.9);
    }
  }
}

template <class DETECTOR>
class LineGraphDetector : public testing::Test {};
using GraphDetectors = testing::
    Types<lsfm::LsdCC<double>, lsfm::LsdCP<double>, lsfm::LsdEL<double>, lsfm::LsdEP<double>, lsfm::LsdEL<float>>;
TYPED_TEST_SUITE(LineGraphDetector, GraphDetectors);

TYPED_TEST(LineGraphDetector, FindsCornersOfASquare) {
  using FT = typename TypeParam::float_type;
  TypeParam detector;
  detector.detect(render({rectangle({50, 50}, 50, 40, 20)}, {60, 180}, {100, 100}));
  const lsfm::LineGraph<FT> graph = lsfm::LineGraphBuilder<FT>().build(detector);
  ASSERT_EQ(graph.edges().size(), detector.lineSegments().size());
  // only detectors with a support range per segment know the chain it was split from
  using Extended = lsfm::LsdExt<FT, lsfm::Vec2, typename TypeParam::point_type>;
  constexpr bool kHasChains = std::is_base_of_v<Extended, TypeParam>;
  for (const auto& edge : graph.edges()) EXPECT_EQ(edge.chain >= 0, kHasChains);

  std::size_t found = 0;
  const auto constraints = graph.constraints();
  for (const cv::Point2d& corner : rectangle({50, 50}, 50, 40, 20)) {
    for (const auto& p : constraints.positions)
      if (std::hypot(static_cast<double>(p[0]) - corner.x, static_cast<double>(p[1]) - corner.y) < 1.5) ++found;
  }
  EXPECT_EQ(found, 4U);
}

TEST(LineGraph, DirectsEdgesAroundABrightRegion) {
  for (const bool bright : {true, false}) {
    Detector detector;
    detector.detect(render({rectangle({50, 50}, 50, 40, 20)}, {bright ? 60 : 180, bright ? 180 : 60}, {100, 100}));
    const auto& segments = detector.lineSegments();
    const Graph graph = Builder().build(detector);
    const auto constraints = graph.constraints();
    ASSERT_EQ(constraints.nodes.size(), 4U);
    for (std::size_t j = 0; j != 4; ++j) {
      ASSERT_EQ(constraints.offsets[j + 1] - constraints.offsets[j], 2U);
      // a closed outline: at every corner one edge ends and the next starts
      EXPECT_NE(constraints.roles[constraints.offsets[j]], constraints.roles[constraints.offsets[j] + 1]);
      for (std::size_t k = constraints.offsets[j]; k != constraints.offsets[j + 1]; ++k) {
        const std::size_t line = constraints.lines[k];
        const auto& edge = graph.edges()[line];
        const auto &from = graph.nodes()[edge.start].position, &to = graph.nodes()[edge.end].position;
        const lsfm::Vec2<double> middle((from[0] + to[0]) / 2, (from[1] + to[1]) / 2);
        // the brighter side lies on the right of the way from start to end, y pointing down
        const double right = (50 - middle[1]) * (to[0] - from[0]) - (50 - middle[0]) * (to[1] - from[1]);
        EXPECT_EQ(right > 0, bright);
        EXPECT_GT(edge.contrast, 0);
        EXPECT_NEAR(segments[line].distance(from), 0, 1);
      }
    }
  }
}

TEST(LineGraph, FlagsOcclusionsAndContrastReversals) {
  // a dark sheet half in front of a bright one
  Detector detector;
  detector.detect(render({rectangle({50, 50}, 60, 40, 0), rectangle({80, 50}, 40, 80, 0)}, {100, 220, 30}, {120, 100}));
  const Graph sheets = Builder().build(detector);
  std::size_t occlusions = 0;
  for (std::size_t n = 0; n != sheets.nodes().size(); ++n) {
    const auto& node = sheets.nodes()[n];
    EXPECT_EQ(node.occlusion, node.type == LineNodeType::T);
    if (!node.occlusion) continue;
    ++occlusions;
    EXPECT_NEAR(node.position[0], 60, 1);
    EXPECT_NEAR(std::abs(node.position[1] - 50), 20, 1);
    for (const auto& incidence : sheets.incidences(n)) {
      const auto& segment = detector.lineSegments()[incidence.line];
      const bool vertical = std::abs(segment.normalX()) > std::abs(segment.normalY());
      EXPECT_EQ(sheets.edges()[incidence.line].occluder, vertical) << "the front sheet's edge is the bar";
    }
  }
  EXPECT_EQ(occlusions, 2U);

  // on a chessboard every edge changes sides at a crossing
  const std::vector<Segment> cross{segment(10, 50, 49, 50), segment(51, 50, 90, 50), segment(50, 10, 50, 49),
                                   segment(50, 51, 50, 90)};
  cv::Mat board(101, 101, CV_8U, cv::Scalar(40));
  board(cv::Rect(0, 0, 50, 50)).setTo(200);
  board(cv::Rect(50, 50, 51, 51)).setTo(200);
  cv::Mat gx, gy;
  cv::Sobel(board, gx, CV_16S, 1, 0);
  cv::Sobel(board, gy, CV_16S, 0, 1);
  const Graph crossing = Builder().build(cross, gx, gy);
  ASSERT_EQ(crossing.constraints().types, std::vector<LineNodeType>{LineNodeType::X});
  for (const auto& edge : crossing.edges()) EXPECT_TRUE(edge.contrast_reversal);
  for (const auto& edge : sheets.edges()) EXPECT_FALSE(edge.contrast_reversal && !edge.occluder);
}

TEST(LineGraph, ExportsPointOnLineConstraints) {
  Detector detector;
  detector.detect(
      render({rectangle({50, 50}, 60, 40, 10), rectangle({80, 50}, 40, 80, 10)}, {60, 220, 140}, {120, 100}));
  const auto& segments = detector.lineSegments();
  const Graph graph = Builder().build(detector);
  const auto constraints = graph.constraints();

  const std::size_t count = constraints.nodes.size();
  ASSERT_GE(count, 6U);
  EXPECT_EQ(constraints.types.size(), count);
  EXPECT_EQ(constraints.positions.size(), count);
  EXPECT_EQ(constraints.covariances.size(), count);
  EXPECT_EQ(constraints.occlusions.size(), count);
  ASSERT_EQ(constraints.offsets.size(), count + 1);
  EXPECT_EQ(constraints.offsets.front(), 0U);
  EXPECT_EQ(constraints.offsets.back(), constraints.lines.size());
  EXPECT_EQ(constraints.roles.size(), constraints.lines.size());
  for (std::size_t j = 0; j != count; ++j) {
    const auto& node = graph.nodes()[constraints.nodes[j]];
    EXPECT_TRUE(node.validated);
    EXPECT_EQ(constraints.occlusions[j] != 0, node.type == LineNodeType::T);
    const auto& c = constraints.covariances[j];
    EXPECT_GT(c[0], 0);
    EXPECT_GT(c[0] * c[2] - c[1] * c[1], 0) << "a covariance is positive definite";
    ASSERT_GE(constraints.offsets[j + 1], constraints.offsets[j] + 2) << "one line constrains nothing";
    for (std::size_t k = constraints.offsets[j]; k != constraints.offsets[j + 1]; ++k) {
      ASSERT_LT(constraints.lines[k], segments.size());
      EXPECT_LE(std::abs(segments[constraints.lines[k]].distance(constraints.positions[j])), Options().max_distance);
    }
  }
  EXPECT_THROW(graph.incidences(graph.nodes().size()), std::out_of_range);
}

TEST(LineGraph, RefusesInvalidInput) {
  Options gap;
  gap.max_gap = -1;
  EXPECT_THROW(Builder{gap}, std::invalid_argument);
  Options angle;
  angle.min_angle = 0;
  EXPECT_THROW(Builder{angle}, std::invalid_argument);
  Options point;
  point.uncertainty.min_point_std = 0;
  EXPECT_THROW(Builder{point}, std::invalid_argument);

  Options length;
  length.min_length = -1;
  EXPECT_THROW(Builder{length}, std::invalid_argument);

  const std::vector<Segment> segments{segment(10, 50, 50, 50)};
  const std::vector<cv::Point> points{{10, 50}, {50, 50}};
  EXPECT_THROW(Builder().build(segments, {}, points, {}), std::invalid_argument);
  EXPECT_THROW(Builder().build(segments, {lsfm::EdgeSegment(0, 3)}, points, {}), std::invalid_argument);
  EXPECT_THROW(Builder().build(segments, cv::Mat::zeros(9, 9, CV_32F), cv::Mat::zeros(9, 8, CV_32F)),
               std::invalid_argument);
  EXPECT_THROW(Builder().build(segments, cv::Mat::zeros(9, 9, CV_32FC2), cv::Mat::zeros(9, 9, CV_32FC2)),
               std::invalid_argument);
}
