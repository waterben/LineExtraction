//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_chains.cpp
/// @brief Tests of the line detector that links edge pixels by local rules: each rule on hand-built edges, the chains
/// on drawn images, and the split and the fit against LsdCC

#include <gpu/detail/line_chains.hpp>
#include <lsd/lsd_cc.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

namespace {

using lsfm::detail::ChainEdges;
using lsfm::detail::ChainPoint;
using lsfm::detail::ChainSettings;
using lsfm::detail::FittedRange;
using lsfm::detail::LineChains;
using lsfm::detail::PointRange;

/// Polygons, circles and thick lines, whose straight and curved edges have every direction.
cv::Mat shapes_image() {
  cv::Mat img(360, 480, CV_8UC1, cv::Scalar(30));
  const std::vector<cv::Point> quad{{30, 50}, {170, 25}, {195, 160}, {55, 180}};
  const std::vector<cv::Point> triangle{{260, 30}, {450, 90}, {300, 170}};
  cv::fillConvexPoly(img, quad, cv::Scalar(220));
  cv::fillConvexPoly(img, triangle, cv::Scalar(140), cv::LINE_AA);
  cv::circle(img, cv::Point(110, 270), 70, cv::Scalar(200), cv::FILLED);
  cv::circle(img, cv::Point(400, 280), 45, cv::Scalar(90), 4, cv::LINE_AA);
  cv::ellipse(img, cv::Point(260, 260), cv::Size(80, 30), 20, 0, 360, cv::Scalar(170), cv::FILLED);
  cv::line(img, cv::Point(200, 200), cv::Point(470, 215), cv::Scalar(230), 3);
  cv::line(img, cv::Point(215, 330), cv::Point(350, 355), cv::Scalar(120), 2, cv::LINE_AA);
  cv::rectangle(img, cv::Rect(360, 190, 90, 40), cv::Scalar(180), cv::FILLED);
  return img;
}

/// Uniform noise with a fixed seed, blurred so that the edges form chains long enough to split.
cv::Mat noise_image(int seed, double sigma) {
  cv::Mat img(240, 320, CV_8UC1);
  cv::RNG rng(static_cast<std::uint64_t>(seed));
  rng.fill(img, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(img, img, cv::Size(0, 0), sigma);
  return img;
}

std::vector<cv::Mat> images() {
  cv::Mat blurred;
  cv::GaussianBlur(shapes_image(), blurred, cv::Size(5, 5), 1.2);
  cv::Mat noisy = shapes_image();
  cv::Mat noise(noisy.size(), CV_8UC1);
  cv::RNG rng(7);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 40);
  noisy += noise;
  return {shapes_image(), blurred, noisy, noise_image(1, 1.0), noise_image(2, 2.0), noise_image(3, 4.0)};
}

/// An edge pixel of a hand-built map, its direction numbered as LsdCC numbers it.
struct Pixel {
  int x;
  int y;
  int direction;
  int magnitude = 200;
};

/// A 12x12 map of the given edge pixels, in which a chain needs a magnitude above 100.
ChainEdges edges_of(const std::vector<Pixel>& pixels) {
  ChainEdges edges;
  edges.direction_map = cv::Mat(12, 12, CV_8SC1, cv::Scalar(-1));
  edges.magnitude = cv::Mat::zeros(12, 12, CV_32SC1);
  edges.high = 100;
  for (const Pixel& p : pixels) {
    // FastNMS8 numbers the directions turned by 180 degrees.
    edges.direction_map.at<signed char>(p.y, p.x) = static_cast<signed char>(p.direction ^ 4);
    edges.magnitude.at<int>(p.y, p.x) = p.magnitude;
  }
  return edges;
}

std::vector<ChainPoint> linked_points(const std::vector<Pixel>& pixels, int min_pixels = 2) {
  LineChains out;
  lsfm::detail::link_chains(edges_of(pixels), min_pixels, out);
  return out.points;
}

using Points = std::vector<ChainPoint>;

bool neighbors(const ChainPoint& a, const ChainPoint& b) {
  return std::max(std::abs(a.x - b.x), std::abs(a.y - b.y)) == 1;
}

/// A bright half plane whose boundary has a slope against the x axis, or against the y axis when steep.
cv::Mat half_plane(double slope, bool steep, int line_type) {
  cv::Mat img(200, 200, CV_8UC1, cv::Scalar(20));
  std::vector<cv::Point> corners{
      {0, static_cast<int>(100 - slope * 99.5)}, {199, static_cast<int>(100 + slope * 99.5)}, {199, 199}, {0, 199}};
  if (steep) {
    for (cv::Point& corner : corners) std::swap(corner.x, corner.y);
  }
  cv::fillConvexPoly(img, corners, cv::Scalar(220), line_type);
  return img;
}

long long chord_distance(const ChainPoint& first, const ChainPoint& last, const ChainPoint& point) {
  const long long dx = last.x - first.x;
  const long long dy = last.y - first.y;
  return std::llabs(dx * (point.y - first.y) - dy * (point.x - first.x));
}

/// The chains whose first split compares angles: a plateau of farthest points away from both ends.
int count_angle_checks(const std::vector<ChainPoint>& points,
                       const std::vector<PointRange>& chains,
                       double error_distance) {
  int checks = 0;
  for (const PointRange& chain : chains) {
    const ChainPoint& first = points[static_cast<std::size_t>(chain.begin)];
    const ChainPoint& last = points[static_cast<std::size_t>(chain.end - 1)];
    long long max_distance = 0;
    int farthest = chain.begin;
    int plateau = 0;
    for (int i = chain.begin + 1; i < chain.end - 1; ++i) {
      const long long distance = chord_distance(first, last, points[static_cast<std::size_t>(i)]);
      if (distance > max_distance) {
        max_distance = distance;
        farthest = i;
        plateau = 0;
      } else if (distance == max_distance && i == farthest + plateau + 1) {
        ++plateau;
      }
    }
    const double length = std::hypot(last.x - first.x, last.y - first.y);
    if (static_cast<double>(max_distance) > error_distance * length && plateau != 0 && chain.begin + 3 <= farthest &&
        farthest + plateau + 4 <= chain.end) {
      ++checks;
    }
  }
  return checks;
}

TEST(LineChains, APixelTakesTheSuccessorTheRulesName) {
  const Pixel p{5, 5, 4};
  const ChainPoint start{5, 5};
  const ChainPoint straight{6, 5};
  const ChainPoint up{6, 6};    // towards the next higher direction
  const ChainPoint down{6, 4};  // towards the next lower direction
  // Straight ahead wins over stronger pixels beside it.
  EXPECT_EQ(linked_points({p, {6, 5, 4, 101}, {6, 6, 4, 300}, {6, 4, 4, 300}}), (Points{start, straight}));
  EXPECT_EQ(linked_points({p, {6, 6, 4}}), (Points{start, up}));
  EXPECT_EQ(linked_points({p, {6, 4, 4}}), (Points{start, down}));
  // Beside it, the same direction wins over the greater magnitude.
  EXPECT_EQ(linked_points({p, {6, 6, 4, 200}, {6, 4, 3, 300}}), (Points{start, up}));
  EXPECT_EQ(linked_points({p, {6, 6, 5, 300}, {6, 4, 4, 200}}), (Points{start, down}));
  EXPECT_EQ(linked_points({p, {6, 6, 4, 200}, {6, 4, 4, 300}}), (Points{start, down}));
  EXPECT_EQ(linked_points({p, {6, 6, 4, 300}, {6, 4, 4, 200}}), (Points{start, up}));
  EXPECT_EQ(linked_points({p, {6, 6, 4, 200}, {6, 4, 4, 200}}), (Points{start, up}));
  // On a diagonal the pixels beside the straight one win over it.
  EXPECT_EQ(linked_points({{5, 5, 5}, {6, 6, 5}, {7, 7, 5}}), (Points{{5, 5}, {6, 6}, {7, 7}}));
  EXPECT_EQ(linked_points({{5, 5, 5}, {5, 6, 6}, {6, 6, 5, 300}, {5, 7, 6}}), (Points{{5, 5}, {5, 6}, {5, 7}}));
  // A direction two turns away cannot follow.
  EXPECT_TRUE(linked_points({p, {6, 5, 6}}).empty());
}

TEST(LineChains, AForkKeepsTheClaimantTheRulesName) {
  const Pixel q{5, 5, 4};
  const ChainPoint kept{5, 5};
  const ChainPoint west{4, 5};
  const ChainPoint north_west{4, 4};
  const ChainPoint south_west{4, 6};
  // The smaller turn between the step and the direction, over the greater magnitude.
  EXPECT_EQ(linked_points({q, {4, 5, 4, 200}, {4, 4, 4, 300}}), (Points{west, kept}));
  // A claimant that is claimed itself, over the smaller turn.
  EXPECT_EQ(linked_points({q, {4, 5, 4}, {4, 4, 4}, {3, 4, 4}}), (Points{{3, 4}, north_west, kept}));
  // Then the greater magnitude, then the smaller index.
  EXPECT_EQ(linked_points({q, {4, 4, 5, 200}, {4, 6, 3, 300}}), (Points{south_west, kept}));
  EXPECT_EQ(linked_points({q, {4, 4, 5, 300}, {4, 6, 3, 200}}), (Points{north_west, kept}));
  EXPECT_EQ(linked_points({q, {4, 4, 5, 200}, {4, 6, 3, 200}}), (Points{north_west, kept}));
}

TEST(LineChains, ACycleIsCutBeforeItsFirstPixel) {
  // An octagon whose every pixel points at the next one, listed from the middle.
  const std::vector<Pixel> octagon{{6, 5, 0}, {5, 5, 1}, {4, 4, 2}, {4, 3, 3},
                                   {5, 2, 4}, {6, 2, 5}, {7, 3, 6}, {7, 4, 7}};
  const Points expected{{5, 2}, {6, 2}, {7, 3}, {7, 4}, {6, 5}, {5, 5}, {4, 4}, {4, 3}};
  EXPECT_EQ(linked_points(octagon, 8), expected);

  // A closed run of corners: the cut makes the first pixel the head and the last one the tail, which both stay.
  const std::vector<Pixel> diamond{{5, 2, 5}, {6, 2, 5}, {6, 3, 5}, {7, 3, 6}, {7, 4, 7}, {6, 4, 7},
                                   {6, 5, 0}, {5, 5, 1}, {5, 4, 1}, {4, 4, 2}, {4, 3, 3}, {4, 2, 4}};
  EXPECT_EQ(linked_points(diamond), (Points{{4, 2}, {5, 2}, {6, 3}, {7, 4}, {6, 5}, {5, 4}, {4, 3}}));
}

TEST(LineChains, ADiagonalTwoPixelsWideKeepsOneSide) {
  // The two sides of a 45 degree edge, all of direction 5.
  std::vector<Pixel> edge;
  for (int i = 1; i < 9; ++i) {
    edge.push_back({i, i, 5});
    if (i < 8) edge.push_back({i, i + 1, 5});
  }
  Points side;
  for (int i = 1; i < 9; ++i) side.push_back({static_cast<short>(i), static_cast<short>(i)});
  EXPECT_EQ(linked_points(edge, 8), side);
  // The pixels of the other side do not count for the length.
  EXPECT_TRUE(linked_points(edge, 9).empty());
  // They count for the threshold.
  for (Pixel& p : edge) p.magnitude = 100;
  EXPECT_TRUE(linked_points(edge, 8).empty());
  edge[1].magnitude = 101;
  EXPECT_EQ(linked_points(edge, 8), side);
}

TEST(LineChains, AShortChainAndAChainWithoutASeedAreDropped) {
  std::vector<Pixel> row{{2, 5, 4, 100}, {3, 5, 4, 100}, {4, 5, 4, 100}, {5, 5, 4, 100}, {6, 5, 4, 100}};
  EXPECT_TRUE(linked_points(row, 5).empty());
  row[3].magnitude = 101;
  EXPECT_EQ(linked_points(row, 5).size(), 5U);
  EXPECT_TRUE(linked_points(row, 6).empty());
}

TEST(LineChains, AStraightEdgeIsOneChain) {
  cv::Mat img(60, 200, CV_8UC1, cv::Scalar(20));
  img.rowRange(30, 60).setTo(220);
  const LineChains out = lsfm::detail::detect_line_chains(img, ChainSettings{});
  ASSERT_EQ(out.chains.size(), 1U);
  EXPECT_EQ(out.points.size(), 198U);
  ASSERT_EQ(out.segments.size(), 1U);
  EXPECT_NEAR(std::abs(out.segments[0].ny), 1.F, 1e-6F);
}

TEST(LineChains, AStaircaseEdgeIsOneChain) {
  for (const int line_type : {static_cast<int>(cv::LINE_8), static_cast<int>(cv::LINE_AA)}) {
    for (const double slope : {0.02, 0.1, 0.33, 0.5, 0.7, 0.95, 1.0, -0.33, -0.7, -0.95, -1.0}) {
      for (const bool steep : {false, true}) {
        SCOPED_TRACE("slope " + std::to_string(slope) + (steep ? " steep" : " flat") + " line type " +
                     std::to_string(line_type));
        const LineChains out = lsfm::detail::detect_line_chains(half_plane(slope, steep, line_type), ChainSettings{});
        EXPECT_EQ(out.chains.size(), 1U);
        EXPECT_GE(out.points.size(), 195U);
      }
    }
  }
}

TEST(LineChains, AClosedContourIsOneChain) {
  for (const int radius : {10, 25, 40, 61, 80}) {
    SCOPED_TRACE(radius);
    cv::Mat img(200, 200, CV_8UC1, cv::Scalar(20));
    cv::circle(img, cv::Point(100, 100), radius, cv::Scalar(220), cv::FILLED);
    const LineChains out = lsfm::detail::detect_line_chains(img, ChainSettings{});
    ASSERT_EQ(out.chains.size(), 1U);
    EXPECT_GE(out.points.size(), static_cast<std::size_t>(5 * radius));
    EXPECT_TRUE(neighbors(out.points.front(), out.points.back()));
  }
}

TEST(LineChains, TheChainsOfAnImageAreConsistent) {
  const ChainSettings settings;
  std::size_t chains = 0;
  for (const cv::Mat& img : images()) {
    const ChainEdges edges = lsfm::detail::find_edges(img, settings);
    LineChains out;
    lsfm::detail::link_chains(edges, settings.min_pixels, out);
    cv::Mat used = cv::Mat::zeros(img.size(), CV_8UC1);
    int end = 0;
    int head = -1;
    for (const PointRange& chain : out.chains) {
      ASSERT_EQ(chain.begin, end);
      ASSERT_GE(chain.end - chain.begin, settings.min_pixels);
      end = chain.end;
      const ChainPoint& first = out.points[static_cast<std::size_t>(chain.begin)];
      ASSERT_GT(first.y * img.cols + first.x, head);
      head = first.y * img.cols + first.x;
      for (int i = chain.begin; i < chain.end; ++i) {
        const ChainPoint& p = out.points[static_cast<std::size_t>(i)];
        const int direction = edges.direction_map.at<signed char>(p.y, p.x);
        ASSERT_GE(direction, 0);
        ASSERT_EQ(used.at<uchar>(p.y, p.x), 0);
        used.at<uchar>(p.y, p.x) = 1;
        if (i == chain.begin) continue;
        const ChainPoint& before = out.points[static_cast<std::size_t>(i - 1)];
        ASSERT_TRUE(neighbors(before, p));
        const int turn = (direction - edges.direction_map.at<signed char>(before.y, before.x)) & 7;
        // One turn per link, and a corner that went may lie between the two.
        ASSERT_TRUE(turn <= 2 || turn >= 6) << turn;
      }
    }
    ASSERT_EQ(static_cast<std::size_t>(end), out.points.size());
    chains += out.chains.size();
  }
  EXPECT_GT(chains, 500U);
}

TEST(LineChains, AnImageWithoutEdgesGivesNothing) {
  std::vector<cv::Mat> inputs{cv::Mat(40, 50, CV_8UC1, cv::Scalar(90))};
  for (const cv::Size size : {cv::Size(1, 1), cv::Size(2, 2), cv::Size(3, 3), cv::Size(1, 40), cv::Size(40, 2)}) {
    cv::Mat img(size, CV_8UC1);
    cv::RNG rng(5);
    rng.fill(img, cv::RNG::UNIFORM, 0, 256);
    inputs.push_back(img);
  }
  for (const cv::Mat& img : inputs) {
    SCOPED_TRACE(img.size());
    const LineChains out = lsfm::detail::detect_line_chains(img, ChainSettings{});
    EXPECT_TRUE(out.points.empty());
    EXPECT_TRUE(out.chains.empty());
    EXPECT_TRUE(out.segments.empty());
  }
}

TEST(LineChains, AnotherImageTypeThrows) {
  for (const cv::Mat& img :
       {cv::Mat(), cv::Mat(8, 8, CV_8UC3, cv::Scalar(0)), cv::Mat(8, 8, CV_16SC1, cv::Scalar(0))}) {
    EXPECT_THROW(static_cast<void>(lsfm::detail::detect_line_chains(img, ChainSettings{})), cv::Exception);
  }
}

TEST(LineChains, SplitAndFitEqualLsdCc) {
  struct Setting {
    int min_pixels;
    float error_distance;
  };
  double max_angle = 0.0;
  double max_offset = 0.0;
  std::size_t compared = 0;
  std::size_t splits = 0;
  int angle_checks = 0;
  for (const Setting setting : {Setting{10, 2.F}, Setting{5, 2.F}, Setting{10, 1.F}, Setting{3, 0.5F}}) {
    lsfm::LsdCC<float> lsd(0.004F, 0.012F, setting.min_pixels, 0, setting.error_distance, 0);
    ChainSettings settings;
    settings.min_pixels = setting.min_pixels;
    settings.error_distance = setting.error_distance;
    for (const cv::Mat& img : images()) {
      SCOPED_TRACE(std::to_string(setting.min_pixels) + " " + std::to_string(setting.error_distance) + " " +
                   std::to_string(compared));
      lsd.detect(img);

      LineChains chains;
      for (const auto& point : lsd.points()) {
        chains.points.push_back(
            ChainPoint{static_cast<short>(lsfm::getX(point)), static_cast<short>(lsfm::getY(point))});
      }
      for (const auto& segment : lsd.lineSupportSegments()) {
        chains.chains.push_back(PointRange{static_cast<int>(segment.begin()), static_cast<int>(segment.end())});
      }
      std::vector<PointRange> expected;
      for (const auto& segment : lsd.segments()) {
        expected.push_back(PointRange{static_cast<int>(segment.begin()), static_cast<int>(segment.end())});
      }
      angle_checks += count_angle_checks(chains.points, chains.chains, static_cast<double>(setting.error_distance));

      const std::vector<PointRange> ranges = lsfm::detail::split_chains(chains.points, chains.chains, settings);
      ASSERT_EQ(ranges.size(), expected.size());
      for (std::size_t i = 0; i < ranges.size(); ++i) {
        ASSERT_EQ(ranges[i].begin, expected[i].begin) << i;
        ASSERT_EQ(ranges[i].end, expected[i].end) << i;
      }
      splits += ranges.size() - std::min(ranges.size(), chains.chains.size());

      chains.segments = lsfm::detail::fit_ranges(chains.points, ranges);
      const auto segments = lsfm::detail::to_line_segments<float>(chains);
      ASSERT_EQ(segments.size(), lsd.lineSegments().size());
      for (std::size_t i = 0; i < segments.size(); ++i) {
        const auto& ours = segments[i];
        const auto& theirs = lsd.lineSegments()[i];
        const double nx = -static_cast<double>(ours.directionY());
        const double ny = static_cast<double>(ours.directionX());
        const double their_nx = -static_cast<double>(theirs.directionY());
        const double their_ny = static_cast<double>(theirs.directionX());
        // Points that spread equally in every direction, such as a small closed square, have no line in either.
        if (std::isnan(their_ny)) {
          ASSERT_TRUE(std::isnan(ny)) << i;
          continue;
        }
        const double dot = nx * their_nx + ny * their_ny;
        const double cross = nx * their_ny - ny * their_nx;
        const double angle = std::atan2(std::abs(cross), std::abs(dot));
        // A normal of the opposite sign runs the segment the other way.
        const auto start = dot < 0 ? ours.endPoint() : ours.startPoint();
        const auto end = dot < 0 ? ours.startPoint() : ours.endPoint();
        const auto distance = [](const auto& a, const auto& b) {
          return static_cast<double>(std::hypot(lsfm::getX(a) - lsfm::getX(b), lsfm::getY(a) - lsfm::getY(b)));
        };
        const double offset = std::max(distance(start, theirs.startPoint()), distance(end, theirs.endPoint()));
        ASSERT_LE(angle, 1e-4) << i;
        ASSERT_LE(offset, 1e-2) << i;
        max_angle = std::max(max_angle, angle);
        max_offset = std::max(max_offset, offset);
        ++compared;
      }
    }
  }
  std::cout << compared << " segments, " << splits << " splits, " << angle_checks << " angle checks; largest deviation "
            << max_angle << " rad, " << max_offset << " px\n";
  EXPECT_GT(splits, 100U);
  EXPECT_GT(angle_checks, 0);
}

}  // namespace
