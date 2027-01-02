//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_chains.cpp
/// @brief Tests of the line detector that links edge pixels by local rules: each rule on hand-built edges, the chains
/// on drawn images, the split and the fit against LsdCC, and the CUDA kernels against the CPU form

#include <gpu/detail/chain_switch.hpp>
#include <gpu/detail/device_frame.hpp>
#include <gpu/detail/device_line_chains.hpp>
#include <gpu/detail/line_chains.hpp>
#include <gpu/environment.hpp>
#include <gpu/lbd.hpp>
#include <imgproc/derivative.hpp>
#include <lsd/lsd_cc.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::LbdSpec;
using lsfm::SwitchedLbd;
using lsfm::detail::ChainEdges;
using lsfm::detail::ChainPoint;
using lsfm::detail::ChainSettings;
using lsfm::detail::ChainTimes;
using lsfm::detail::DeviceFrame;
using lsfm::detail::DeviceLineChains;
using lsfm::detail::FittedRange;
using lsfm::detail::LbdBands;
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

std::vector<ChainPoint> linked_points(const std::vector<Pixel>& pixels, int min_pixels = 2, int max_gap = 0) {
  LineChains out;
  lsfm::detail::link_chains(edges_of(pixels), min_pixels, max_gap, out);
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

TEST(LineChains, AChainGoesOnBehindAGap) {
  const std::vector<Pixel> row{{1, 5, 4}, {2, 5, 4}, {5, 5, 4}, {6, 5, 4}};
  const Points joined{{1, 5}, {2, 5}, {5, 5}, {6, 5}};
  EXPECT_TRUE(linked_points(row, 3, 0).empty());
  EXPECT_TRUE(linked_points(row, 3, 1).empty());
  EXPECT_EQ(linked_points(row, 3, 2), joined);
  EXPECT_EQ(linked_points(row, 3, 32767), joined);
  // The step out of the gap may turn to either side.
  EXPECT_EQ(linked_points({{1, 5, 4}, {2, 5, 4}, {4, 6, 4}, {5, 6, 4}}, 3, 1),
            (Points{{1, 5}, {2, 5}, {4, 6}, {5, 6}}));
  EXPECT_EQ(linked_points({{1, 5, 4}, {2, 5, 4}, {4, 4, 4}, {5, 4, 4}}, 3, 1),
            (Points{{1, 5}, {2, 5}, {4, 4}, {5, 4}}));
  // On a diagonal the search goes along the diagonal.
  EXPECT_EQ(linked_points({{1, 1, 5}, {2, 2, 5}, {4, 4, 5}, {5, 5, 5}}, 3, 1),
            (Points{{1, 1}, {2, 2}, {4, 4}, {5, 5}}));
  // The search ends at the border of the map.
  EXPECT_EQ(linked_points({{9, 5, 4}, {10, 5, 4}}, 2, 5), (Points{{9, 5}, {10, 5}}));
}

TEST(LineChains, WhatEndsAGapSearch) {
  // A chain of another direction, although it could follow without a gap.
  EXPECT_TRUE(linked_points({{1, 5, 4}, {2, 5, 4}, {4, 5, 5}, {5, 6, 5}}, 3, 1).empty());
  // An edge pixel in the way.
  EXPECT_TRUE(linked_points({{1, 5, 4}, {2, 5, 4}, {4, 5, 0}, {6, 5, 4}, {7, 5, 4}}, 3, 4).empty());
  // A pixel that is not the first of its chain: (5, 5) belongs to (4, 6).
  const std::vector<Pixel> passing{{1, 5, 4}, {2, 5, 4}, {4, 6, 3}, {5, 5, 4}, {6, 5, 4}};
  EXPECT_EQ(linked_points(passing, 3, 4), (Points{{4, 6}, {5, 5}, {6, 5}}));
}

TEST(LineChains, OfTwoClaimsOverAGapTheRulesNameOneIsKept) {
  const Pixel first{8, 5, 4};
  const Pixel second{9, 5, 4};
  // The shorter gap, although the longer one is straight and comes first.
  EXPECT_EQ(linked_points({{3, 5, 4}, {4, 5, 4}, {5, 7, 4}, {6, 6, 4}, first, second}, 4, 3),
            (Points{{5, 7}, {6, 6}, {8, 5}, {9, 5}}));
  // Then the straight one, although the other one comes first.
  EXPECT_EQ(linked_points({{5, 4, 4}, {6, 4, 4}, {5, 5, 4}, {6, 5, 4}, first, second}, 4, 1),
            (Points{{5, 5}, {6, 5}, {8, 5}, {9, 5}}));
  // Then the first one.
  EXPECT_EQ(linked_points({{5, 4, 4}, {6, 4, 4}, {5, 6, 4}, {6, 6, 4}, first, second}, 4, 1),
            (Points{{5, 4}, {6, 4}, {8, 5}, {9, 5}}));
}

TEST(LineChains, AContourClosedOverAGapIsCutBeforeItsFirstPixel) {
  const std::vector<Pixel> ring{{6, 2, 4}, {7, 2, 5}, {8, 3, 6}, {8, 4, 7}, {7, 5, 0}, {6, 5, 0},
                                {5, 5, 0}, {4, 5, 1}, {3, 4, 2}, {3, 3, 3}, {4, 2, 4}};
  Points open;
  for (const Pixel& p : ring) open.push_back({static_cast<short>(p.x), static_cast<short>(p.y)});
  EXPECT_EQ(linked_points(ring), open);
  Points closed = open;
  std::rotate(closed.begin(), closed.end() - 1, closed.end());
  EXPECT_EQ(linked_points(ring, 2, 1), closed);
}

/// The points of a chain that starts in the middle of the map and goes one step after the other, each a direction as
/// LsdCC numbers it. -1 is a step of two pixels to the right, over a gap.
Points walk(const std::vector<int>& steps) {
  const std::vector<cv::Point> offsets{{-1, 0}, {-1, -1}, {0, -1}, {1, -1}, {1, 0}, {1, 1}, {0, 1}, {-1, 1}};
  Points points{{50, 50}};
  for (const int step : steps) {
    const cv::Point offset = step < 0 ? cv::Point(2, 0) : offsets[static_cast<std::size_t>(step)];
    points.push_back({static_cast<short>(points.back().x + offset.x), static_cast<short>(points.back().y + offset.y)});
  }
  return points;
}

/// The first point of every piece but the first of a chain.
std::vector<int> cuts_of(const std::vector<int>& steps) {
  const Points points = walk(steps);
  const int size = static_cast<int>(points.size());
  const std::vector<PointRange> pieces = lsfm::detail::cut_chains(points, {PointRange{0, size}});
  std::vector<int> cuts;
  for (std::size_t i = 1; i < pieces.size(); ++i) {
    EXPECT_EQ(pieces[i].begin, pieces[i - 1].end);
    cuts.push_back(pieces[i].begin);
  }
  EXPECT_EQ(pieces.front().begin, 0);
  EXPECT_EQ(pieces.back().end, size);
  return cuts;
}

TEST(LineChains, AChainIsCutAtASharpCorner) {
  using Cuts = std::vector<int>;
  // Point 4 is the corner, reached by the fourth step.
  EXPECT_EQ(cuts_of({4, 4, 4, 4, 6, 6, 6, 6}), Cuts{4});
  // A turn of more than a right angle leaves the corner to the piece before it.
  EXPECT_EQ(cuts_of({4, 4, 4, 4, 7, 7, 7, 7}), Cuts{5});
  // A right angle with a bevel of one step.
  EXPECT_EQ(cuts_of({4, 4, 4, 4, 5, 6, 6, 6}), Cuts{5});
  // A corner whose second step goes on as its first one.
  EXPECT_EQ(cuts_of({4, 4, 4, 4, 6, 5, 6, 5, 5}), Cuts{5});
  // At the end of a chain, where only one step follows.
  EXPECT_EQ(cuts_of({4, 4, 4, 4, 6, 6}), Cuts{4});
  // No corner: a straight chain, a staircase, a bend of half a right angle and an arc.
  EXPECT_EQ(cuts_of({4, 4, 4, 4, 4, 4}), Cuts{});
  EXPECT_EQ(cuts_of({4, 5, 4, 5, 4, 5}), Cuts{});
  EXPECT_EQ(cuts_of({4, 4, 4, 5, 5, 5}), Cuts{});
  EXPECT_EQ(cuts_of({4, 4, 5, 5, 6, 6, 7, 7, 0, 0}), Cuts{});
  // Too short for a step before the last one.
  EXPECT_EQ(cuts_of({4, 6}), Cuts{});
  // A step over a gap is compared with none.
  EXPECT_EQ(cuts_of({4, 4, -1, 4, 4}), Cuts{});
  EXPECT_EQ(cuts_of({4, 4, 4, -1, 6, 6, 6}), Cuts{4});
}

TEST(LineChains, ThePiecesOfEveryChainStayInItsRange) {
  Points points = walk({4, 4, 4, 4, 6, 6, 6, 6});
  const Points other = walk({6, 6, 6, 6});
  points.insert(points.end(), other.begin(), other.end());
  const std::vector<PointRange> expected{{0, 4}, {4, 9}, {9, 14}};
  EXPECT_EQ(lsfm::detail::cut_chains(points, {PointRange{0, 9}, PointRange{9, 14}}), expected);
  EXPECT_TRUE(lsfm::detail::cut_chains({}, {}).empty());
}

TEST(LineChains, TheCornerRuleKeepsASegmentFromRunningAroundACorner) {
  // Two sides that meet at a corner; the split alone may leave a pixel or two of one side to the other.
  const cv::Mat img = shapes_image();
  ChainSettings settings;
  const LineChains plain = lsfm::detail::detect_line_chains(img, settings);
  settings.corner_rule = true;
  const LineChains cut = lsfm::detail::detect_line_chains(img, settings);
  EXPECT_TRUE(cut.points == plain.points);
  EXPECT_TRUE(cut.chains == plain.chains);
  const std::vector<PointRange> pieces = lsfm::detail::cut_chains(cut.points, cut.chains);
  ASSERT_GT(pieces.size(), cut.chains.size());
  // No segment reaches over the border of two pieces.
  std::size_t piece = 0;
  for (const FittedRange& segment : cut.segments) {
    while (pieces[piece].end <= segment.range.begin) ++piece;
    EXPECT_LE(segment.range.end, pieces[piece].end);
  }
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

/// Checks the chains of the test images.
/// @return The number of chains and the number of gaps in them.
std::pair<std::size_t, std::size_t> check_chains(int max_gap) {
  const ChainSettings settings;
  std::size_t chains = 0;
  std::size_t gaps = 0;
  const auto check = [&](const cv::Mat& img) {
    const ChainEdges edges = lsfm::detail::find_edges(img, settings);
    LineChains out;
    lsfm::detail::link_chains(edges, settings.min_pixels, max_gap, out);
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
        const signed char direction = edges.direction_map.at<signed char>(p.y, p.x);
        ASSERT_GE(direction, 0);
        ASSERT_EQ(used.at<uchar>(p.y, p.x), 0);
        used.at<uchar>(p.y, p.x) = 1;
        if (i == chain.begin) continue;
        const ChainPoint& before = out.points[static_cast<std::size_t>(i - 1)];
        const int step = std::max(std::abs(p.x - before.x), std::abs(p.y - before.y));
        ASSERT_GE(step, 1);
        ASSERT_LE(step, max_gap + 1);
        if (step > 1) {
          ++gaps;
          ASSERT_EQ(direction, edges.direction_map.at<signed char>(before.y, before.x));
          continue;
        }
        const int turn = (direction - edges.direction_map.at<signed char>(before.y, before.x)) & 7;
        // One turn per link, and a corner that went may lie between the two.
        ASSERT_TRUE(turn <= 2 || turn >= 6) << turn;
      }
    }
    ASSERT_EQ(static_cast<std::size_t>(end), out.points.size());
    chains += out.chains.size();
  };
  for (const cv::Mat& img : images()) check(img);
  return {chains, gaps};
}

TEST(LineChains, TheChainsOfAnImageAreConsistent) {
  const auto [chains, gaps] = check_chains(0);
  EXPECT_GT(chains, 500U);
  EXPECT_EQ(gaps, 0U);
  for (const int max_gap : {1, 3, 20}) {
    SCOPED_TRACE(max_gap);
    EXPECT_GT(check_chains(max_gap).second, 20U);
  }
}

TEST(LineChains, TheNumberOfThreadsDoesNotChangeTheResult) {
  const int threads = cv::getNumThreads();
  std::vector<cv::Mat> frames = images();
  // Contours that cross many rows, and chains whose heads lie far apart from each other.
  cv::Mat tall(2000, 300, CV_8UC1, cv::Scalar(20));
  cv::ellipse(tall, cv::Point(150, 1000), cv::Size(120, 950), 3, 0, 360, cv::Scalar(200), 9);
  frames.push_back(tall);
  for (const cv::Mat& image : frames) {
    const ChainEdges edges = lsfm::detail::find_edges(image, ChainSettings{});
    // The longer gaps reach over more than one stripe of rows.
    for (const int max_gap : {0, 3, 80}) {
      LineChains one;
      cv::setNumThreads(1);
      lsfm::detail::link_chains(edges, 2, max_gap, one);
      cv::setNumThreads(threads);
      LineChains several;
      lsfm::detail::link_chains(edges, 2, max_gap, several);
      ASSERT_FALSE(one.chains.empty());
      EXPECT_TRUE(one.points == several.points);
      EXPECT_TRUE(one.chains == several.chains);
    }
  }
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

TEST(LineChains, SettingsOutOfRangeThrow) {
  const cv::Mat img = shapes_image();
  const auto detect = [&](const ChainSettings& settings) {
    static_cast<void>(lsfm::detail::detect_line_chains(img, settings));
  };
  ChainSettings settings;
  settings.kernel_size = 9;
  EXPECT_THROW(detect(settings), cv::Exception);
  settings = ChainSettings{};
  settings.min_pixels = 1;
  EXPECT_THROW(detect(settings), cv::Exception);
  settings = ChainSettings{};
  settings.error_distance = -1.F;
  EXPECT_THROW(detect(settings), cv::Exception);
  for (const int max_gap : {-1, 32768}) {
    settings = ChainSettings{};
    settings.max_gap = max_gap;
    EXPECT_THROW(detect(settings), cv::Exception);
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
      for (const auto& segment : lsd.segments()) {
        chains.chains.push_back(PointRange{static_cast<int>(segment.begin()), static_cast<int>(segment.end())});
      }
      std::vector<PointRange> expected;
      for (const auto& segment : lsd.lineSupportSegments()) {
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

/// The kernels on device 0, or null, in which case the running test is skipped or, where a device is required, failed.
std::unique_ptr<DeviceLineChains> make_device() {
  try {
    return std::make_unique<DeviceLineChains>(0);
  } catch (const std::out_of_range& error) {
    if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
      ADD_FAILURE() << error.what() << ", and LSFM_REQUIRE_CUDA_DEVICE is set";
    } else {
      [] { GTEST_SKIP() << "no CUDA device"; }();
    }
    return nullptr;
  }
}

/// How far the lines of the device are from the reference's.
struct Deviation {
  double angle = 0.0;
  double offset = 0.0;
};

/// Expects the same points, chains and ranges, and the same lines up to the rounding of their fit. With fast-math, as
/// `--config=release` builds, the CPU rounds differently than the device, so a point right on the error distance may
/// split a range on one of them alone: at most two ranges, and one in a hundred, may be found by one of them only.
void expect_reference(const LineChains& actual, const LineChains& expected, Deviation& deviation) {
  ASSERT_EQ(actual.points.size(), expected.points.size());
  ASSERT_EQ(actual.chains.size(), expected.chains.size());
  EXPECT_TRUE(actual.points == expected.points);
  EXPECT_TRUE(actual.chains == expected.chains);
#if defined(LSFM_FAST_MATH)
  std::size_t shared = 0;
  // Both lists are in the order of the chains' points.
  auto next = actual.segments.begin();
#else
  ASSERT_EQ(actual.segments.size(), expected.segments.size());
#endif
  for (std::size_t i = 0; i < expected.segments.size(); ++i) {
    const FittedRange& theirs = expected.segments[i];
#if defined(LSFM_FAST_MATH)
    while (next != actual.segments.end() && next->range.begin < theirs.range.begin) ++next;
    if (next == actual.segments.end() || !(next->range == theirs.range)) continue;
    const FittedRange& ours = *next;
    ++shared;
#else
    const FittedRange& ours = actual.segments[i];
    ASSERT_TRUE(ours.range == theirs.range) << i;
#endif
    deviation.offset = std::max(deviation.offset, static_cast<double>(std::abs(ours.cx - theirs.cx)));
    deviation.offset = std::max(deviation.offset, static_cast<double>(std::abs(ours.cy - theirs.cy)));
    ASSERT_LE(deviation.offset, 1e-3) << i;
    const double cross =
        static_cast<double>(ours.nx) * theirs.ny - static_cast<double>(ours.ny) * static_cast<double>(theirs.nx);
    const double dot =
        static_cast<double>(ours.nx) * theirs.nx + static_cast<double>(ours.ny) * static_cast<double>(theirs.ny);
    deviation.angle = std::max(deviation.angle, std::abs(std::atan2(cross, dot)));
    ASSERT_LE(deviation.angle, 1e-4) << i;
  }
#if defined(LSFM_FAST_MATH)
  const std::size_t alone = actual.segments.size() + expected.segments.size() - 2 * shared;
  EXPECT_LE(alone, 2 + expected.segments.size() / 100) << "of " << expected.segments.size() << " ranges";
#endif
}

TEST(LineChainsOnDevice, AMissingDeviceThrows) {
  EXPECT_THROW(DeviceLineChains(-1), std::out_of_range);
  EXPECT_THROW(DeviceLineChains(1000), std::out_of_range);
}

TEST(LineChainsOnDevice, DeviceMatchesReference) {
  const auto device = make_device();
  if (!device) return;
  std::vector<cv::Mat> inputs = images();
  inputs.push_back(half_plane(0.7, false, cv::LINE_8));
  inputs.push_back(half_plane(-1.0, true, cv::LINE_AA));
  // A large image, and small ones down to a single pixel that is not in the frame.
  cv::Mat large;
  cv::resize(noise_image(4, 1.5), large, cv::Size(1920, 1080));
  inputs.push_back(large);
  for (const cv::Size size : {cv::Size(3, 90), cv::Size(90, 3), cv::Size(33, 65), cv::Size(3, 3)}) {
    inputs.push_back(noise_image(6, 1.0)(cv::Rect(cv::Point(0, 0), size)).clone());
  }

  std::vector<ChainSettings> settings(9);
  settings[1].kernel_size = 5;
  settings[2].min_pixels = 2;
  settings[2].error_distance = 0.5F;
  settings[3].low = 0.F;
  settings[3].high = 0.F;
  settings[3].min_pixels = 5;
  settings[3].error_distance = 1.F;
  settings[4].low = 0.02F;
  settings[4].high = 0.2F;
  settings[5].max_gap = 3;
  settings[6].corner_rule = true;
  settings[7].min_pixels = 2;
  settings[7].max_gap = 40;
  settings[7].corner_rule = true;
  settings[8].kernel_size = 7;
  settings[8].min_pixels = 4;
  settings[8].max_gap = 3;

  Deviation deviation;
  std::size_t segments = 0;
  for (std::size_t s = 0; s < settings.size(); ++s) {
    for (std::size_t i = 0; i < inputs.size(); ++i) {
      SCOPED_TRACE("settings " + std::to_string(s) + " image " + std::to_string(i));
      const LineChains expected = lsfm::detail::detect_line_chains(inputs[i], settings[s]);
      expect_reference(device->detect(inputs[i], settings[s]), expected, deviation);
      segments += expected.segments.size();
    }
  }
  std::cout << segments << " segments; largest deviation " << deviation.angle << " rad, " << deviation.offset
            << " px\n";
  EXPECT_GT(segments, 10000U);
}

TEST(LineChainsOnDevice, AFrameUploadedBesideAnotherDetectionGivesTheSame) {
  const auto device = make_device();
  if (!device) return;
  std::vector<cv::Mat> inputs = images();
  cv::Mat large;
  cv::resize(noise_image(4, 1.5), large, cv::Size(1920, 1080));
  inputs.push_back(large);
  inputs.push_back(inputs.front());
  std::vector<std::unique_ptr<DeviceFrame>> frames;
  frames.push_back(std::make_unique<DeviceFrame>(0));
  frames.push_back(std::make_unique<DeviceFrame>(0));
  const auto frame_of = [&](std::size_t i) -> DeviceFrame& { return *frames[i % 2]; };
  frame_of(0).start_upload(inputs[0]);
  Deviation deviation;
  for (std::size_t i = 0; i != inputs.size(); ++i) {
    SCOPED_TRACE(i);
    if (i + 1 != inputs.size()) frame_of(i + 1).start_upload(inputs[i + 1]);
    const LineChains found = device->detect(frame_of(i), ChainSettings{});
    expect_reference(found, lsfm::detail::detect_line_chains(inputs[i], ChainSettings{}), deviation);
    EXPECT_EQ(cv::norm(frame_of(i).host(), inputs[i], cv::NORM_INF), 0.0);
  }

  // Two large images in turn, each read right after its own upload was started, in buffers that stay.
  const cv::Mat other = 255 - large;
  frame_of(0).start_upload(large);
  const void* const buffer = frame_of(0).host().data;
  const std::vector<LineChains> expected{lsfm::detail::detect_line_chains(large, ChainSettings{}),
                                         lsfm::detail::detect_line_chains(other, ChainSettings{})};
  for (int i = 0; i != 20; ++i) {
    SCOPED_TRACE(i);
    frame_of(0).start_upload(i % 2 == 0 ? large : other);
    EXPECT_EQ(frame_of(0).host().data, buffer);
    expect_reference(device->detect(frame_of(0), ChainSettings{}), expected[i % 2 == 0 ? 0 : 1], deviation);
  }
}

TEST(LineChainsOnDevice, AFrameWithoutAnImageThrows) {
  EXPECT_THROW(DeviceFrame(-1), std::out_of_range);
  EXPECT_THROW(DeviceFrame(1000), std::out_of_range);
  const auto device = make_device();
  if (!device) return;
  DeviceFrame frame(0);
  EXPECT_THROW(static_cast<void>(device->detect(frame, ChainSettings{})), cv::Exception);
  EXPECT_THROW(frame.start_upload(cv::Mat()), cv::Exception);
  EXPECT_THROW(frame.start_upload(cv::Mat(8, 8, CV_16SC1, cv::Scalar(0))), cv::Exception);
}

TEST(LineChainsOnDevice, AClosedContourIsCutAtTheSamePixel) {
  const auto device = make_device();
  if (!device) return;
  Deviation deviation;
  for (const int radius : {1, 2, 3, 10, 40, 300}) {
    SCOPED_TRACE(radius);
    cv::Mat img(700, 700, CV_8UC1, cv::Scalar(20));
    cv::circle(img, cv::Point(350, 350), radius, cv::Scalar(220), cv::FILLED);
    ChainSettings settings;
    settings.min_pixels = 2;
    const LineChains expected = lsfm::detail::detect_line_chains(img, settings);
    EXPECT_FALSE(expected.chains.empty());
    expect_reference(device->detect(img, settings), expected, deviation);
  }
}

TEST(LineChainsOnDevice, AnImageWithoutEdgesGivesNothing) {
  const auto device = make_device();
  if (!device) return;
  for (const cv::Size size : {cv::Size(1, 1), cv::Size(2, 40), cv::Size(40, 2), cv::Size(50, 40)}) {
    SCOPED_TRACE(size);
    const LineChains out = device->detect(cv::Mat(size, CV_8UC1, cv::Scalar(90)), ChainSettings{});
    EXPECT_TRUE(out.points.empty());
    EXPECT_TRUE(out.chains.empty());
    EXPECT_TRUE(out.segments.empty());
  }
  // Edges, but no chain that is long enough.
  ChainSettings settings;
  settings.min_pixels = 5000;
  EXPECT_TRUE(device->detect(shapes_image(), settings).points.empty());
}

TEST(LineChainsOnDevice, WhatTheReferenceRefusesThrows) {
  const auto device = make_device();
  if (!device) return;
  const cv::Mat img = shapes_image();
  const auto detect = [&](const cv::Mat& image, const ChainSettings& settings) {
    static_cast<void>(device->detect(image, settings));
  };
  EXPECT_THROW(detect(cv::Mat(), ChainSettings{}), cv::Exception);
  EXPECT_THROW(detect(cv::Mat(8, 8, CV_16SC1, cv::Scalar(0)), ChainSettings{}), cv::Exception);
  // The CPU filters read around a region, and the device has only the region.
  EXPECT_THROW(detect(img(cv::Rect(10, 10, 50, 50)), ChainSettings{}), cv::Exception);
  ChainSettings settings;
  settings.kernel_size = 9;
  EXPECT_THROW(detect(img, settings), cv::Exception);
  settings = ChainSettings{};
  settings.min_pixels = 1;
  EXPECT_THROW(detect(img, settings), cv::Exception);
  settings = ChainSettings{};
  settings.error_distance = -1.F;
  EXPECT_THROW(detect(img, settings), cv::Exception);
  settings = ChainSettings{};
  settings.max_gap = -1;
  EXPECT_THROW(detect(img, settings), cv::Exception);
}

/// @brief The descriptors `SwitchedLbd` gives on the CPU for the segments.
cv::Mat described_on_cpu(const cv::Mat& image, const LineChains& chains, const LbdSpec& spec, int taps) {
  cv::Mat dx;
  cv::Mat dy;
  lsfm::SobelDerivative<uchar, short>(taps).process(image, dx, dy);
  BackendPolicy policy;
  policy.mode = BackendMode::kCpu;
  SwitchedLbd lbd(spec, policy, BackendContext());
  return lbd.describe(dx, dy, lsfm::detail::to_line_segments<float>(chains));
}

/// @brief The number of values that differ. With fast-math, as `--config=release` builds, the CPU rounds differently
/// than the device, and a sample right between two pixels can be read from either; the segments end on whole pixels, so
/// this happens often. Then only a difference above 0.15 counts, and at most one value in twenty may differ by more
/// than the last digits.
int different_values(const cv::Mat& a, const cv::Mat& b) {
  int different = 0;
  [[maybe_unused]] int off = 0;
  for (int row = 0; row != a.rows; ++row) {
    for (int col = 0; col != a.cols; ++col) {
      const float x = a.at<float>(row, col);
      const float y = b.at<float>(row, col);
#if defined(LSFM_FAST_MATH)
      if (!(std::abs(x - y) <= 0.15F)) ++different;
      if (std::abs(x - y) > 1e-5F) ++off;
#else
      if (!(x == y)) ++different;
#endif
    }
  }
#if defined(LSFM_FAST_MATH)
  EXPECT_LE(off, static_cast<int>(a.total() / 20)) << "of " << a.total() << " values";
#endif
  return different;
}

TEST(LineChainsOnDevice, DescribesTheSegmentsOfTheLastImage) {
  const auto device = make_device();
  if (!device) return;
  const LbdBands<float> bands(9, 7);
  EXPECT_EQ(device->describe(bands).size(), cv::Size(72, 0));

  std::vector<cv::Mat> inputs = images();
  // Closed contours of a few pixels, some of which spread equally in every direction and get a horizontal line.
  cv::Mat dots(300, 300, CV_8UC1, cv::Scalar(20));
  for (int i = 0; i != 36; ++i) {
    cv::circle(dots, cv::Point(25 + i % 6 * 50, 25 + i / 6 * 50), i % 4, cv::Scalar(220), cv::FILLED);
  }
  inputs.push_back(dots);
  std::size_t rows = 0;
  for (std::size_t i = 0; i != inputs.size(); ++i) {
    for (const int taps : {3, 5, 7}) {
      SCOPED_TRACE(std::to_string(i) + " with " + std::to_string(taps) + " taps");
      ChainSettings settings;
      settings.kernel_size = taps;
      settings.min_pixels = 2;
      const LineChains found = device->detect(inputs[i], settings);
      for (const LbdSpec& spec : {LbdSpec{9, 7}, LbdSpec{2, 5}}) {
        const cv::Mat expected = described_on_cpu(inputs[i], found, spec, taps);
        const cv::Mat descriptors = device->describe(LbdBands<float>(spec.bands, spec.band_width));
        ASSERT_EQ(descriptors.type(), CV_32FC1);
        ASSERT_EQ(descriptors.size(), expected.size());
        EXPECT_EQ(different_values(descriptors, expected), 0);
        EXPECT_EQ(static_cast<std::size_t>(expected.rows), found.segments.size());
        rows += static_cast<std::size_t>(expected.rows);
      }
    }
  }
  std::cout << rows << " descriptors\n";
  EXPECT_GT(rows, 10000U);

  // The one segment of this image is a contour that spreads equally in every direction.
  cv::Mat dot(40, 40, CV_8UC1, cv::Scalar(20));
  cv::circle(dot, cv::Point(20, 20), 3, cv::Scalar(220), cv::FILLED);
  ChainSettings unsplit;
  unsplit.error_distance = 20.F;
  EXPECT_EQ(device->detect(dot, unsplit).segments.size(), 1U);
  EXPECT_EQ(device->describe(bands).size(), cv::Size(72, 1));

  // What an image without a segment, or one that is refused, leaves behind has no descriptor.
  static_cast<void>(device->detect(cv::Mat(50, 40, CV_8UC1, cv::Scalar(90)), ChainSettings{}));
  EXPECT_EQ(device->describe(bands).size(), cv::Size(72, 0));
}

TEST(LineChainsOnDevice, TheTimesAreMeasuredOnRequest) {
  const auto device = make_device();
  if (!device) return;
  ChainTimes times;
  Deviation deviation;
  const cv::Mat img = shapes_image();
  expect_reference(device->detect(img, ChainSettings{}, &times), lsfm::detail::detect_line_chains(img, ChainSettings{}),
                   deviation);
  for (const double stage : {times.edges, times.link, times.split, times.fit, times.download}) EXPECT_GT(stage, 0.0);
}

}  // namespace
