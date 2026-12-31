//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_edge_second_neighbor.cpp
/// @brief Tests that the edge walkers keep the second strong neighbor as a new start.
/// Where an edge turns to one side, a pixel on the other side that is stronger than the one straight
/// ahead starts an edge of its own.

#include <edge/edge_drawing.hpp>
#include <edge/edge_linking.hpp>
#include <edge/edge_pattern.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <algorithm>

using namespace lsfm;

namespace {

constexpr int ROWS = 24;
constexpr int COLS = 24;

/// @brief Get the pixel index of a position.
/// @param row Row
/// @param col Column
/// @return Index into the image
index_type at(int row, int col) {
  return static_cast<index_type>(row) * static_cast<index_type>(COLS) + static_cast<index_type>(col);
}

/// @brief Check whether a detector walked over a pixel.
/// @param points The points of the detector
/// @param idx The pixel
/// @return True if the pixel is among the points
bool visited(const IndexVector& points, index_type idx) {
  return std::find(points.begin(), points.end(), idx) != points.end();
}

/// @brief A walk to the right from (10, 5) with three strong pixels ahead: 150 to the upper side, 100
/// straight ahead and 120 to the lower side.
struct Fork {
  cv::Mat dir{ROWS, COLS, CV_8SC1, cv::Scalar(-1)};    ///< Direction map
  cv::Mat mag = cv::Mat::zeros(ROWS, COLS, CV_32SC1);  ///< Magnitude map
  index_type seed = at(10, 5);                         ///< Where the walk starts

  Fork() {
    set(10, 5, 0, 100);
    for (int col = 6; col <= 16; ++col) mag.at<int>(9, col) = 150;
    mag.at<int>(10, 6) = 100;
    mag.at<int>(11, 6) = 120;
    for (int col = 7; col <= 16; ++col) dir.at<char>(9, col) = 0;
  }

  /// @brief Set a pixel.
  /// @param row Row
  /// @param col Column
  /// @param d Direction
  /// @param m Magnitude
  void set(int row, int col, char d, int m) {
    dir.at<char>(row, col) = d;
    mag.at<int>(row, col) = m;
  }
};

/// @brief The lower side holds a vertical edge, which the direction check of the linking walkers
/// leaves to a start of its own.
struct LinkFork : Fork {
  LinkFork() {
    // the linking walkers pick their way by direction first, so the walk starts one pixel earlier
    set(10, 4, 0, 100);
    seed = at(10, 4);
    for (int row = 11; row <= 20; ++row) set(row, 6, 6, 120);
  }
};

}  // namespace

/// @brief Edge drawing draws the edge of the weaker side as well.
TEST(SecondNeighborTest, DrawingKeepsTheOtherSide) {
  Fork f;
  for (int col = 6; col <= 16; ++col) f.set(9, col, 0, 150);
  for (int col = 6; col <= 16; ++col) f.set(11, col, 0, 120);

  EsdDrawing<int> draw(2);
  draw.detect(f.dir, f.mag, IndexVector{f.seed});

  EXPECT_TRUE(visited(draw.points(), at(9, 12)));
  EXPECT_TRUE(visited(draw.points(), at(11, 12)));
}

/// @brief Edge linking starts an edge at the pixel of the other side.
TEST(SecondNeighborTest, LinkingKeepsTheOtherSide) {
  LinkFork f;

  EsdLinking<int> link(2);
  link.detect(f.dir, f.mag, IndexVector{f.seed});

  EXPECT_TRUE(visited(link.points(), at(9, 12)));
  EXPECT_TRUE(visited(link.points(), at(16, 6)));
}

/// @brief The pattern detector starts an edge at the pixel of the other side.
TEST(SecondNeighborTest, PatternKeepsTheOtherSide) {
  LinkFork f;

  EsdPattern<int> pattern(2);
  pattern.detect(f.dir, f.mag, IndexVector{f.seed});

  EXPECT_TRUE(visited(pattern.points(), at(9, 12)));
  EXPECT_TRUE(visited(pattern.points(), at(16, 6)));
}

/// @brief A pixel on the other side that is no stronger than the one straight ahead starts nothing.
TEST(SecondNeighborTest, WeakOtherSideStartsNothing) {
  Fork f;
  f.mag.at<int>(11, 6) = 100;
  for (int col = 6; col <= 16; ++col) f.set(9, col, 0, 150);
  for (int col = 7; col <= 16; ++col) f.set(11, col, 0, 100);

  EsdDrawing<int> draw(2);
  draw.detect(f.dir, f.mag, IndexVector{f.seed});

  EXPECT_FALSE(visited(draw.points(), at(11, 12)));
}
