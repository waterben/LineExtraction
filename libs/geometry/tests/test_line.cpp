//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line.cpp
/// @brief Unit tests for 2D line geometry.

#include <geometry/line.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
namespace {
constexpr float kPi = 3.14159265358979323846f;
}

using LineF = lsfm::Line<float>;
using SegF = lsfm::LineSegment<float>;
using P2f = lsfm::Vec2<float>;

static inline P2f P(float x, float y) { return P2f(x, y); }

TEST(LineTest, ConstructFromPointsAndBasics) {
  // Horizontal segment from (0,0) to (10,0) -> normal points up (0,1), distance 0
  LineF l(P(0, 0), P(10, 0));
  ASSERT_TRUE(l.valid());
  EXPECT_NEAR(l.normalX(), 0.f, 1e-6f);
  EXPECT_NEAR(l.normalY(), 1.f, 1e-6f);
  EXPECT_NEAR(l.originDist(), 0.f, 1e-6f);

  // Angle of line (direction along +x) should be 0 rad; gradient angle pi/2 (downwards normal gives -pi/2)
  EXPECT_NEAR(l.angle(), 0.f, 1e-6f);
  EXPECT_NEAR(l.normalAngle(), kPi / 2.f, 1e-5f);
}

TEST(LineTest, DistanceAndProjection) {
  // Vertical line x = 2 -> normal (1,0), d = 2
  LineF l(1.f, 0.f, 2.f);
  // Point (5,3): distance is x - 2
  EXPECT_NEAR(l.distance(5.f, 3.f), 3.f, 1e-6f);
  // Line projection (along direction) of (5,3) should be ny*x - nx*y = 0*5 - 1*3 = -3
  EXPECT_NEAR(l.project(5.f, 3.f), -3.f, 1e-6f);
}

TEST(LineTest, Intersection) {
  // x=2 and y=3 lines intersect at (2,3)
  LineF lx(1.f, 0.f, 2.f);
  LineF ly(0.f, 1.f, 3.f);
  float x, y;
  ASSERT_TRUE(lx.intersection(ly, x, y));
  EXPECT_NEAR(x, 2.f, 1e-6f);
  EXPECT_NEAR(y, 3.f, 1e-6f);
}

TEST(LineTest, TranslateRotateScale) {
  // Start with y=0
  LineF l(P(0, 0), P(10, 0));
  // Translate up to y=2
  l.translateTo(0.f, 2.f);
  EXPECT_NEAR(l.originDist(), 2.f * l.normalY() + 0.f * l.normalX(), 1e-6f);

  // Rotate by 90 degrees around origin point
  auto beforeNormal = l.normal();
  l.rotate(kPi / 2.f);
  // Normal should rotate by +90 degrees
  EXPECT_NEAR(l.normalX(), -beforeNormal.y(), 1e-5f);
  EXPECT_NEAR(l.normalY(), beforeNormal.x(), 1e-5f);

  // Scaling at origin scales the distance
  float d0 = l.originDist();
  l.scale(2.f);
  EXPECT_NEAR(l.originDist(), 2.f * d0, 1e-5f);
}

TEST(LineSegmentTest, BasicsAndLength) {
  SegF s(P(1.f, 0.f), P(6.f, 0.f));
  EXPECT_NEAR(s.length(), 5.f, 1e-6f);
  auto sp = s.startPoint();
  auto ep = s.endPoint();
  EXPECT_NEAR(sp[0], 1.f, 1e-6f);
  EXPECT_NEAR(ep[0], 6.f, 1e-6f);
}

TEST(LineSegmentTest, InRangeAndTrim) {
  // Line y=2 from x=-10..10, then trim to box [0,0]-[5,5]
  LineF l(0.f, 1.f, 2.f);  // y = 2
  SegF s(P(-10.f, 2.f), P(10.f, 2.f));
  // In-range checks
  EXPECT_TRUE(s.inRange(0.f, 2.f));
  EXPECT_FALSE(s.inRange(-100.f, 2.f));

  auto trimmed = lsfm::trim2Box(l, 5.f, 5.f, 0.f, 0.f);
  // Should lie from (0,2) to (5,2)
  auto sp = trimmed.startPoint();
  auto ep = trimmed.endPoint();
  EXPECT_NEAR(sp[0], 0.f, 1e-6f);
  EXPECT_NEAR(sp[1], 2.f, 1e-6f);
  EXPECT_NEAR(ep[0], 5.f, 1e-6f);
  EXPECT_NEAR(ep[1], 2.f, 1e-6f);
}

TEST(LineSegmentTest, TrimRejectsASegmentBesideTheBox) {
  // the infinite line y = x crosses the box, the segment ends before it or starts behind it
  for (const auto& ends : {lsfm::Vec4<float>(-4, -4, -1, -1), lsfm::Vec4<float>(-1, -1, -4, -4),
                           lsfm::Vec4<float>(6, 6, 9, 9), lsfm::Vec4<float>(9, 9, 6, 6)}) {
    SegF s(ends);
    EXPECT_FALSE(s.trim2Box(5.f, 5.f)) << ends;
    EXPECT_NEAR((s.endPoints() - ends).norm(), 0, 1e-5) << "changed " << ends;
  }
  // the infinite line passes the box
  EXPECT_FALSE(SegF(lsfm::Vec4<float>(4, -4, 14, 6)).trim2Box(5.f, 5.f));
}

TEST(LineSegmentTest, TrimKeepsThePartInTheBox) {
  // both ends outside, in both directions and with swapped ends
  for (const bool swapped : {false, true}) {
    SegF s(lsfm::Vec4<float>(-4, -3, 8, 9));  // y = x + 1
    if (swapped) s.endPointSwap();
    ASSERT_TRUE(s.trim2Box(5.f, 5.f));
    const lsfm::Vec4<float> expected = swapped ? lsfm::Vec4<float>(4, 5, 0, 1) : lsfm::Vec4<float>(0, 1, 4, 5);
    EXPECT_NEAR((s.endPoints() - expected).norm(), 0, 1e-5) << s.endPoints();
  }
  // one end inside, which stays where it is, in a box away from the origin
  SegF s(lsfm::Vec4<float>(12, 14, 20, 10));
  const float start = s.start();
  ASSERT_TRUE(s.trim2Box(16.f, 15.f, 10.f, 11.f));
  EXPECT_EQ(s.start(), start);
  EXPECT_NEAR(s.endPoint()[0], 16.f, 1e-5f);
  EXPECT_NEAR(s.endPoint()[1], 12.f, 1e-5f);
}

TEST(LineSegmentTest, ClipRangeKeepsThePartInside) {
  double from = 0, to = 10;
  // x = 2 + t / 2 is inside [3, 5] for t from 2 to 6, x = 7 - t / 2 for t from 4 to 8
  ASSERT_TRUE(lsfm::detail::clipRange(2.0, 0.5, 3.0, 5.0, from, to));
  EXPECT_DOUBLE_EQ(from, 2);
  EXPECT_DOUBLE_EQ(to, 6);
  from = 0;
  to = 10;
  ASSERT_TRUE(lsfm::detail::clipRange(7.0, -0.5, 3.0, 5.0, from, to));
  EXPECT_DOUBLE_EQ(from, 4);
  EXPECT_DOUBLE_EQ(to, 8);

  // the range ends before the box, although the line itself enters it
  from = 0;
  to = 1;
  EXPECT_FALSE(lsfm::detail::clipRange(2.0, 0.5, 3.0, 5.0, from, to));
  // on the border of the box and beside it, along the other axis
  EXPECT_TRUE(lsfm::detail::clipRange(3.0, 0.0, 3.0, 5.0, from, to));
  EXPECT_FALSE(lsfm::detail::clipRange(2.9, 0.0, 3.0, 5.0, from, to));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(lsfm::detail::clipRange(nan, 0.0, 3.0, 5.0, from, to));
  EXPECT_FALSE(lsfm::detail::clipRange(nan, 0.5, 3.0, 5.0, from, to));
}

TEST(LineSegmentTest, OverlapCheck) {
  SegF a(P(0.f, 0.f), P(10.f, 0.f));
  SegF b(P(5.f, 0.f), P(15.f, 0.f));
  EXPECT_TRUE(a.checkOverlap(b));

  SegF c(P(11.f, 0.f), P(20.f, 0.f));
  EXPECT_FALSE(a.checkOverlap(c));
}

TEST(LineTest, WorldToLineTakesAPoint) {
  const lsfm::Line<float> line(0.6f, 0.8f, 4.0f, 6.0f);
  const lsfm::Vec2<float> point(3.0f, -2.0f);

  const auto from_point = line.world2line(point);
  const auto from_coordinates = line.world2line(point.x(), point.y());

  EXPECT_FLOAT_EQ(from_point.x(), from_coordinates.x());
  EXPECT_FLOAT_EQ(from_point.y(), from_coordinates.y());
  const auto back = line.line2world(from_point);
  EXPECT_NEAR(back.x(), point.x(), 1e-5f);
  EXPECT_NEAR(back.y(), point.y(), 1e-5f);
}

TEST(LineTest, IntersectionTestSaysWhetherLinesMeet) {
  const lsfm::Line<float> horizontal(0.0f, 1.0f, 2.0f);
  const lsfm::Line<float> parallel(0.0f, 1.0f, 5.0f);
  const lsfm::Line<float> vertical(1.0f, 0.0f, 3.0f);

  EXPECT_TRUE(horizontal.intersection(vertical));
  EXPECT_FALSE(horizontal.intersection(parallel));
}
