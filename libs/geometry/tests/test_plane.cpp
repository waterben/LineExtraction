//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_plane.cpp
/// @brief Unit tests for plane geometry.

#include <geometry/plane.hpp>

#include <gtest/gtest.h>

using lsfm::Vec3f;
using Planef = lsfm::Plane<float>;
using Line3f = lsfm::Line3<float>;

TEST(PlaneTest, FromThreePointsAndDistance) {
  // XY plane z=0
  Planef p(Vec3f(0, 0, 0), Vec3f(1, 0, 0), Vec3f(0, 1, 0));
  ASSERT_TRUE(p.valid());
  // Normal points along +Z
  EXPECT_NEAR(p.normal().x(), 0.f, 1e-6f);
  EXPECT_NEAR(p.normal().y(), 0.f, 1e-6f);
  EXPECT_NEAR(p.normal().z(), 1.f, 1e-6f);
  // Distance of point (0,0,2) is 2
  EXPECT_NEAR(p.distance(Vec3f(0, 0, 2)), 2.f, 1e-6f);
  // Nearest projection returns z=0
  auto proj = p.nearestPointOnPlane(Vec3f(5, -3, 7));
  EXPECT_NEAR(proj.z(), 0.f, 1e-6f);
}

TEST(PlaneTest, LineIntersection) {
  Planef p(Vec3f(0, 0, 0), Vec3f(0, 0, 1));  // z=0
  Line3f l(Vec3f(0, 0, -1), Vec3f(0, 0, 1));
  Vec3f ip;
  ASSERT_TRUE(p.intersection(l, ip));
  EXPECT_NEAR(ip.x(), 0.f, 1e-6f);
  EXPECT_NEAR(ip.y(), 0.f, 1e-6f);
  EXPECT_NEAR(ip.z(), 0.f, 1e-6f);
}

TEST(PlaneTest, PlaneIntersection) {
  // z=0 and y=0 intersect in x-axis direction
  Planef p1(Vec3f(0, 0, 0), Vec3f(0, 0, 1));
  Planef p2(Vec3f(0, 0, 0), Vec3f(0, 1, 0));
  Line3f line;
  ASSERT_TRUE(p1.intersection(p2, line));
  // Direction should align with x-axis (or negative)
  EXPECT_NEAR(std::fabs(line.direction().x()), 1.f, 1e-6f);
  EXPECT_NEAR(line.direction().y(), 0.f, 1e-6f);
  EXPECT_NEAR(line.direction().z(), 0.f, 1e-6f);
}

TEST(PlaneTest, OriginAndTranslate) {
  // Plane z = 2 with normal +Z.
  Planef p(2.f, Vec3f(0, 0, 1));
  const Vec3f o = p.origin();
  EXPECT_NEAR(o.x(), 0.f, 1e-6f);
  EXPECT_NEAR(o.y(), 0.f, 1e-6f);
  EXPECT_NEAR(o.z(), 2.f, 1e-6f);

  // Translating along the normal moves the plane; sideways does not.
  p.translate(Vec3f(3, -1, 5));
  EXPECT_NEAR(p.dist2origin(), 7.f, 1e-6f);
  EXPECT_NEAR(p.origin().z(), 7.f, 1e-6f);
}

TEST(PlaneTest, RotateAroundOriginAndPivot) {
  const float quarter = static_cast<float>(CV_PI / 2);
  // Plane z = 2 turned about the x axis: z = 2 becomes y = -2.
  Planef p(2.f, Vec3f(0, 0, 1));
  p.rotate(Vec3f(quarter, 0, 0));
  EXPECT_NEAR(p.normal().y(), -1.f, 1e-6f);
  EXPECT_NEAR(p.distance(Vec3f(4, -2, 9)), 0.f, 1e-5f);

  // About an axis through a point of the plane, which stays on it.
  Planef q(2.f, Vec3f(0, 0, 1));
  q.rotate(Vec3f(quarter, 0, 0), Vec3f(0, 5, 2));
  EXPECT_NEAR(q.normal().y(), -1.f, 1e-6f);
  EXPECT_NEAR(q.distance(Vec3f(4, 5, 9)), 0.f, 1e-5f);
}

TEST(PlaneTest, IntersectsALineFromBothSides) {
  const Planef p(Vec3f(0, 0, 2), Vec3f(0, 0, 1));  // z=2
  for (const float dir : {1.f, -1.f}) {
    const Line3f l(Vec3f(3, 4, 7), Vec3f(0, 0, dir));
    EXPECT_TRUE(p.intersection(l)) << dir;
    Vec3f ip(0, 0, 0);
    ASSERT_TRUE(p.intersection(l, ip)) << dir;
    EXPECT_NEAR(ip.x(), 3.f, 1e-6f);
    EXPECT_NEAR(ip.y(), 4.f, 1e-6f);
    EXPECT_NEAR(ip.z(), 2.f, 1e-6f);
  }

  const Line3f parallel(Vec3f(0, 0, 0), Vec3f(1, 0, 0));
  Vec3f ip;
  EXPECT_FALSE(p.intersection(parallel));
  EXPECT_FALSE(p.intersection(parallel, ip));
}

TEST(PlaneTest, KnowsParallelPlanes) {
  const Planef p(0.f, Vec3f(0, 0, 1));
  EXPECT_TRUE(p.intersection(Planef(1.f, Vec3f(0, 1, 0))));
  EXPECT_FALSE(p.intersection(Planef(1.f, Vec3f(0, 0, 1))));
  EXPECT_FALSE(p.intersection(Planef(1.f, Vec3f(0, 0, -1))));
}

TEST(PlaneTest, AngleToALine) {
  const Planef p(Vec3f(0, 0, 1), Vec3f(0, 0, 1));
  const float quarter = 1.5707963f;
  EXPECT_NEAR(p.angle(Line3f(Vec3f(0, 0, 0), Vec3f(1, 2, 0))), 0.f, 1e-6f);
  EXPECT_NEAR(p.angle(Line3f(Vec3f(0, 0, 0), Vec3f(0, 0, 1))), quarter, 1e-3f);
  // A line has no side: its angle does not depend on where it points.
  EXPECT_NEAR(p.angle(Line3f(Vec3f(3, 0, 0), Vec3f(1, 0, 1))), quarter / 2, 1e-6f);
  EXPECT_NEAR(p.angle(Line3f(Vec3f(3, 0, 0), Vec3f(-1, 0, -1))), quarter / 2, 1e-6f);
}

TEST(PlaneTest, AngleToItselfIsZeroDespiteRounding) {
  for (int i = 1; i < 50; ++i) {
    const Planef p(Vec3f(0, 0, 0), Vec3f(1.f, 0.1f * static_cast<float>(i), 0.7f));
    EXPECT_NEAR(p.angle(p), 0.f, 1e-3f) << i;
  }
}
