//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line3.cpp
/// @brief Unit tests for 3D line geometry.

#include <geometry/line3.hpp>

#include <gtest/gtest.h>

using lsfm::Vec3f;
using Line3f = lsfm::Line3<float>;
using Seg3f = lsfm::LineSegment3<float>;

TEST(Line3Test, ConstructAndBasics) {
  Line3f l(Vec3f(0, 0, 0), Vec3f(1, 0, 0));
  ASSERT_TRUE(l.valid());
  EXPECT_NEAR(l.direction().x(), 1.f, 1e-6f);
  EXPECT_NEAR(l.direction().y(), 0.f, 1e-6f);
  EXPECT_NEAR(l.direction().z(), 0.f, 1e-6f);
}

TEST(Line3Test, DistancePointAndNearestPoint) {
  Line3f l(Vec3f(0, 0, 0), Vec3f(1, 0, 0));
  Vec3f p(0, 2, 0);
  EXPECT_NEAR(l.distance(p), 2.f, 1e-6f);
  auto np = l.nearestPointOnLine(p);
  EXPECT_NEAR(np.x(), 0.f, 1e-6f);
  EXPECT_NEAR(np.y(), 0.f, 1e-6f);
}

TEST(Line3Test, SkewLinesDistance) {
  Line3f l1(Vec3f(0, 0, 0), Vec3f(1, 0, 0));
  Line3f l2(Vec3f(0, 0, 1), Vec3f(0, 1, 0));
  // They are skew; shortest distance should be 1 (z offset)
  EXPECT_NEAR(l1.distance(l2), 1.f, 1e-6f);
}

TEST(LineSegment3Test, LengthAndFlip) {
  Seg3f s(Vec3f(0, 0, 0), Vec3f(1, 0, 0), 0.f, 5.f);
  EXPECT_NEAR(s.length(), 5.f, 1e-6f);
  auto sp = s.startPoint();
  auto ep = s.endPoint();
  EXPECT_NEAR(sp.x(), 0.f, 1e-6f);
  EXPECT_NEAR(ep.x(), 5.f, 1e-6f);
  s.flip();
  // After flip, direction reverses and endpoints swap accordingly
  EXPECT_NEAR(s.startPoint().x(), 5.f, 1e-6f);
  EXPECT_NEAR(s.endPoint().x(), 0.f, 1e-6f);
}

TEST(Line3Test, RotateRodriguesAroundPivotMatchesMatrixOverload) {
  const Vec3f rot(0.f, 0.f, 1.5707963f);  // 90 degrees about z
  const Vec3f pivot(1.f, 0.f, 0.f);
  Line3f a(Vec3f(2.f, 0.f, 0.f), Vec3f(0.f, 0.f, 1.f));
  Line3f b = a;
  a.rotate(rot, pivot);
  b.rotate(lsfm::rodrigues(rot), pivot);
  EXPECT_NEAR(a.origin().x(), b.origin().x(), 1e-5f);
  EXPECT_NEAR(a.origin().y(), b.origin().y(), 1e-5f);
  EXPECT_NEAR(a.origin().z(), b.origin().z(), 1e-5f);
  // (2,0,0) rotated by 90 degrees about z around (1,0,0) is (1,1,0).
  EXPECT_NEAR(a.origin().x(), 1.f, 1e-5f);
  EXPECT_NEAR(a.origin().y(), 1.f, 1e-5f);
}

TEST(Line3Test, RotateDirectionRodriguesKeepsOrigin) {
  Line3f l(Vec3f(1.f, 2.f, 3.f), Vec3f(1.f, 0.f, 0.f));
  l.rotateDirection(Vec3f(0.f, 0.f, 1.5707963f));
  EXPECT_NEAR(l.origin().x(), 1.f, 1e-6f);
  EXPECT_NEAR(l.origin().y(), 2.f, 1e-6f);
  EXPECT_NEAR(l.origin().z(), 3.f, 1e-6f);
  EXPECT_NEAR(l.direction().x(), 0.f, 1e-5f);
  EXPECT_NEAR(l.direction().y(), 1.f, 1e-5f);
}

TEST(Line3Test, CayleyOfALineThroughTheOriginPrintsNothing) {
  const Line3f l(Vec3f(0, 0, 0), Vec3f(0, 1, 0));
  testing::internal::CaptureStdout();
  const lsfm::Vec4<float> c = l.cayley();
  EXPECT_EQ(testing::internal::GetCapturedStdout(), "");

  const Line3f back = Line3f::lineFromCayley(c);
  EXPECT_NEAR(back.direction().x(), 0.f, 1e-5f);
  EXPECT_NEAR(back.direction().y(), 1.f, 1e-5f);
  EXPECT_NEAR(back.direction().z(), 0.f, 1e-5f);
  EXPECT_NEAR(back.distance(Vec3f(0, 0, 0)), 0.f, 1e-5f);
}
