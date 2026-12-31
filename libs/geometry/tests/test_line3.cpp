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

namespace {

// The Cayley form of a line and the line made from it are the same line.
template <class FT>
void expectCayleyKeepsLine(const lsfm::Vec3<FT>& point, const lsfm::Vec3<FT>& direction, FT tolerance) {
  SCOPED_TRACE(testing::Message() << "through " << point.transpose() << " along " << direction.transpose());
  const lsfm::Line3<FT> line(point, direction);
  const lsfm::Vec4<FT> c = line.cayley();
  ASSERT_TRUE(c.allFinite());
  const auto back = lsfm::Line3<FT>::lineFromCayley(c);
  // Only a line along -x comes back reversed.
  const FT sign = line.direction()[0] < FT(-1) + tolerance && back.direction()[0] > 0 ? FT(-1) : FT(1);
  EXPECT_LT((back.direction() * sign - line.direction()).norm(), tolerance);
  EXPECT_LT((back.momentum() * sign - line.momentum()).norm(), tolerance * (1 + line.momentum().norm()));
}

template <class FT>
void expectCayleyKeepsLines(FT tolerance) {
  // Every direction on this grid has a line through the origin, and lines beside
  // it whose momentum points along each axis.
  for (int x = -2; x <= 2; ++x) {
    for (int y = -2; y <= 2; ++y) {
      for (int z = -2; z <= 2; ++z) {
        if (x == 0 && y == 0 && z == 0) continue;
        const lsfm::Vec3<FT> direction(static_cast<FT>(x), static_cast<FT>(y), static_cast<FT>(z));
        expectCayleyKeepsLine<FT>({0, 0, 0}, direction, tolerance);
        for (int axis = 0; axis < 3; ++axis) {
          for (const FT offset : {FT(-3), FT(0.5)}) {
            lsfm::Vec3<FT> point(0, 0, 0);
            point[axis] = offset;
            expectCayleyKeepsLine<FT>(point, direction, tolerance);
          }
        }
      }
    }
  }
}

}  // namespace

TEST(Line3Test, CayleyKeepsEveryLine) {
  expectCayleyKeepsLines<double>(1e-10);
  expectCayleyKeepsLines<float>(1e-4F);
}

TEST(Line3Test, CayleyOfALineThroughTheOriginKeepsItsDirection) {
  const lsfm::Line3d line(lsfm::Vec3d(0, 0, 0), lsfm::Vec3d(0.6, 0.8, 0));
  const auto back = lsfm::Line3d::lineFromCayley(line.cayley());
  EXPECT_NEAR(back.direction().x(), 0.6, 1e-12);
  EXPECT_NEAR(back.direction().y(), 0.8, 1e-12);
  EXPECT_NEAR(back.direction().z(), 0.0, 1e-12);
}

// The end points given to these constructors are projected onto the line, in either order.
TEST(LineSegment3Test, FromALineAndPointsBesideIt) {
  const Line3f line(Vec3f(1.f, 0.f, 0.f), Vec3f(1.f, 0.f, 0.f));
  const Seg3f forward(line, Vec3f(3.f, 5.f, 0.f), Vec3f(7.f, -5.f, 0.f));
  const Seg3f backward(line, Vec3f(7.f, -5.f, 0.f), Vec3f(3.f, 5.f, 0.f));
  const Seg3f from_direction(Vec3f(1.f, 0.f, 0.f), Vec3f(2.f, 0.f, 0.f), Vec3f(3.f, 5.f, 0.f), Vec3f(7.f, -5.f, 0.f));

  EXPECT_NEAR(forward.length(), 4.f, 1e-5f);
  EXPECT_NEAR(forward.startPoint().x(), 3.f, 1e-5f);
  EXPECT_NEAR(forward.endPoint().x(), 7.f, 1e-5f);
  EXPECT_NEAR(backward.startPoint().x(), 7.f, 1e-5f);
  EXPECT_NEAR(backward.endPoint().x(), 3.f, 1e-5f);
  EXPECT_NEAR(from_direction.startPoint().x(), 3.f, 1e-5f);
  EXPECT_NEAR(from_direction.endPoint().x(), 7.f, 1e-5f);
}
