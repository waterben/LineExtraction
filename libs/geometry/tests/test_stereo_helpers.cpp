//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_stereo_helpers.cpp
/// @brief Unit tests for stereo helper utilities.

#include <geometry/stereo.hpp>

#include <gtest/gtest.h>

#include <cmath>

using lsfm::Line;
using lsfm::Matx33f;
using lsfm::Vec2f;
using lsfm::Vec3f;
using LineF = lsfm::Line<float>;

TEST(StereoHelpersTest, PixelToCam3DPoint) {
  Vec2f focal(100.f, 100.f);
  Vec2f offset(50.f, 60.f);
  Vec2f p(55.f, 65.f);
  auto P = lsfm::pixel2Cam3dPoint(focal, offset, p);
  EXPECT_NEAR(P.x(), 5.f, 1e-6f);
  EXPECT_NEAR(P.y(), 5.f, 1e-6f);
  EXPECT_NEAR(P.z(), 100.f, 1e-6f);
}

TEST(StereoHelpersTest, LineToCam3DLine) {
  // 2D line y = 10 -> normal (0,1), d = 10
  LineF l(0.f, 1.f, 10.f);
  Vec2f focal(100.f, 100.f), offset(50.f, 50.f);
  auto L3 = lsfm::line2Cam3dLine(focal, offset, l);
  // Direction should be along x axis and z=0
  EXPECT_NEAR(L3.direction().x(), 1.f, 1e-6f);
  EXPECT_NEAR(L3.direction().y(), 0.f, 1e-6f);
  EXPECT_NEAR(L3.direction().z(), 0.f, 1e-6f);
}

TEST(StereoHelpersTest, LineFromPixelRay) {
  Vec2f focal(120.f, 120.f), offset(40.f, 30.f);
  Matx33f I = Matx33f::Identity();
  Vec3f t(1.f, 2.f, 3.f);
  Vec2f p(45.f, 31.f);
  auto ray = lsfm::lineFromPixel(focal, offset, I, t, p);
  // Origin at camera translation; direction equals rotated pixel2Cam3dPoint
  EXPECT_NEAR(ray.origin().x(), t.x(), 1e-6f);
  auto d = lsfm::pixel2Cam3dPoint(focal, offset, p);
  EXPECT_NEAR(ray.direction().x(), d.x() / d.norm(), 1e-6f);
}

TEST(StereoHelpersTest, PixelToCam3DPointAnisotropicFocal) {
  // Camera-frame point X = (2, 3, 10) seen by a camera with fx != fy.
  const Vec2f focal(100.f, 200.f);
  const Vec2f offset(50.f, 60.f);
  const Vec3f X(2.f, 3.f, 10.f);
  const Vec2f p(offset.x() + focal.x() * X.x() / X.z(), offset.y() + focal.y() * X.y() / X.z());
  auto P = lsfm::pixel2Cam3dPoint(focal, offset, p);
  // The back-projected point must lie on the ray through X: P = (fx / Z) * X.
  const float s = focal.x() / X.z();
  EXPECT_NEAR(P.x(), s * X.x(), 1e-4f);
  EXPECT_NEAR(P.y(), s * X.y(), 1e-4f);
  EXPECT_NEAR(P.z(), s * X.z(), 1e-4f);
}

TEST(StereoHelpersTest, LineFromPixelAnisotropicFocalHitsPoint) {
  const Vec2f focal(120.f, 90.f), offset(40.f, 30.f);
  const Matx33f I = Matx33f::Identity();
  const Vec3f t(0.f, 0.f, 0.f);
  const Vec3f X(-1.f, 2.f, 8.f);
  const Vec2f p(offset.x() + focal.x() * X.x() / X.z(), offset.y() + focal.y() * X.y() / X.z());
  auto ray = lsfm::lineFromPixel(focal, offset, I, t, p);
  EXPECT_NEAR(ray.distance(X), 0.f, 1e-4f);
}

TEST(StereoHelpersTest, LineToCam3DLineAnisotropicFocal) {
  // Two pixels of the projection of the 3D segment from A to B, with fx != fy.
  const Vec2f focal(100.f, 50.f), offset(0.f, 0.f);
  const Vec3f A(0.f, 0.f, 10.f), B(1.f, 1.f, 10.f);
  auto proj = [&](const Vec3f& X) {
    return Vec2f(offset.x() + focal.x() * X.x() / X.z(), offset.y() + focal.y() * X.y() / X.z());
  };
  const Vec2f a = proj(A), b = proj(B);
  LineF l(a, b);
  auto L3 = lsfm::line2Cam3dLine(focal, offset, l);
  // On the plane z = fx the line runs parallel to B - A = (1, 1, 0).
  const float inv = 1.f / std::sqrt(2.f);
  EXPECT_NEAR(std::fabs(L3.direction().x()), inv, 1e-5f);
  EXPECT_NEAR(std::fabs(L3.direction().y()), inv, 1e-5f);
  EXPECT_NEAR(L3.direction().z(), 0.f, 1e-6f);
}
