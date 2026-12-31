//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_camera_variants.cpp
/// @brief Unit tests for camera model variants.
// Verify multiple camera projection variants agree (Pluecker, CV, 2P)

#include <geometry/camera.hpp>
#include <geometry/cameracv.hpp>

#include <gtest/gtest.h>

using FT = float;
using lsfm::Line3;
using lsfm::LineSegment3;
using lsfm::Vec2;
using lsfm::Vec3;
using CamP = lsfm::CameraPluecker<FT>;
using CamCV = lsfm::CameraCV<FT>;
using Cam2P = lsfm::Camera2P<FT>;

static std::vector<Vec3<FT>> makeCube() {
  return {{-1, 1, 1}, {1, 1, 1}, {1, -1, 1}, {-1, -1, 1}, {-1, 1, -1}, {1, 1, -1}, {1, -1, -1}, {-1, -1, -1}};
}

TEST(CameraVariantsTest, ProjectPointsAgree) {
  Vec3<FT> origin(0, 0, 10);
  Vec3<FT> orientation(3.14159265f, 0, 0);  // flip to look towards -Z
  FT fov = static_cast<FT>(50.0 / 180.0 * 3.14159265);
  Vec2<FT> size(800, 400);

  CamP camP(fov, size, origin, orientation);
  CamCV camCV(fov, size, origin, orientation);
  Cam2P cam2P(fov, size, origin, orientation);

  auto verts = makeCube();
  std::vector<Vec2<FT>> pP, pCV, p2P;
  pP.reserve(verts.size());
  pCV.reserve(verts.size());
  p2P.reserve(verts.size());
  for (auto& v : verts) {
    pP.push_back(camP.project(v));
    pCV.push_back(camCV.project(v));
    p2P.push_back(cam2P.project(v));
  }
  ASSERT_EQ(pP.size(), verts.size());
  ASSERT_EQ(pCV.size(), verts.size());
  ASSERT_EQ(p2P.size(), verts.size());
  for (size_t i = 0; i < verts.size(); ++i) {
    EXPECT_NEAR(pP[i].x(), pCV[i].x(), 1e-3f);
    EXPECT_NEAR(pP[i].y(), pCV[i].y(), 1e-3f);
    EXPECT_NEAR(pP[i].x(), p2P[i].x(), 1e-3f);
    EXPECT_NEAR(pP[i].y(), p2P[i].y(), 1e-3f);
  }
}

TEST(CameraVariantsTest, ProjectLinesAgree) {
  Vec3<FT> origin(0, 0, 10);
  Vec3<FT> orientation(3.14159265f, 0, 0);
  FT fov = static_cast<FT>(50.0 / 180.0 * 3.14159265);
  Vec2<FT> size(800, 400);

  CamP camP(fov, size, origin, orientation);
  CamCV camCV(fov, size, origin, orientation);
  Cam2P cam2P(fov, size, origin, orientation);

  auto verts = makeCube();
  std::vector<std::pair<size_t, size_t>> edges = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                                                  {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
  std::vector<Line3<FT>> lines;
  lines.reserve(edges.size());
  for (auto e : edges) lines.emplace_back(LineSegment3<FT>(verts[e.first], verts[e.second]));

  std::vector<lsfm::Line<FT>> lP, lCV, l2P;
  camP.project(lines, lP);
  camCV.project(lines, lCV);
  cam2P.project(lines, l2P);
  ASSERT_EQ(lP.size(), lines.size());
  for (size_t i = 0; i < lines.size(); ++i) {
    // Compare normals and distances
    EXPECT_NEAR(lP[i].normalX(), lCV[i].normalX(), 1e-3f);
    EXPECT_NEAR(lP[i].normalY(), lCV[i].normalY(), 1e-3f);
    EXPECT_NEAR(lP[i].originDist(), lCV[i].originDist(), 1e-2f);
    EXPECT_NEAR(lP[i].normalX(), l2P[i].normalX(), 1e-2f);
    EXPECT_NEAR(lP[i].normalY(), l2P[i].normalY(), 1e-2f);
    EXPECT_NEAR(lP[i].originDist(), l2P[i].originDist(), 2e-1f);
  }
}

TEST(CameraVariantsTest, ProjectsAVectorOfHomogeneousPoints) {
  const lsfm::CameraHom<FT> camera(Vec2<FT>(500, 600), Vec2<FT>(320, 240), Vec2<FT>(640, 480), Vec3<FT>(1, -2, 10),
                                   Vec3<FT>(3.0f, 0.1f, -0.2f));
  std::vector<lsfm::Vec4<FT>> points;
  for (const auto& v : makeCube()) points.push_back(lsfm::Vec4<FT>(v.x(), v.y(), v.z(), 1));

  std::vector<Vec3<FT>> projected;
  camera.projectH(points, projected);

  ASSERT_EQ(projected.size(), points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const Vec3<FT> single = camera.projectH(points[i]);
    for (int k = 0; k < 3; ++k) EXPECT_NEAR(projected[i][k], single[k], 1e-2f);
  }
}

// The constructor from camera matrix, position and Rodrigues vector must place the OpenCV camera like the others.
TEST(CameraVariantsTest, CameraCvFromMatrixAndRodriguesVectorUsesThePosition) {
  const lsfm::Matx33<FT> intrinsics(500, 0, 320, 0, 600, 240, 0, 0, 1);
  const Vec3<FT> position(1, -2, 10);
  const Vec3<FT> rotation(3.0f, 0.1f, -0.2f);

  const lsfm::CameraHom<FT> reference(intrinsics, position, rotation);
  const CamCV camera(intrinsics, position, rotation);
  // the same intrinsics written with another scale, as a decomposition may return them
  const lsfm::Matx33<FT> scaled(1000, 0, 640, 0, 1200, 480, 0, 0, 2);
  const CamCV from_scaled(scaled, position, rotation);
  const CamCV from_scaled_matrix(scaled, position, lsfm::rodrigues(rotation));

  for (const auto& v : makeCube()) {
    const Vec2<FT> expected = reference.project(v);
    for (const CamCV* cv_camera : {&camera, &from_scaled, &from_scaled_matrix}) {
      const Vec2<FT> actual = cv_camera->project(v);
      EXPECT_NEAR(actual.x(), expected.x(), 1e-2f);
      EXPECT_NEAR(actual.y(), expected.y(), 1e-2f);
    }
  }
}

// The scalar overload takes the image size and the vector overload the principal point, so both give the same angle
// for a centered principal point.
TEST(CameraVariantsTest, FieldOfViewOverloadsAgreeForACenteredPrincipalPoint) {
  const Vec2<FT> focal(500, 600);
  const Vec2<FT> size(640, 480);
  const Vec2<FT> both = lsfm::Camera<FT>::focal2Fov(focal, Vec2<FT>(320, 240));

  EXPECT_FLOAT_EQ(both.x(), lsfm::Camera<FT>::focal2Fov(focal.x(), size.x()));
  EXPECT_FLOAT_EQ(both.y(), lsfm::Camera<FT>::focal2Fov(focal.y(), size.y()));
}
