//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_instantiation.cpp
/// @brief Compiles every member of the geometry templates.
///
/// A template member is only compiled where it is used, so one that nothing calls can be broken without any build
/// failing. Explicit instantiation compiles all of them.

// The strict warnings of the test build would hide the errors: instantiation reports them for members no other
// code compiles.
#pragma GCC diagnostic ignored "-Weffc++"
#pragma GCC diagnostic ignored "-Wconversion"

// GCC reports a variable of Eigen's transpose as maybe uninitialized in sanitizer builds, where it is not.
#if defined(__GNUC__) && !defined(__clang__)
#  pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif
#include <geometry/camera.hpp>
#include <geometry/cameracv.hpp>
#include <geometry/line.hpp>
#include <geometry/line3.hpp>
#include <geometry/multiview.hpp>
#include <geometry/plane.hpp>
#include <geometry/polygon.hpp>
#include <geometry/pose.hpp>
#include <geometry/stereo.hpp>
#include <geometry/stereocv.hpp>

#include <gtest/gtest.h>

#include <vector>

#define LSFM_INSTANTIATE_GEOMETRY(FT)      \
  template class lsfm::Line<FT>;           \
  template class lsfm::LineSegment<FT>;    \
  template class lsfm::Line3<FT>;          \
  template class lsfm::LineSegment3<FT>;   \
  template class lsfm::Plane<FT>;          \
  template class lsfm::Polygon<FT>;        \
  template class lsfm::Pose<FT>;           \
  template class lsfm::Camera<FT>;         \
  template class lsfm::CameraHom<FT>;      \
  template class lsfm::CameraPluecker<FT>; \
  template class lsfm::Camera2P<FT>;       \
  template class lsfm::CameraCV<FT>;       \
  template class lsfm::Stereo<FT>;         \
  template class lsfm::StereoPlane<FT>;    \
  template class lsfm::StereoCV<FT>;       \
  template class lsfm::MultiviewStereo<FT>;

LSFM_INSTANTIATE_GEOMETRY(float)
LSFM_INSTANTIATE_GEOMETRY(double)

namespace {

/// @brief Calls the member templates, which explicit instantiation leaves out.
template <class FT>
void useMemberTemplates() {
  using lsfm::Camera;
  using lsfm::Line;
  using lsfm::Line3;
  using lsfm::LineSegment;
  using lsfm::LineSegment3;
  using lsfm::Vec2;
  using lsfm::Vec3;
  using lsfm::Vec4;

  const std::vector<Vec2<FT>> p2;
  const std::vector<Vec3<FT>> p3;
  const std::vector<Vec4<FT>> p4;
  const std::vector<Line<FT>> l2;
  const std::vector<LineSegment<FT>> s2;
  const std::vector<Line3<FT>> l3;
  const std::vector<LineSegment3<FT>> s3;
  std::vector<Vec2<FT>> out2;
  std::vector<Vec3<FT>> out3;
  std::vector<Line<FT>> out_l2;
  std::vector<LineSegment<FT>> out_s2;
  std::vector<Line3<FT>> out_l3;
  std::vector<LineSegment3<FT>> out_s3;

  const lsfm::CameraHom<FT> hom;
  hom.projectH(p4, out3);
  hom.project(p3, out2);

  const lsfm::CameraPluecker<FT> pluecker;
  pluecker.project(l3, out_l2);
  pluecker.projectV(l3, out_l2);
  pluecker.project(s3, out_s2);
  pluecker.projectV(s3, out_s2);

  const lsfm::Camera2P<FT> two_point;
  two_point.project(l3, out_l2);
  two_point.projectV(l3, out_l2);
  two_point.project(s3, out_s2);
  two_point.projectV(s3, out_s2);

  const lsfm::CameraCV<FT> camera_cv;
  camera_cv.project(p3, out2);
  camera_cv.project(l3, out_l2);
  camera_cv.projectV(l3, out_l2);
  camera_cv.project(s3, out_s2);
  camera_cv.projectV(s3, out_s2);

  const Camera<FT> cam;
  const lsfm::Stereo<FT> stereo(cam, cam);
  stereo.triangulate(p2, p2, out3);
  stereo.triangulate(l2, l2, out_l3);
  stereo.triangulateV(l2, l2, out_l3);
  stereo.triangulate(s2, s2, out_s3);
  stereo.triangulateV(s2, s2, out_s3);

  const lsfm::StereoPlane<FT> plane(cam, cam);
  plane.triangulate(l2, l2, out_l3);
  plane.triangulateV(l2, l2, out_l3);
  plane.triangulate(s2, s2, out_s3);
  plane.triangulateV(s2, s2, out_s3);

  const lsfm::StereoCV<FT> stereo_cv(cam, cam);
  stereo_cv.triangulate(p2, p2, out3);
  stereo_cv.triangulate(l2, l2, out_l3);
  stereo_cv.triangulateV(l2, l2, out_l3);
  stereo_cv.triangulate(s2, s2, out_s3);
  stereo_cv.triangulateV(s2, s2, out_s3);

  Line<FT>().template convertTo<double>();
  LineSegment<FT>().template convertTo<double>();
  Line3<FT>().template convertTo<double>();
  LineSegment3<FT>().template convertTo<double>();

  const lsfm::Matx44<FT> identity = lsfm::Matx44<FT>::Identity();
  identity* lsfm::Pose<FT>();
  identity* cam;
}

}  // namespace

// The member templates only have to compile; some of them reject empty input, so they are not run.
TEST(InstantiationTest, EveryMemberCompiles) {
  EXPECT_NE(&useMemberTemplates<float>, nullptr);
  EXPECT_NE(&useMemberTemplates<double>, nullptr);
}
