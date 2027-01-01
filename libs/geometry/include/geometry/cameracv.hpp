//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann & Manuel Lange
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file cameracv.hpp
/// @brief OpenCV-based camera projection implementation.
///
/// Provides CameraCV class that uses OpenCV's cv::projectPoints()
/// for 3D-to-2D projection while keeping the CameraHom interface.
/// Distortion is not modeled.

#pragma once

#include <geometry/camera.hpp>
#include <geometry/eigen2cv.hpp>
#include <opencv2/calib3d/calib3d.hpp>

namespace lsfm {

/// @brief Camera using OpenCV projection methods.
///
/// Uses cv::projectPoints() for point projection, providing compatibility
/// with OpenCV's camera model. No distortion coefficients are passed, so
/// the model is an undistorted pinhole. Projects lines using the two-point
/// method through OpenCV's projection pipeline.
/// @tparam FT Floating-point type.
template <class FT>
class CameraCV : public CameraHom<FT> {
 protected:
  cv::Matx33<FT> camM_{};   ///< @brief OpenCV camera matrix.
  cv::Vec3<FT> transCV_{};  ///< @brief Translation in OpenCV convention.
  using CameraHom<FT>::trans_;
  using CameraHom<FT>::rot_;
  using CameraHom<FT>::focal_;
  using CameraHom<FT>::offset_;
  using CameraHom<FT>::proj_;

  virtual void updateInternals() {
    CameraHom<FT>::updateInternals();
    camM_ = cv::Matx33<FT>(Camera<FT>::composeCameraMatrix(focal_, offset_).data());
    transCV_ = cv::Vec3<FT>(Vec3<FT>(-rodrigues(rot_).transpose() * trans_).data());
  }

 public:
  /// @brief Scalar type of the camera.
  typedef FT float_type;

  /// @brief Construct from individual parameters.
  ///
  /// @param focal_x Focal length in x (pixels).
  /// @param focal_y Focal length in y (pixels).
  /// @param offset_x Principal point x (pixels).
  /// @param offset_y Principal point y (pixels).
  /// @param width Image width (pixels); 0 or less means twice the absolute value of offset_x.
  /// @param height Image height (pixels); 0 or less means twice the absolute value of offset_y.
  /// @param trans_x Camera position x (world coordinates).
  /// @param trans_y Camera position y (world coordinates).
  /// @param trans_z Camera position z (world coordinates).
  /// @param rot_x x component of the Rodrigues rotation vector of the camera (radians).
  /// @param rot_y y component of the Rodrigues rotation vector of the camera (radians).
  /// @param rot_z z component of the Rodrigues rotation vector of the camera (radians).
  CameraCV(FT focal_x = FT(0),
           FT focal_y = FT(0),
           FT offset_x = FT(0),
           FT offset_y = FT(0),
           FT width = FT(0),
           FT height = FT(0),
           FT trans_x = FT(0),
           FT trans_y = FT(0),
           FT trans_z = FT(0),
           FT rot_x = FT(0),
           FT rot_y = FT(0),
           FT rot_z = FT(0))
      : CameraHom<FT>(
            focal_x, focal_y, offset_x, offset_y, width, height, trans_x, trans_y, trans_z, rot_x, rot_y, rot_z) {
    camM_ = cv::Matx33<FT>(Camera<FT>::composeCameraMatrix(focal_, offset_).data());
    transCV_ = cv::Vec3<FT>(Vec3<FT>(-rodrigues(rot_).transpose() * trans_).data());
  }

  /// @brief Construct from field of view and image size.
  ///
  /// @param fov Horizontal field of view (radians), which sets both focal lengths.
  /// @param imageSize Image dimensions (width, height); the principal point is their center.
  /// @param trans Camera position (world coordinates).
  /// @param rot Rodrigues rotation vector of the camera (camera to world).
  CameraCV(FT fov,
           const Vec2<FT>& imageSize,
           const Vec3<FT>& trans = Vec3<FT>(FT(0), FT(0), FT(0)),
           const Vec3<FT>& rot = Vec3<FT>(FT(0), FT(0), FT(0)))
      : CameraHom<FT>(fov, imageSize, trans, rot),
        camM_(cv::Matx33<FT>(Camera<FT>::composeCameraMatrix(focal_, offset_).data())),
        transCV_(cv::Vec3<FT>(Vec3<FT>(-rodrigues(rot_).transpose() * trans_).data())) {}

  /// @brief Construct from intrinsic/extrinsic vectors.
  /// @param focal Focal lengths (fx, fy).
  /// @param offset Principal point (cx, cy).
  /// @param imageSize Image dimensions.
  /// @param trans Camera position (world coordinates).
  /// @param rot Rodrigues rotation vector of the camera (camera to world).
  CameraCV(const Vec2<FT>& focal,
           const Vec2<FT>& offset,
           const Vec2<FT>& imageSize = Vec2<FT>(FT(0), FT(0)),
           const Vec3<FT>& trans = Vec3<FT>(FT(0), FT(0), FT(0)),
           const Vec3<FT>& rot = Vec3<FT>(FT(0), FT(0), FT(0)))
      : CameraHom<FT>(focal, offset, imageSize, trans, rot) {
    camM_ = cv::Matx33<FT>(Camera<FT>::composeCameraMatrix(focal_, offset_).data());
    transCV_ = cv::Vec3<FT>(Vec3<FT>(-rodrigues(rot_).transpose() * trans_).data());
  }

  /// @brief Construct from intrinsic/extrinsic vectors with rotation matrix.
  /// @param focal Focal lengths (fx, fy).
  /// @param offset Principal point (cx, cy).
  /// @param imageSize Image dimensions.
  /// @param trans Camera position (world coordinates).
  /// @param rot Rotation matrix of the camera (camera to world).
  CameraCV(const Vec2<FT>& focal,
           const Vec2<FT>& offset,
           const Vec2<FT>& imageSize,
           const Vec3<FT>& trans,
           const Matx33<FT>& rot)
      : CameraHom<FT>(focal, offset, imageSize, trans, rot) {
    camM_ = cv::Matx33<FT>(Camera<FT>::composeCameraMatrix(focal_, offset_).data());
    transCV_ = cv::Vec3<FT>(Vec3<FT>(-rodrigues(rot_).transpose() * trans_).data());
  }

  /// @brief Construct from camera matrix and extrinsics.
  /// @param cam Camera intrinsic matrix (3x3).
  /// @param trans Camera position (world coordinates).
  /// @param rot Rodrigues rotation vector of the camera (camera to world).
  /// @param imageSize Image dimensions.
  CameraCV(const Matx33<FT>& cam,
           const Vec3<FT>& trans,
           const Vec3<FT>& rot = Vec3<FT>(FT(0), FT(0), FT(0)),
           const Vec2<FT>& imageSize = Vec2<FT>(FT(0), FT(0)))
      : CameraHom<FT>(cam, trans, rot, imageSize) {
    camM_ = cv::Matx33<FT>(Camera<FT>::composeCameraMatrix(focal_, offset_).data());
    transCV_ = cv::Vec3<FT>(Vec3<FT>(-rodrigues(rot_).transpose() * trans_).data());
  }

  /// @brief Construct from camera and rotation matrices.
  /// @param cam Camera intrinsic matrix (3x3).
  /// @param trans Camera position (world coordinates).
  /// @param rot Rotation matrix of the camera (camera to world).
  /// @param imageSize Image dimensions.
  CameraCV(const Matx33<FT>& cam,
           const Vec3<FT>& trans,
           const Matx33<FT>& rot,
           const Vec2<FT>& imageSize = Vec2<FT>(FT(0), FT(0)))
      : CameraHom<FT>(cam, trans, rot, imageSize) {
    camM_ = cv::Matx33<FT>(Camera<FT>::composeCameraMatrix(focal_, offset_).data());
    transCV_ = cv::Vec3<FT>(Vec3<FT>(-rodrigues(rot_).transpose() * trans_).data());
  }

  /// @brief Construct from projection matrix.
  /// @param proj 3x4 projection matrix.
  /// @param imageSize Image dimensions.
  CameraCV(const Matx34<FT>& proj, const Vec2<FT>& imageSize = Vec2<FT>(FT(0), FT(0)))
      : CameraHom<FT>(proj, imageSize) {
    camM_ = cv::Matx33<FT>(Camera<FT>::composeCameraMatrix(focal_, offset_).data());
    transCV_ = cv::Vec3<FT>(Vec3<FT>(-rodrigues(rot_).transpose() * trans_).data());
  }

  /// @brief Copy construct from base Camera.
  /// @param cam Source camera.
  CameraCV(const Camera<FT>& cam) : CameraHom<FT>(cam) {
    camM_ = cv::Matx33<FT>(Camera<FT>::composeCameraMatrix(focal_, offset_).data());
    transCV_ = cv::Vec3<FT>(Vec3<FT>(-rodrigues(rot_).transpose() * trans_).data());
  }

  /// @name Projection Methods
  /// @{

  using CameraHom<FT>::project;

  /// @brief Project vector of 3D points using OpenCV.
  /// @param vh Input 3D point vector.
  /// @param[out] ret Output 2D point vector.
  inline void project(const std::vector<Vec3<FT>>& vh, std::vector<Vec2<FT>>& ret) const {
    Vec3<FT> r = -rot_;
    ret.resize(vh.size());
    if (vh.size() > 0) cv::projectPoints(cv::Mat(vh), cv::Vec3<FT>(r.data()), transCV_, camM_, cv::Mat(), cv::Mat(ret));
  }

  /// @brief Project single 3D point using OpenCV.
  /// @param p 3D point.
  /// @return 2D projected point.
  inline Vec2<FT> project(const Vec3<FT>& p) const {
    std::vector<Vec3<FT>> endpoints3;
    std::vector<Vec2<FT>> endpoints2;
    endpoints3.push_back(p);
    project(endpoints3, endpoints2);
    return endpoints2[0];
  }

  /// @brief Project points from OpenCV Mat using OpenCV.
  /// @param points_as_cols Points stored as columns.
  /// @return Projected 2D points as Mat.
  inline cv::Mat project(const cv::Mat& points_as_cols) const {
    cv::Mat ret;
    Vec3<FT> r = -rot_;
    cv::projectPoints(points_as_cols, cv::Vec3<FT>(r.data()), transCV_, camM_, cv::Mat(), ret);
    return ret;
  }

  /// @brief Project 3D line to 2D via two-point projection using OpenCV.
  ///
  /// The two points are the line's origin and the point one unit further along its direction. Points at zero
  /// depth or behind the camera are not detected.
  /// @param line 3D line.
  /// @return 2D projected line.
  inline Line<FT> project(const Line3<FT>& line) const {
    std::vector<Vec3<FT>> endpoints3;
    std::vector<Vec2<FT>> endpoints2;
    endpoints3.push_back(line.origin());
    endpoints3.push_back(line.distanceOrigin(1));

    project(endpoints3, endpoints2);
    return Line<FT>(endpoints2[0], endpoints2[1]);
  }

  /// @brief Project vector of 3D lines to 2D using OpenCV.
  /// @tparam V1 Input container type.
  /// @tparam V1Args Further template arguments of the input container.
  /// @tparam LV Output container type.
  /// @param vl3 Input 3D line vector.
  /// @param[out] ret Output 2D line vector.
  template <template <class, class...> class V1, class... V1Args, class LV>
  inline void project(const V1<Line3<FT>, V1Args...>& vl3, LV& ret) const {
    std::vector<Vec3<FT>> endpoints3;
    std::vector<Vec2<FT>> endpoints2;
    endpoints3.reserve(vl3.size());
    for_each(vl3.begin(), vl3.end(), [&](const Line3<FT>& l) {
      endpoints3.push_back(l.origin());
      endpoints3.push_back(l.distanceOrigin(1));
    });
    ret.clear();
    ret.reserve(vl3.size());
    project(endpoints3, endpoints2);
    for (size_t i = 0; i != endpoints2.size(); i += 2) {
      ret.push_back(Line<FT>(endpoints2[i], endpoints2[i + 1]));
    }
  }

  /// @brief Project generic 3D line vector to 2D using OpenCV.
  /// @tparam LV Input container type (must contain Line3-compatible objects).
  /// @param vl3 Input 3D line vector.
  /// @param[out] ret Output 2D line vector.
  template <class LV>
  inline void projectV(const LV& vl3, std::vector<Line<FT>>& ret) const {
    std::vector<Vec3<FT>> endpoints3;
    std::vector<Vec2<FT>> endpoints2;
    endpoints3.reserve(vl3.size());
    for_each(vl3.begin(), vl3.end(), [&](const Line3<FT>& l) {
      endpoints3.push_back(l.origin());
      endpoints3.push_back(l.distanceOrigin(1));
    });
    ret.clear();
    ret.reserve(vl3.size());
    project(endpoints3, endpoints2);
    for (size_t i = 0; i != endpoints2.size(); i += 2) {
      ret.push_back(Line<FT>(endpoints2[i], endpoints2[i + 1]));
    }
  }

  /// @brief Project 3D line segment to 2D using OpenCV.
  /// @param line 3D line segment.
  /// @return 2D line segment.
  inline LineSegment<FT> project(const LineSegment3<FT>& line) const {
    std::vector<Vec3<FT>> endpoints3;
    std::vector<Vec2<FT>> endpoints2;
    endpoints3.push_back(line.startPoint());
    endpoints3.push_back(line.endPoint());

    project(endpoints3, endpoints2);
    return LineSegment<FT>(endpoints2[0], endpoints2[1]);
  }

  /// @brief Project vector of 3D line segments to 2D using OpenCV.
  /// @tparam V1 Input container type.
  /// @tparam V1Args Further template arguments of the input container.
  /// @tparam LV Output container type.
  /// @param vl3 Input 3D line segment vector.
  /// @param[out] ret Output 2D line segment vector.
  template <template <class, class...> class V1, class... V1Args, class LV>
  inline void project(const V1<LineSegment3<FT>, V1Args...>& vl3, LV& ret) const {
    std::vector<Vec3<FT>> endpoints3;
    std::vector<Vec2<FT>> endpoints2;
    endpoints3.reserve(vl3.size() * 2);
    for_each(vl3.begin(), vl3.end(), [&](const LineSegment3<FT>& l) {
      endpoints3.push_back(l.startPoint());
      endpoints3.push_back(l.endPoint());
    });
    ret.clear();
    ret.reserve(vl3.size());
    project(endpoints3, endpoints2);
    for (size_t i = 0; i != endpoints2.size(); i += 2) {
      ret.push_back(LineSegment<FT>(endpoints2[i], endpoints2[i + 1]));
    }
  }

  /// @brief Project generic 3D line segment vector to 2D using OpenCV.
  /// @tparam LV Input container type (must contain LineSegment3-compatible objects).
  /// @param vl3 Input 3D line segment vector.
  /// @param[out] ret Output 2D line segment vector.
  template <class LV>
  inline void projectV(const LV& vl3, std::vector<LineSegment<FT>>& ret) const {
    std::vector<Vec3<FT>> endpoints3;
    std::vector<Vec2<FT>> endpoints2;
    endpoints3.reserve(vl3.size() * 2);
    for_each(vl3.begin(), vl3.end(), [&](const LineSegment3<FT>& l) {
      endpoints3.push_back(l.startPoint());
      endpoints3.push_back(l.endPoint());
    });
    ret.clear();
    ret.reserve(vl3.size());
    project(endpoints3, endpoints2);
    for (size_t i = 0; i != endpoints2.size(); i += 2) {
      ret.push_back(LineSegment<FT>(endpoints2[i], endpoints2[i + 1]));
    }
  }

  /// @}

  /// @brief Virtual destructor for proper inheritance.
  virtual ~CameraCV() = default;
};

/// @brief Single-precision OpenCV camera.
typedef CameraCV<float> CameraCVf;

/// @brief Double-precision OpenCV camera.
typedef CameraCV<double> CameraCVd;

}  // namespace lsfm
