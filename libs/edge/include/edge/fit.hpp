//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file fit.hpp
/// @brief Curve fitting algorithms for edge segments.
/// Provides line fitting for detected edge segments: least-squares regression
/// (RegressionFit) and total least squares via eigen decomposition (EigenFit).

#pragma once

#include <edge/edge_segment.hpp>
#include <edge/index.hpp>
#include <geometry/line.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <utility/value_manager.hpp>

#include <cmath>
#include <string>
#include <type_traits>
#include <vector>


namespace lsfm {

/// @brief Compute the centroid and the second-moment sums of a point sequence.
/// The sums are not divided by the number of points, and the mixed sum is negated.
/// @tparam FT Floating-point type for calculations
/// @tparam PT Point type with getX() and getY() accessors
/// @param beg Beginning iterator of points
/// @param end Ending iterator of points; the range must not be empty
/// @param sx Output sum of squared x deviations
/// @param sy Output sum of squared y deviations
/// @param sxy Output negated sum of the products of x and y deviations
/// @param cx Output X centroid coordinate
/// @param cy Output Y centroid coordinate
template <class FT, class PT>
inline void covariance(const PT* beg, const PT* end, FT& sx, FT& sy, FT& sxy, FT& cx, FT& cy) {
  int count = 0;
  FT sum_x = 0, sum_y = 0;

  std::for_each(beg, end, [&](const PT& lp) {
    ++count;
    sum_x += static_cast<FT>(getX(lp));
    sum_y += static_cast<FT>(getY(lp));
  });

  cx = sum_x / static_cast<FT>(count);
  cy = sum_y / static_cast<FT>(count);
  sx = 0;
  sy = 0;
  sxy = 0;

  std::for_each(beg, end, [&](const PT& lp) {
    FT dx = static_cast<FT>(getX(lp)) - cx;
    FT dy = static_cast<FT>(getY(lp)) - cy;

    sxy -= dx * dy;
    sx += dx * dx;
    sy += dy * dy;
  });
}

/// @brief Compute the weighted centroid and second-moment sums of a point sequence.
/// Each point is weighted with the value of data at its pixel. The sums are not divided by the total weight,
/// and the mixed sum is negated.
/// @tparam FT Floating-point type for calculations
/// @tparam PT Point type with getX() and getY() accessors
/// @tparam DT Data element type in weight matrix
/// @param beg Beginning iterator of points
/// @param end Ending iterator of points
/// @param sx Output weighted sum of squared x deviations
/// @param sy Output weighted sum of squared y deviations
/// @param sxy Output negated weighted sum of the products of x and y deviations
/// @param cx Output X centroid coordinate (weighted)
/// @param cy Output Y centroid coordinate (weighted)
/// @param data Optional weight map; if empty, unweighted statistics computed
template <class FT, class PT, class DT = FT>
inline void covariance(const PT* beg, const PT* end, FT& sx, FT& sy, FT& sxy, FT& cx, FT& cy, const cv::Mat& data) {
  FT count = 0;
  FT sum_x = 0, sum_y = 0;
  sx = 0;
  sy = 0;
  sxy = 0;

  if (data.empty()) {
    std::for_each(beg, end, [&](const PT& lp) {
      ++count;
      sum_x += static_cast<FT>(getX(lp));
      sum_y += static_cast<FT>(getY(lp));
    });

    cx = static_cast<FT>(sum_x) / count;
    cy = static_cast<FT>(sum_y) / count;

    std::for_each(beg, end, [&](const PT& lp) {
      FT dx = static_cast<FT>(getX(lp)) - cx;
      FT dy = static_cast<FT>(getY(lp)) - cy;

      sxy -= dx * dy;
      sx += dx * dx;
      sy += dy * dy;
    });
  } else {
    std::for_each(beg, end, [&](const PT& lp) {
      FT m = static_cast<FT>(data.at<DT>(static_cast<int>(getY(lp)), static_cast<int>(getX(lp))));
      count += m;
      sum_x += static_cast<FT>(getX(lp)) * m;
      sum_y += static_cast<FT>(getY(lp)) * m;
    });

    cx = static_cast<FT>(sum_x) / count;
    cy = static_cast<FT>(sum_y) / count;

    std::for_each(beg, end, [&](const PT& lp) {
      FT m = static_cast<FT>(data.at<DT>(static_cast<int>(getY(lp)), static_cast<int>(getX(lp))));

      FT dx = static_cast<FT>(getX(lp)) - cx;
      FT dy = static_cast<FT>(getY(lp)) - cy;

      sxy -= m * dx * dy;
      sx += m * dx * dx;
      sy += m * dy * dy;
    });
  }
}

/// @brief Scale the normal of a fitted line to unit length.
/// Points without a main direction, such as a single pixel or a square ring, give no normal. They get a vertical one:
/// every line through their center fits them equally well.
/// For float the length is computed in double, where no square of a float overflows or vanishes. That gives the bits
/// of std::hypot without the library call, which costs more than a tenth of a whole split.
/// @tparam FT Floating-point type for calculations
/// @param nx x-component of the normal
/// @param ny y-component of the normal
template <class FT>
inline void normalizeFit(FT& nx, FT& ny) {
  FT norm;
  if constexpr (std::is_same_v<FT, float>) {
    const double x = nx, y = ny;
    norm = static_cast<FT>(std::sqrt(x * x + y * y));
  } else {
    norm = static_cast<FT>(hypot(nx, ny));
  }
  if (norm > 0) {
    nx /= norm;
    ny /= norm;
  } else {
    nx = 0;
    ny = 1;
  }
}

/// @brief Line fitting using regression method.
/// Fits a line to points by least-squares regression along the axis in which they spread less.
/// @tparam FT Floating-point type for calculations
/// @tparam PT Point type
/// @tparam DT Data element type for weighting (default: FT)
template <class FT, class PT, class DT = FT>
class RegressionFit {
 public:
  /// @brief Floating-point type used in calculations
  typedef FT float_type;

  /// @brief Point type
  typedef PT point_type;

  /// @brief Data/weight element type
  typedef DT data_type;

  /// @brief Get the name of this fit method.
  /// @return String "Regression"
  static const std::string name() { return "Regression"; }

  /// @brief Line normal of any length from the sums of a point set, by regression.
  /// Regresses y on x where the points spread more in x than in y, and x on y otherwise.
  /// @param sx Sum of squared x deviations
  /// @param sy Sum of squared y deviations
  /// @param sxy Negated sum of the products of x and y deviations, as covariance() returns it
  /// @param nx Output x component of the normal
  /// @param ny Output y component of the normal
  static inline void fit_unorm(FT sx, FT sy, FT sxy, FT& nx, FT& ny) {
    if (sx > sy) {
      nx = sxy;
      ny = sx;
    } else {
      nx = sy;
      ny = sxy;
    }
  }

  /// @brief Unit line normal from the sums of a point set, by regression.
  ///
  /// @param sx Sum of squared x deviations
  /// @param sy Sum of squared y deviations
  /// @param sxy Negated sum of the products of x and y deviations, as covariance() returns it
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  static inline void fit(FT sx, FT sy, FT sxy, FT& nx, FT& ny) {
    fit_unorm(sx, sy, sxy, nx, ny);
    normalizeFit(nx, ny);
  }

  /// @brief Regression line of a set of points, with a normal of any length.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the normal
  /// @param ny Output y component of the normal
  static inline void fit_unorm(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny) {
    FT sx, sy, sxy;

    covariance(beg, end, sx, sy, sxy, cx, cy);
    fit_unorm(sx, sy, sxy, nx, ny);
  }

  /// @brief Regression line of a set of points.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  static inline void fit(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny) {
    FT sx, sy, sxy;

    covariance(beg, end, sx, sy, sxy, cx, cy);
    fit(sx, sy, sxy, nx, ny);
  }

  /// @brief Weighted regression line of a set of points.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  /// @param data Weights per pixel, of type DT; empty for equal weights
  static inline void fit(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny, const cv::Mat& data) {
    FT sx, sy, sxy;

    covariance<FT, PT, DT>(beg, end, sx, sy, sxy, cx, cy, data);
    fit(sx, sy, sxy, nx, ny);
  }

  /// @brief Regression line of a set of points, as a Line.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  template <template <class> class LPT>
  static inline void fit(const PT* beg, const PT* end, Line<FT, LPT>& l) {
    FT cx, cy, nx, ny;

    fit(beg, end, cx, cy, nx, ny);
    l = Line<FT, LPT>(nx, ny, cx, cy);
  }

  /// @brief Weighted regression line of a set of points, as a Line.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  /// @param data Weights per pixel, of type DT; empty for equal weights
  template <template <class> class LPT>
  static inline void fit(const PT* beg, const PT* end, Line<FT, LPT>& l, const cv::Mat& data) {
    FT cx, cy, nx, ny;

    fit(beg, end, cx, cy, nx, ny, data);
    l = Line<FT, LPT>(nx, ny, cx, cy);
  }
};


/// @brief Line fitting using eigenvalue decomposition.
/// Computes the smallest eigenvector of the covariance matrix to find
/// the best-fit line normal direction.
/// @tparam FT Floating-point type
/// @tparam PT Point type
/// @tparam DT Data/weight element type
template <class FT, class PT, class DT = FT>
class EigenFit {
 public:
  /// @brief Floating-point type used in calculations
  typedef FT float_type;

  /// @brief Point type
  typedef PT point_type;

  /// @brief Data/weight element type
  typedef DT data_type;

  /// @brief Construct the fit; it has no state.
  EigenFit() {}

  /// @brief Get the name of this fit method.
  /// @return "Eigen"
  static std::string name() { return "Eigen"; }

  /// @brief Compute eigenvalues from covariance components.
  /// @param sx X variance
  /// @param sy Y variance
  /// @param sxy Covariance
  /// @param e1 Output largest eigenvalue
  /// @param e2 Output smallest eigenvalue
  static inline void eigen(FT sx, FT sy, FT sxy, FT& e1, FT& e2) {
    FT lambda = static_cast<FT>(0.5) * std::sqrt((sx - sy) * (sx - sy) + 4 * sxy * sxy);
    FT p = static_cast<FT>(0.5) * (sx + sy);
    e1 = p + lambda;
    e2 = p - lambda;
  }

  /// @brief Eigenvalues and the eigenvector of the smaller one.
  ///
  /// The eigenvector is the line's unit normal; (dy, -dx) belongs to the larger eigenvalue.
  ///
  /// @param sx Sum of squared x deviations
  /// @param sy Sum of squared y deviations
  /// @param sxy Negated sum of the products of x and y deviations, as covariance() returns it
  /// @param e1 Output larger eigenvalue
  /// @param e2 Output smaller eigenvalue
  /// @param dx Output x component of the eigenvector of e2
  /// @param dy Output y component of the eigenvector of e2
  static inline void eigen(FT sx, FT sy, FT sxy, FT& e1, FT& e2, FT& dx, FT& dy) {
    eigen(sx, sy, sxy, e1, e2);
    fit(sx, sy, sxy, dx, dy);
  }

  /// @brief Fit unnormalized line normal from covariance components.
  /// Uses eigenvalue decomposition to find the normal direction.
  /// @param sx X variance
  /// @param sy Y variance
  /// @param sxy Covariance
  /// @param nx Output X component of normal (unnormalized)
  /// @param ny Output Y component of normal (unnormalized)
  static inline void fit_unorm(FT sx, FT sy, FT sxy, FT& nx, FT& ny) {
    // Compute smallest eigenvalue
    FT lambda = static_cast<FT>(0.5) * (sx + sy - std::sqrt((sx - sy) * (sx - sy) + 4 * sxy * sxy));

    if (sx > sy) {
      nx = sxy;
      ny = sx - lambda;
    } else {
      nx = sy - lambda;
      ny = sxy;
    }
  }

  /// @brief Fit normalized line normal from covariance components.
  /// @param sx X variance
  /// @param sy Y variance
  /// @param sxy Covariance
  /// @param nx Output X component of unit normal
  /// @param ny Output Y component of unit normal
  static inline void fit(FT sx, FT sy, FT sxy, FT& nx, FT& ny) {
    fit_unorm(sx, sy, sxy, nx, ny);
    normalizeFit(nx, ny);
  }

  /// @brief Total least squares line of a set of points.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  static inline void fit(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny) {
    FT sx, sy, sxy;

    covariance(beg, end, sx, sy, sxy, cx, cy);
    fit(sx, sy, sxy, nx, ny);
  }

  /// @brief Total least squares line of a set of points, with a normal of any length.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the normal
  /// @param ny Output y component of the normal
  static inline void fit_unorm(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny) {
    FT sx, sy, sxy;

    covariance(beg, end, sx, sy, sxy, cx, cy);
    fit_unorm(sx, sy, sxy, nx, ny);
  }

  /// @brief Weighted total least squares line of a set of points.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  /// @param data Weights per pixel, of type DT; empty for equal weights
  static inline void fit(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny, const cv::Mat& data) {
    FT sx, sy, sxy;

    covariance<FT, PT, DT>(beg, end, sx, sy, sxy, cx, cy, data);
    fit(sx, sy, sxy, nx, ny);
  }

  /// @brief Total least squares line of a set of points, as a Line.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  template <template <class> class LPT>
  static inline void fit(const PT* beg, const PT* end, Line<FT, LPT>& l) {
    FT cx, cy, nx, ny;

    fit(beg, end, cx, cy, nx, ny);
    l = Line<FT, LPT>(nx, ny, cx, cy);
  }

  /// @brief Weighted total least squares line of a set of points, as a Line.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  /// @param data Weights per pixel, of type DT; empty for equal weights
  template <template <class> class LPT>
  static inline void fit(const PT* beg, const PT* end, Line<FT, LPT>& l, const cv::Mat& data) {
    FT cx, cy, nx, ny;

    fit(beg, end, cx, cy, nx, ny, data);
    l = Line<FT, LPT>(nx, ny, cx, cy);
  }
};

/// @brief Line fitting using OpenCV eigenvalue decomposition.
/// Uses cv::eigen to solve the 2x2 covariance eigenvalue problem.
/// @tparam FT Floating-point type
/// @tparam PT Point type
/// @tparam DT Data/weight element type
template <class FT, class PT, class DT = FT>
class EigenCVFit {
 public:
  /// @brief Floating-point type
  typedef FT float_type;

  /// @brief Point type
  typedef PT point_type;

  /// @brief Data/weight element type
  typedef DT data_type;

  /// @brief Construct the fit; it has no state.
  EigenCVFit() {}

  /// @brief Get the name of this fit method.
  /// @return "EigenCV"
  static std::string name() { return "EigenCV"; }

  /// @brief Compute eigenvalues using OpenCV.
  /// @param sx X variance
  /// @param sy Y variance
  /// @param sxy Covariance
  /// @param e1 Output largest eigenvalue
  /// @param e2 Output smallest eigenvalue
  static inline void eigen(FT sx, FT sy, FT sxy, FT& e1, FT& e2) {
    cv::Matx<FT, 2, 2> M(sx, sxy, sxy, sy);

    cv::Mat E, V;
    cv::eigen(M, E, V);
    e1 = E.at<FT>(0, 0);
    e2 = E.at<FT>(1, 0);
  }

  /// @brief Eigenvalues and the eigenvector of the smaller one, computed with cv::eigen().
  ///
  /// The eigenvector is the line's unit normal.
  ///
  /// @param sx Sum of squared x deviations
  /// @param sy Sum of squared y deviations
  /// @param sxy Negated sum of the products of x and y deviations, as covariance() returns it
  /// @param e1 Output larger eigenvalue
  /// @param e2 Output smaller eigenvalue
  /// @param dx Output x component of the eigenvector of e2
  /// @param dy Output y component of the eigenvector of e2
  static inline void eigen(FT sx, FT sy, FT sxy, FT& e1, FT& e2, FT& dx, FT& dy) {
    cv::Matx<FT, 2, 2> M(sx, sxy, sxy, sy);

    cv::Mat E, V;
    cv::eigen(M, E, V);
    e1 = E.at<FT>(0, 0);
    e2 = E.at<FT>(1, 0);
    dx = -V.at<FT>(1, 0);
    dy = V.at<FT>(1, 1);
  }

  /// @brief Unit line normal from the sums of a point set, computed with cv::eigen().
  ///
  /// @param sx Sum of squared x deviations
  /// @param sy Sum of squared y deviations
  /// @param sxy Negated sum of the products of x and y deviations, as covariance() returns it
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  static inline void fit(FT sx, FT sy, FT sxy, FT& nx, FT& ny) {
    cv::Matx<FT, 2, 2> M(sx, sxy, sxy, sy);

    cv::Mat E, V;
    cv::eigen(M, E, V);
    nx = -V.at<FT>(1, 0);
    ny = V.at<FT>(1, 1);
  }

  /// @brief Same as fit(): OpenCV's eigenvectors have unit length already.
  ///
  /// @param sx Sum of squared x deviations
  /// @param sy Sum of squared y deviations
  /// @param sxy Negated sum of the products of x and y deviations, as covariance() returns it
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  static inline void fit_unorm(FT sx, FT sy, FT sxy, FT& nx, FT& ny) { fit(sx, sy, sxy, nx, ny); }

  /// @brief Total least squares line of a set of points.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  static inline void fit(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny) {
    FT sx, sy, sxy;

    covariance(beg, end, sx, sy, sxy, cx, cy);
    fit(sx, sy, sxy, nx, ny);
  }

  /// @brief Same as fit(): the normal has unit length.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  static inline void fit_unorm(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny) {
    fit(beg, end, cx, cy, nx, ny);
  }

  /// @brief Weighted total least squares line of a set of points.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  /// @param data Weights per pixel, of type DT; empty for equal weights
  static inline void fit(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny, const cv::Mat& data) {
    FT sx, sy, sxy;

    covariance<FT, PT, DT>(beg, end, sx, sy, sxy, cx, cy, data);
    fit(sx, sy, sxy, nx, ny);
  }

  /// @brief Total least squares line of a set of points, as a Line.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  template <template <class> class LPT>
  static inline void fit(const PT* beg, const PT* end, Line<FT, LPT>& l) {
    FT cx, cy, nx, ny;

    fit(beg, end, cx, cy, nx, ny);
    l = Line<FT, LPT>(nx, ny, cx, cy);
  }

  /// @brief Weighted total least squares line of a set of points, as a Line.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  /// @param data Weights per pixel, of type DT; empty for equal weights
  template <template <class> class LPT>
  static inline void fit(const PT* beg, const PT* end, Line<FT, LPT>& l, const cv::Mat& data) {
    FT cx, cy, nx, ny;

    fit(beg, end, cx, cy, nx, ny, data);
    l = Line<FT, LPT>(nx, ny, cx, cy);
  }
};

/// @brief Base class for line fitting operations.
/// Wraps a FIT implementation with various apply() overloads for different
/// point representations (points, indices, segments).
/// @tparam FIT Underlying fit implementation type
template <class FIT>
class FitLine : public ValueManager {
  FitLine(const FitLine&);

 protected:
  FIT fit_;

 public:
  /// @brief Underlying fit type
  typedef FIT fit_type;

  /// @brief Floating-point type
  typedef typename fit_type::float_type float_type;

  /// @brief Point type
  typedef typename fit_type::point_type point_type;

  /// @brief Construct with a default constructed fit.
  FitLine() : fit_() {}

  /// @brief Construct with a default constructed fit; the options are ignored.
  ///
  /// @param options Ignored
  FitLine(const ValueManager::NameValueVector& options) { static_cast<void>(options); }

  /// @brief Construct with a default constructed fit; the options are ignored.
  ///
  /// @param options Ignored
  FitLine(ValueManager::InitializerList options) : fit_() { static_cast<void>(options); }

  /// @brief Fit a line to a range of points, which are copied into a contiguous buffer first.
  ///
  /// @tparam ITER Iterator whose values convert to point_type
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  template <class ITER, template <class> class LPT>
  inline void apply(ITER beg, ITER end, Line<float_type, LPT>& l) const {
    // type of ITER must have a conversion operator to Point
    std::vector<point_type> tmp(beg, end);
    fit_.fit(&tmp.front(), &tmp.back() + 1, l);
  }

  /// @brief Fit a weighted line to a range of points, which are copied into a contiguous buffer first.
  ///
  /// @tparam ITER Iterator whose values convert to point_type
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  /// @param data Weights per pixel, handed to the fit
  template <class ITER, template <class> class LPT>
  inline void apply(ITER beg, ITER end, Line<float_type, LPT>& l, const cv::Mat& data) const {
    // type of ITER must have a conversion operator to Point
    std::vector<point_type> tmp(beg, end);
    fit_.fit(&tmp.front(), &tmp.back() + 1, l, data);
  }

  /// @brief Fit a line to an array of points.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  template <template <class> class LPT>
  inline void apply(const point_type* beg, const point_type* end, Line<float_type, LPT>& l) const {
    fit_.fit(beg, end, l);
  }

  /// @brief Fit a weighted line to an array of points.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  /// @param data Weights per pixel, handed to the fit
  template <template <class> class LPT>
  inline void apply(const point_type* beg, const point_type* end, Line<float_type, LPT>& l, const cv::Mat& data) const {
    fit_.fit(beg, end, l, data);
  }

  /// @brief Fit a weighted line to the pixels of a range of linear indices.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First index
  /// @param end One past the last index
  /// @param l Output line
  /// @param data Weights per pixel; its column count converts the indices to points
  template <template <class> class LPT>
  inline void apply(typename std::vector<index_type>::const_iterator beg,
                    typename std::vector<index_type>::const_iterator end,
                    Line<float_type, LPT>& l,
                    const cv::Mat& data) const {
    std::vector<point_type> tmp(static_cast<size_t>(std::distance(beg, end)));
    IndexConvert<point_type>::toPoint(beg, end, tmp.begin(), data.cols);
    fit_.fit(&tmp.front(), &tmp.back() + 1, l, data);
  }

  /// @brief Fit a line to a range of a point vector.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  template <template <class> class LPT>
  inline void apply(typename std::vector<point_type>::const_iterator beg,
                    typename std::vector<point_type>::const_iterator end,
                    Line<float_type, LPT>& l) const {
    fit_.fit(&(*beg), &(*(end - 1)) + 1, l);
  }

  /// @brief Fit a weighted line to a range of a point vector.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  /// @param data Weights per pixel, handed to the fit
  template <template <class> class LPT>
  inline void apply(typename std::vector<point_type>::const_iterator beg,
                    typename std::vector<point_type>::const_iterator end,
                    Line<float_type, LPT>& l,
                    const cv::Mat& data) const {
    fit_.fit(&(*beg), &(*(end - 1)) + 1, l, data);
  }


  /// @brief Fit a line to all points of a container.
  ///
  /// @tparam VEC Contiguous container of points with size()
  /// @tparam LPT Point template of the line
  /// @param p Points; must not be empty
  /// @param l Output line
  template <class VEC, template <class> class LPT>
  inline void apply(const VEC& p, Line<float_type, LPT>& l) const {
    apply(&p[0], &p[0] + p.size(), l);
  }

  /// @brief Fit a weighted line to all points of a container.
  ///
  /// @tparam VEC Contiguous container of points with size()
  /// @tparam LPT Point template of the line
  /// @param p Points; must not be empty
  /// @param l Output line
  /// @param data Weights per pixel, handed to the fit
  template <class VEC, template <class> class LPT>
  inline void apply(const VEC& p, Line<float_type, LPT>& l, const cv::Mat& data) const {
    apply(&p[0], &p[0] + p.size(), l, data);
  }

  /// @brief Fit one line to the points of each edge segment.
  ///
  /// @tparam LPT Point template of the lines
  /// @param segments Edge segments, as ranges of points
  /// @param points The points the segments refer to
  /// @param lines Output, one line per segment; earlier content is removed
  template <template <class> class LPT>
  inline void apply(const EdgeSegmentVector& segments,
                    const std::vector<point_type>& points,
                    std::vector<Line<float_type, LPT>>& lines) const {
    lines.clear();
    lines.reserve(segments.size());
    for_each(segments.begin(), segments.end(), [&](const EdgeSegment& seg) {
      Line<float_type, LPT> l;
      fit_.fit(points.data() + seg.begin(), points.data() + seg.end(), l);
      lines.push_back(l);
    });
  }

  /// @brief Fit one line segment to the points of each edge segment.
  ///
  /// The first and last point of an edge segment, in its direction, give the ends of the line segment.
  ///
  /// @tparam LPT Point template of the line segments
  /// @param segments Edge segments, as ranges of points
  /// @param points The points the segments refer to
  /// @param lines Output, one line segment per edge segment; earlier content is removed
  template <template <class> class LPT>
  inline void apply(const EdgeSegmentVector& segments,
                    const std::vector<point_type>& points,
                    std::vector<LineSegment<float_type, LPT>>& lines) const {
    lines.clear();
    lines.reserve(segments.size());
    for_each(segments.begin(), segments.end(), [&](const EdgeSegment& seg) {
      Line<float_type, LPT> l;
      fit_.fit(points.data() + seg.begin(), points.data() + seg.end(), l);
      const point_type& first = points[seg.first()];
      const point_type& last = points[seg.last()];
      lines.push_back(LineSegment<float_type, LPT>(l, first, last));
    });
  }

  /// @brief Get the name of this fit line operator.
  /// @return Name string from the underlying FIT type
  virtual const std::string name() const { return FIT::name(); }
};

/// @brief Line fitting using OpenCV M-Estimator (robust fitting).
/// Wraps cv::fitLine with configurable distance type and parameters.
/// @tparam FT Floating-point type
/// @tparam PT Point type
template <class FT, class PT>
class MEstimatorFit {
 public:
  /// @brief Floating-point type
  typedef FT float_type;

  /// @brief Point type
  typedef PT point_type;

  /// @brief Distance type of cv::fitLine(), a cv::DistanceTypes value.
  int dist;
  /// @brief The distance's parameter (0 for an optimal value) and the accuracies of cv::fitLine() for radius and angle.
  double param, reps, aeps;

  /// @brief Get the name of this fit method.
  /// @return "M-Estimator"
  static std::string name() { return "M-Estimator"; }

  /// @brief Construct with the settings of cv::fitLine().
  ///
  /// @param d Distance type, a cv::DistanceTypes value
  /// @param p Parameter of the distance, 0 for an optimal value
  /// @param r Accuracy of the radius
  /// @param a Accuracy of the angle
  MEstimatorFit(int d = cv::DIST_L2, double p = 0, double r = 0.001, double a = 0.001)
      : dist(d), param(p), reps(r), aeps(a) {}

  /// @brief Robust line fit to a set of points with cv::fitLine().
  ///
  /// The points are converted to cv::Point first, which holds integer coordinates.
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  void fit(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny) const {
    cv::Vec<float, 4> res;
    std::vector<cv::Point> tmp;
    tmp.reserve(static_cast<size_t>(end - beg));
    for (const PT* i = beg; i != end; ++i) tmp.push_back(cv::Point(getX(*i), getY(*i)));
    cv::fitLine(cv::Mat(tmp), res, dist, param, reps, aeps);
    nx = -res[1];
    ny = res[0];
    cx = res[2];
    cy = res[3];
  }

  /// @brief Same as the unweighted fit(); weights are not supported.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  /// @param data Ignored
  void fit(const PT* beg, const PT* end, FT& cx, FT& cy, FT& nx, FT& ny, const cv::Mat& data) const {
    static_cast<void>(data);
    fit(beg, end, cx, cy, nx, ny);
  }

  /// @brief Robust line fit to a set of points, as a Line.
  ///
  /// The points are converted to cv::Point first, which holds integer coordinates.
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  template <template <class> class LPT>
  void fit(const PT* beg, const PT* end, Line<FT, LPT>& l) const {
    cv::Vec<float, 4> res;
    std::vector<cv::Point> tmp;
    tmp.reserve(static_cast<size_t>(end - beg));
    for (const PT* i = beg; i != end; ++i) tmp.push_back(cv::Point(getX(*i), getY(*i)));
    cv::fitLine(cv::Mat(tmp), res, dist, param, reps, aeps);
    l = Line<FT, LPT>(-res[1], res[0], res[2], res[3]);
  }

  /// @brief Same as the unweighted fit(); weights are not supported.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  /// @param data Ignored
  template <template <class> class LPT>
  void fit(const PT* beg, const PT* end, Line<FT, LPT>& l, const cv::Mat& data) const {
    static_cast<void>(data);
    fit(beg, end, l);
  }
};

/// @brief M-Estimator specialization for cv::Point.
/// Avoids copying by wrapping the point array directly as a cv::Mat.
/// @tparam FT Floating-point type
template <class FT>
class MEstimatorFit<FT, cv::Point> {
 public:
  /// @brief Distance type of cv::fitLine(), a cv::DistanceTypes value.
  int dist;
  /// @brief The distance's parameter (0 for an optimal value) and the accuracies of cv::fitLine() for radius and angle.
  double param, reps, aeps;

  /// @brief Floating-point type
  typedef FT float_type;

  /// @brief Point type (cv::Point)
  typedef cv::Point point_type;

  /// @brief Construct with the settings of cv::fitLine().
  ///
  /// @param d Distance type, a cv::DistanceTypes value
  /// @param p Parameter of the distance, 0 for an optimal value
  /// @param r Accuracy of the radius
  /// @param a Accuracy of the angle
  MEstimatorFit(int d = cv::DIST_L2, double p = 0, double r = 0.001, double a = 0.001)
      : dist(d), param(p), reps(r), aeps(a) {}

  /// @brief Get the name of this fit method.
  ///
  /// @return "M-Estimator"
  static std::string name() { return "M-Estimator"; }

  /// @brief Robust line fit to a set of points with cv::fitLine().
  ///
  /// The points are handed to OpenCV without a copy.
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  void fit(const cv::Point* beg, const cv::Point* end, FT& cx, FT& cy, FT& nx, FT& ny) const {
    cv::Vec<float, 4> res;
    cv::Mat tmp(static_cast<int>(end - beg), 2, CV_32SC1, const_cast<cv::Point*>(beg));
    cv::fitLine(tmp, res, dist, param, reps, aeps);
    nx = -res[1];
    ny = res[0];
    cx = res[2];
    cy = res[3];
  }

  /// @brief Same as the unweighted fit(); weights are not supported.
  ///
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param cx Output x coordinate of the centroid
  /// @param cy Output y coordinate of the centroid
  /// @param nx Output x component of the unit normal
  /// @param ny Output y component of the unit normal
  /// @param data Ignored
  void fit(const cv::Point* beg, const cv::Point* end, FT& cx, FT& cy, FT& nx, FT& ny, const cv::Mat& data) const {
    static_cast<void>(data);
    fit(beg, end, cx, cy, nx, ny);
  }

  /// @brief Robust line fit to a set of points, as a Line.
  ///
  /// The points are handed to OpenCV without a copy.
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  template <template <class> class LPT>
  void fit(const cv::Point* beg, const cv::Point* end, Line<FT, LPT>& l) const {
    cv::Vec<float, 4> res;
    cv::Mat tmp(static_cast<int>(end - beg), 2, CV_32SC1, const_cast<cv::Point*>(beg));
    cv::fitLine(tmp, res, dist, param, reps, aeps);
    l = Line<FT, LPT>(-res[1], res[0], res[2], res[3]);
  }

  /// @brief Same as the unweighted fit(); weights are not supported.
  ///
  /// @tparam LPT Point template of the line
  /// @param beg First point
  /// @param end One past the last point; the range must not be empty
  /// @param l Output line
  /// @param data Ignored
  template <template <class> class LPT>
  void fit(const cv::Point* beg, const cv::Point* end, Line<FT, LPT>& l, const cv::Mat& data) const {
    static_cast<void>(data);
    fit(beg, end, l);
  }
};

/// @brief FitLine wrapper for M-Estimator with configurable parameters.
/// Exposes distance type, parameter, reps, and aeps as value-managed options.
/// @tparam FT Floating-point type
/// @tparam PT Point type
template <class FT, class PT>
class MEstimatorFitLine : public FitLine<MEstimatorFit<FT, PT>> {
  using FitLine<MEstimatorFit<FT, PT>>::fit_;

  void init() {
    fit_.dist = cv::DIST_L2;
    fit_.param = 0;
    fit_.reps = 0.001;
    fit_.aeps = 0.001;

    this->add("fit_distance", std::bind(&MEstimatorFitLine<FT, PT>::valueDist, this, std::placeholders::_1),
              "Distance used by the M-estimator.");

    this->add("fit_param", std::bind(&MEstimatorFitLine<FT, PT>::valueParam, this, std::placeholders::_1),
              "Numerical parameter for some types of distances. If it is 0, an optimal value is chosen.");

    this->add("fit_reps", std::bind(&MEstimatorFitLine<FT, PT>::valueREps, this, std::placeholders::_1),
              "Sufficient accuracy for the radius (distance between the coordinate origin and the line)");

    this->add("fit_aeps", std::bind(&MEstimatorFitLine<FT, PT>::valueAEps, this, std::placeholders::_1),
              "Sufficient accuracy for the angle.");
  }

 public:
  using FitLine<MEstimatorFit<FT, PT>>::apply;

  /// @brief Construct with the settings of cv::fitLine().
  ///
  /// @param d Distance type, a cv::DistanceTypes value
  /// @param p Parameter of the distance, 0 for an optimal value
  /// @param r Accuracy of the radius
  /// @param a Accuracy of the angle
  /// @throws cv::Exception If d is not from 1 to 7, p is negative, or r or a is not positive.
  MEstimatorFitLine(int d = cv::DIST_L2, double p = 0, double r = 0.001, double a = 0.001) {
    init();

    CV_Assert(d > 0 && d < 8 && p >= 0 && r > 0 && a > 0);

    fit_.dist = d;
    fit_.param = p;
    fit_.reps = r;
    fit_.aeps = a;
  }

  /// @brief Construct with default settings, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  MEstimatorFitLine(const ValueManager::NameValueVector& options) {
    init();
    this->value(options);
  }

  /// @brief Construct with default settings, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  MEstimatorFitLine(ValueManager::InitializerList options) {
    init();
    this->value(options);
  }

  /// @brief Get or set the distance type via value interface.
  ///
  /// @param d Value object with the new value; Value::NAV() only reads
  /// @return The distance type, after the change if one was made
  Value valueDist(const Value& d = Value::NAV()) {
    if (d.type()) distance(d.getInt());
    return fit_.dist;
  }

  /// @brief Get the distance type.
  ///
  /// @return A cv::DistanceTypes value
  int distance() const { return fit_.dist; }

  /// @brief Set the distance type.
  ///
  /// @param d A cv::DistanceTypes value from 1 to 7; others are ignored
  void distance(int d) {
    if (d > 0 && d < 8) fit_.dist = d;
  }

  /// @brief Get or set the distance parameter via value interface.
  ///
  /// @param p Value object with the new value; Value::NAV() only reads
  /// @return The parameter, after the change if one was made
  Value valueParam(const Value& p = Value::NAV()) {
    if (p.type()) param(p.getDouble());
    return fit_.param;
  }

  /// @brief Get the distance parameter.
  ///
  /// @return The parameter, 0 for an optimal value
  double param() const { return fit_.param; }

  /// @brief Set the distance parameter.
  ///
  /// @param p Parameter, 0 for an optimal value; not checked
  void param(double p) { fit_.param = p; }

  /// @brief Get or set the radius accuracy via value interface.
  ///
  /// @param reps Value object with the new value; Value::NAV() only reads
  /// @return The radius accuracy, after the change if one was made
  Value valueREps(const Value& reps = Value::NAV()) {
    if (reps.type()) rEps(reps.getDouble());
    return fit_.reps;
  }

  /// @brief Get the radius accuracy.
  ///
  /// @return Accuracy of the distance between the line and the origin
  double rEps() const { return fit_.reps; }

  /// @brief Set the radius accuracy.
  ///
  /// @param reps Positive accuracy; others are ignored
  void rEps(double reps) {
    if (reps > 0) fit_.reps = reps;
  }

  /// @brief Get or set the angle accuracy via value interface.
  ///
  /// @param aeps Value object with the new value; Value::NAV() only reads
  /// @return The angle accuracy, after the change if one was made
  Value valueAEps(const Value& aeps = Value::NAV()) {
    if (aeps.type()) aEps(aeps.getDouble());
    return fit_.aeps;
  }

  /// @brief Get the angle accuracy.
  ///
  /// @return Accuracy of the line's angle
  double aEps() const { return fit_.aeps; }

  /// @brief Set the angle accuracy.
  ///
  /// @param aeps Positive accuracy; others are ignored
  void aEps(double aeps) {
    if (aeps > 0) fit_.aeps = aeps;
  }
};
}  // namespace lsfm
