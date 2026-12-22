//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_uncertainty.hpp
/// @brief Uncertainty of a fitted 2D line, estimated from its support points.

#pragma once

#include <geometry/line.hpp>

#include <algorithm>
#include <cstddef>

namespace lsfm {

/// @brief Uncertainty of a fitted 2D line.
///
/// A line fit has two degrees of freedom: a shift along the normal and a
/// rotation. Taken at the centroid of the support points the two are
/// uncorrelated, so two variances and the position of the centroid describe the
/// whole covariance.
/// @tparam FT Floating-point type.
template <class FT>
struct LineUncertainty {
  /// @brief Centroid of the support, as a position along the line (see Line::project).
  FT anchor{0};
  /// @brief Variance of the normal shift at the anchor, in square pixels.
  FT offset_variance{0};
  /// @brief Variance of the line angle, in square radians.
  FT angle_variance{0};

  /// @brief Variance of the line across its direction at a position along it.
  /// @param position Position along the line, as Line::project returns it.
  /// @return The variance in square pixels. It grows away from the anchor.
  FT varianceAt(FT position) const {
    const FT lever = position - anchor;
    return offset_variance + lever * lever * angle_variance;
  }
};

/// @brief How the scatter of support points turns into a line's uncertainty.
/// @tparam FT Floating-point type.
template <class FT>
struct LineUncertaintyOptions {
  /// @brief Least standard deviation of one support point across the line, in
  /// pixels. A pixel grid places points no better than its own rounding, even
  /// where a short or axis-parallel line shows no scatter at all.
  FT min_point_std{static_cast<FT>(0.29)};
  /// @brief Number of neighboring support points that carry one independent
  /// measurement. Smoothing and rounding give neighbors a common error.
  FT correlation_length{static_cast<FT>(3)};
  /// @brief Standard deviation of the error all support points of a line have
  /// in common, in pixels. More points do not average it out: on an
  /// axis-parallel edge every pixel is rounded the same way.
  FT common_std{static_cast<FT>(0.2)};
};

/// @brief Uncertainty of a line without support points.
///
/// Spreads points of the least standard deviation evenly over the segment, one
/// per pixel.
/// @tparam FT Floating-point type.
/// @tparam LPT Point template of the line.
/// @param line The segment.
/// @param options The point error to assume.
/// @return The uncertainty.
template <class FT, template <class> class LPT>
LineUncertainty<FT> estimateLineUncertainty(const LineSegment<FT, LPT>& line,
                                            const LineUncertaintyOptions<FT>& options = LineUncertaintyOptions<FT>()) {
  const FT count = std::max(line.length() + 1, static_cast<FT>(2));
  const FT variance = options.min_point_std * options.min_point_std * options.correlation_length;
  LineUncertainty<FT> ret;
  ret.anchor = line.center();
  ret.offset_variance = variance / count + options.common_std * options.common_std;
  // sum of squared distances to the center for `count` points spaced by one pixel
  ret.angle_variance = variance * 12 / (count * (count * count - 1));
  return ret;
}

/// @brief Uncertainty of a line fitted to support points.
/// @tparam FT Floating-point type.
/// @tparam LPT Point template of the line.
/// @tparam ITER Forward iterator over points.
/// @param line The segment, fitted to the points by least squares.
/// @param begin The first support point.
/// @param end One past the last support point.
/// @param options The error model of a point.
/// @return The uncertainty; with fewer than three points, or points that all
///   project to one position, that of a line without support.
template <class FT, template <class> class LPT, class ITER>
LineUncertainty<FT> estimateLineUncertainty(const LineSegment<FT, LPT>& line,
                                            ITER begin,
                                            ITER end,
                                            const LineUncertaintyOptions<FT>& options = LineUncertaintyOptions<FT>()) {
  double count = 0, mean = 0, spread = 0, residual = 0;
  for (ITER it = begin; it != end; ++it) {
    const FT x = static_cast<FT>(getX(*it)), y = static_cast<FT>(getY(*it));
    const double position = static_cast<double>(line.project(x, y));
    const double distance = static_cast<double>(line.distance(x, y));
    // Welford's update: long lines far from the origin keep their precision
    count += 1;
    const double delta = position - mean;
    mean += delta / count;
    spread += delta * (position - mean);
    residual += distance * distance;
  }
  if (count < 3 || spread < 1) return estimateLineUncertainty(line, options);

  const double floor = static_cast<double>(options.min_point_std);
  const double variance =
      std::max(residual / (count - 2), floor * floor) * static_cast<double>(options.correlation_length);
  LineUncertainty<FT> ret;
  ret.anchor = static_cast<FT>(mean);
  ret.offset_variance = static_cast<FT>(variance / count) + options.common_std * options.common_std;
  ret.angle_variance = static_cast<FT>(variance / spread);
  return ret;
}

}  // namespace lsfm
