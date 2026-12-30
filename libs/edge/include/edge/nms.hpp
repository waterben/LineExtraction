//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file nms.hpp
/// @brief Non-Maximum Suppression (NMS) edge detection algorithms.
/// This header provides multiple implementations of non-maximum suppression for edge
/// detection, including precise and fast variants with 4-directional and 8-directional
/// gradient checking. Supports both scalar and vector thresholds.

#pragma once

#include <edge/hysteresis.hpp>
#include <edge/index.hpp>
#include <imgproc/gradient.hpp>
#include <imgproc/interpolate.hpp>
#include <opencv2/core/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <type_traits>
#include <vector>


namespace lsfm {

/// @brief Add a seed index to the seed vector.
/// Safely casts and pushes an integer index onto the seed vector.
/// @param seeds Output vector of seed indices
/// @param idx Seed index to add
inline void addSeed(IndexVector& seeds, int idx) { seeds.push_back(static_cast<IndexVector::value_type>(idx)); }

// expected gradient direction are:
//           bright
//             ^ gy < 0->-pi/2
//             |
//     gx < 0  |  gx > 0->0
// bright <-- dark --> bright
//             |
//             |                             gradient direction of edge
//             v gy > 0->pi/2                              ^
//           bright                                        |
//                                                         |
// The gradient is orthogonal to the line direction  -------------> line direction
// line direction = gradient direction + pi/2
// Since the positive y axis is from top to bottom, the positive rotation is clockwise
// For 8 region NMS we define following tags:
//
//  5   6   7
//   \  |  /
//    \ | /
//  4 --+-- 0
//    / | \
//   /  |  \
//  3   2   1
//
//
// The 4 region NMS only uses the positive part
//
//  1   2   3
//   \  |  /
//    \ | /
//  0 --+-- 0
//    / | \
//   /  |  \
//  3   2   1
//
// gradient to map ids:
//
//     -pi/8 to   pi/8 = 2 right
//      pi/8 to  3pi/8 = 3 right down
//     3pi/8 to  5pi/8 = 4 down
//     5pi/8 to  7pi/8 = 5 down left
//     7pi/8 to -7pi/8 = 6 left
//    -5pi/8 to -7pi/8 = 7 left up
//    -3pi/8 to -5pi/8 = 0 up
//     -pi/8 to -3pi/8 = 1 up right


/// @brief Maps gradient direction to 8-direction quantized indices.
/// Quantizes continuous gradient directions into 8 discrete directions (0-7)
/// used for non-maximum suppression. Direction ranges from -pi to pi.
/// @tparam DT Floating-point data type (float, double)
template <class DT>
struct EMap8 {
  /// @brief Number of directions reported for this encoder.
  ///
  /// Declared as 4, although map() returns one of 8 directions.
  static constexpr int NUM_DIR = 4;

  /// @brief Map normalized gradient components to direction index.
  /// @param dmap Output direction map value (0-7)
  /// @param xs Normalized X gradient component (between -1 and 1)
  /// @param ys Normalized Y gradient component (between -1 and 1)
  static inline void map(char& dmap, DT xs, DT ys) {
    // we are within +-pi/8 at x
    if (std::abs(xs) > static_cast<DT>(0.923879533)) {
      dmap = (xs > 0 ? 2 : 6);
      // we are within +-pi/8 at y
    } else if (std::abs(ys) > static_cast<DT>(0.923879533)) {
      dmap = (ys > 0 ? 4 : 0);
    } else {
      if (xs > 0)
        dmap = (ys > 0 ? 3 : 1);
      else
        dmap = (ys > 0 ? 5 : 7);
    }
  }

  /// @brief Get the type identifier for 8-direction encoding.
  /// @return Character '8' identifying this direction encoder
  static inline char type() { return '8'; };
};

/// @brief Maps gradient direction to 4-direction quantized indices.
/// Quantizes continuous gradient directions into 4 discrete directions (0-3)
/// used for simplified non-maximum suppression on cardinal directions only.
/// @tparam DT Floating-point data type (float, double)
template <class DT>
struct EMap4 {
  static constexpr int NUM_DIR = 4;  ///< @brief Number of directions map() returns.

  /// @brief Map normalized gradient components to 4-direction index.
  /// @param dmap Output direction map value (0-3, cardinal directions)
  /// @param xs Normalized X gradient component (between -1 and 1)
  /// @param ys Normalized Y gradient component (between -1 and 1)
  static inline void map(char& dmap, DT xs, DT ys) {
    // we are within +-pi/8 at x
    if (std::abs(xs) > static_cast<DT>(0.923879533)) {
      dmap = 2;
      // we are within +-pi/8 at y
    } else if (std::abs(ys) > static_cast<DT>(0.923879533)) {
      dmap = 0;
    } else {
      dmap = (xs * ys > 0 ? 3 : 1);
    }
  }

  /// @brief Get the type identifier for 4-direction encoding.
  /// @return Character '4' identifying this direction encoder
  static inline char type() { return '4'; };
};

/// @{

/// @brief Set border region of a cv::Mat to a given value.
/// @tparam MT Matrix element data type
/// @param mat The input/output matrix to modify
/// @param borderStart Number of rows to set at the top and of columns to set at the left
/// @param borderEnd Number of rows to set at the bottom and of columns to set at the right
/// @param val The value to set in border regions
template <class MT>
inline void setBorder(cv::Mat& mat, int borderStart, int borderEnd, MT val) {
  mat.rowRange(0, borderStart).setTo(val);
  mat.rowRange(mat.rows - borderEnd, mat.rows).setTo(val);
  mat.colRange(0, borderStart).setTo(val);
  mat.colRange(mat.cols - borderEnd, mat.cols).setTo(val);
}

/// @brief Set border region of a cv::Mat to a given value using uniform border width.
/// @tparam MT Matrix element data type
/// @param mat The input/output matrix to modify
/// @param border Number of pixels to set on all borders
/// @param val The value to set in border regions
template <class MT>
inline void setBorder(cv::Mat& mat, int border, MT val) {
  mat.rowRange(0, border).setTo(val);
  mat.rowRange(mat.rows - border, mat.rows).setTo(val);
  mat.colRange(0, border).setTo(val);
  mat.colRange(mat.cols - border, mat.cols).setTo(val);
}
/// @}

namespace detail {

/// @brief Where a gradient lies relative to the lines at 22.5 and 67.5 degrees from the x axis.
enum class GradientSector {
  kHorizontal,  ///< @brief Below 22.5 degrees: the neighbors are to the left and to the right.
  kVertical,    ///< @brief Above 67.5 degrees: the neighbors are above and below.
  kDiagonal     ///< @brief Between the two lines: the neighbors are on a diagonal.
};

/// @brief Sector of a gradient, which decides the neighbors a suppression compares a pixel with.
///
/// The tangent of 22.5 degrees is taken in units of 2^-15, and that of 67.5 degrees is 2 more. An integer
/// gradient is compared in 64 bits, so that no response of its type overflows.
///
/// @tparam MT Type the gradient components are held in (integral or floating point)
/// @param xs Gradient in x direction
/// @param ys Gradient in y direction
/// @return Sector of the gradient; one on a line belongs to the diagonal
template <class MT>
inline GradientSector gradient_sector(MT xs, MT ys) {
  using Wide = std::conditional_t<std::is_integral_v<MT>, std::int64_t, MT>;
  constexpr int kTg22 = 13573;  // 0.41421356 * 2^15, rounded

  const Wide axs = std::abs(static_cast<Wide>(xs));
  const Wide ays = std::abs(static_cast<Wide>(ys)) * 32768;
  const Wide tg22x = axs * kTg22;

  if (ays < tg22x) return GradientSector::kHorizontal;
  const Wide tg67x = tg22x + (axs * 65536);
  return ays > tg67x ? GradientSector::kVertical : GradientSector::kDiagonal;
}

/// @brief Whether a gradient component lies at a limit of its integer type, where the filter cut it off.
///
/// @tparam GT Gradient type; a floating-point one never saturates
/// @param gx Gradient in x direction
/// @param gy Gradient in y direction
/// @return True if one of the two is the smallest or the largest value of the type
template <class GT>
inline bool is_saturated(GT gx, GT gy) {
  if constexpr (std::is_integral_v<GT>) {
    using Limits = std::numeric_limits<GT>;
    return gx == Limits::max() || gx == Limits::min() || gy == Limits::max() || gy == Limits::min();
  } else {
    return false;
  }
}

/// @brief Whether a pixel is the maximum between its two neighbors on a diagonal.
///
/// It has to exceed both. Across a strong diagonal edge the responses saturate, though, so several pixels in a row
/// share the largest magnitude. The first of them counts there, as it does along rows and columns.
///
/// @tparam MT Magnitude type
/// @tparam GT Gradient type
/// @param m Magnitude of the pixel
/// @param before Magnitude of the neighbor in the row above
/// @param behind Magnitude of the neighbor in the row below
/// @param gx Gradient of the pixel in x direction
/// @param gy Gradient of the pixel in y direction
/// @return True if the pixel is a maximum
template <class MT, class GT>
inline bool is_diagonal_maximum(MT m, MT before, MT behind, GT gx, GT gy) {
  return m > before && (m > behind || (m == behind && is_saturated(gx, gy)));
}

/// @brief Bound a suppression border for an image of the given size.
///
/// The neighbor reads need a border of at least 1. A border beyond the larger image side covers the image as
/// that side does, so lowering it keeps sums with it from overflowing.
///
/// @param border Requested border width
/// @param rows Image height
/// @param cols Image width
/// @return Border width between 1 and the larger image side (1 for an empty image)
inline int bounded_nms_border(int border, int rows, int cols) {
  return std::clamp(border, 1, std::max({1, rows, cols}));
}

/// @brief Mark the border of a suppression direction map, or all of it if the borders cover it.
///
/// @param dmap Direction map (CV_8S) to mark with -1
/// @param border_start Width of the top and left border, at least 0
/// @param border_end Width of the bottom and right border, at least 0
/// @return False if the borders leave no pixel to suppress
inline bool set_nms_border(cv::Mat& dmap, int border_start, int border_end) {
  if (border_start >= dmap.rows - border_end || border_start >= dmap.cols - border_end) {
    dmap.setTo(-1);
    return false;
  }
  setBorder<char>(dmap, border_start, border_end, -1);
  return true;
}

}  // namespace detail

/// @brief Precise Non-Maximum Suppression (NMS) template.
/// Implements high-precision non-maximum suppression using interpolation for sub-pixel
/// accuracy. Supports multiple direction mapping schemes and interpolation methods.
/// @tparam GT Gradient data type (float, double)
/// @tparam MT Magnitude data type (float, double, uchar, etc.)
/// @tparam SQR Whether magnitude is squared (if true, magnitude will be square-rooted)
/// @tparam DT Floating-point calculation type (default: float)
/// @tparam EM Direction encoder (EMap8 or EMap4)
/// @tparam Interpolate Interpolation method (LinearInterpolator, etc.)
/// @tparam P Polar/Cartesian converter
/// @note A border below 1 acts as 1. A border that covers the image leaves every pixel of the direction
/// map at -1, with no seeds and a maximum of 0.
template <class GT,
          class MT,
          bool SQR,
          class DT = float,
          template <class> class EM = EMap8,
          template <class, class> class Interpolate = LinearInterpolator,
          template <class, class> class P = Polar>
struct PreciseNMS {
  static constexpr int NUM_DIR = EM<DT>::NUM_DIR;  ///< @brief NUM_DIR of the direction encoder EM.

  /// @brief Apply NMS using gradient component maps and magnitude.
  /// @param gx Gradient in x direction
  /// @param gy Gradient in y direction
  /// @param mag Edge magnitude map
  /// @param low Lower threshold value
  /// @param high Upper threshold value
  /// @param seeds Output vector of edgel indices passing the threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Border width to exclude from processing
  /// @return Maximum magnitude value found
  static MT process(const cv::Mat& gx,
                    const cv::Mat& gy,
                    const cv::Mat& mag,
                    MT low,
                    MT high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    cv::Mat magf, gxf, gyf;
    if (static_cast<int>(cv::DataType<MT>::type) == static_cast<int>(cv::DataType<DT>::type))
      magf = mag;
    else {
      mag.convertTo(magf, cv::DataType<DT>::type);
    }

    if (SQR) {
      cv::sqrt(magf, magf);
    }

    if (static_cast<int>(cv::DataType<GT>::type) == static_cast<int>(cv::DataType<DT>::type)) {
      cv::divide(gx, magf, gxf);
      cv::divide(gy, magf, gyf);
    } else {
      gx.convertTo(gxf, cv::DataType<DT>::type);
      gy.convertTo(gyf, cv::DataType<DT>::type);

      cv::divide(gxf, magf, gxf);
      cv::divide(gyf, magf, gyf);
    }

    return processf(gxf, gyf, mag, low, high, seeds, dmap, border);
  }

  /// @brief Apply NMS using gradient components and per-pixel magnitude thresholds.
  /// Performs NMS with spatially-varying thresholds for adaptive edge detection.
  /// @param gx Gradient in x direction
  /// @param gy Gradient in y direction
  /// @param mag Edge magnitude map
  /// @param low Per-pixel lower threshold map
  /// @param high Per-pixel upper threshold map
  /// @param seeds Output vector of edgel indices passing the threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Border width to exclude from processing
  /// @return Maximum magnitude value found
  static MT process(const cv::Mat& gx,
                    const cv::Mat& gy,
                    const cv::Mat& mag,
                    const cv::Mat& low,
                    const cv::Mat& high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    cv::Mat magf, gxf, gyf;
    if (cv::DataType<MT>::type == cv::DataType<DT>::type)
      magf = mag;
    else {
      mag.convertTo(magf, cv::DataType<DT>::type);
    }

    if (SQR) {
      cv::sqrt(magf, magf);
    }

    if (cv::DataType<GT>::type == cv::DataType<DT>::type) {
      cv::divide(gx, magf, gxf);
      cv::divide(gy, magf, gyf);
    } else {
      gx.convertTo(gxf, cv::DataType<DT>::type);
      gy.convertTo(gyf, cv::DataType<DT>::type);

      cv::divide(gxf, magf, gxf);
      cv::divide(gyf, magf, gyf);
    }

    return processf(gxf, gyf, mag, low, high, seeds, dmap, border);
  }

  /// @brief Apply NMS using a direction map and magnitude.
  /// Uses pre-computed direction map instead of computing from gradients.
  /// @param dir Pre-computed direction map
  /// @param mag Edge magnitude map
  /// @param low Lower threshold value
  /// @param high Upper threshold value
  /// @param r_low Range minimum for direction values
  /// @param r_high Range maximum for direction values
  /// @param seeds Output vector of edgel indices passing the threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Border width to exclude from processing
  /// @return Maximum magnitude value found
  static MT process(const cv::Mat& dir,
                    const cv::Mat& mag,
                    MT low,
                    MT high,
                    DT r_low,
                    DT r_high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    static DT pi2 = static_cast<DT>(2 * CV_PI), epsilon = static_cast<DT>(0.01);
    DT r_size = r_high - r_low;
    cv::Mat dirf = dir, gxf, gyf;
    if (r_size > pi2 + epsilon || r_size < pi2 - epsilon) {
      dirf = dir * (pi2 / r_size);
    }

    P<DT, DT>::polar2Cart(dirf, gxf, gyf);
    return processf(gxf, gyf, mag, low, high, seeds, dmap, border);
  }

  /// @brief Apply NMS using a direction map and per-pixel thresholds.
  ///
  /// The angles are scaled to radians if the range is not 2 pi wide, so only the width of the range matters.
  ///
  /// @param dir Direction angle of the gradient per pixel
  /// @param mag Edge magnitude map
  /// @param low Per-pixel lower threshold map
  /// @param high Per-pixel upper threshold map
  /// @param r_low Lower end of the direction range
  /// @param r_high Upper end of the direction range
  /// @param seeds Output vector of edgel indices above the upper threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Border width to exclude from processing
  /// @return Maximum magnitude value found
  static MT process(const cv::Mat& dir,
                    const cv::Mat& mag,
                    const cv::Mat& low,
                    const cv::Mat& high,
                    DT r_low,
                    DT r_high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    static DT pi2 = static_cast<DT>(2 * CV_PI), epsilon = static_cast<DT>(0.01);
    DT r_size = r_high - r_low;
    cv::Mat dirf = dir, gxf, gyf;
    if (r_size > pi2 + epsilon || r_size < pi2 - epsilon) {
      dirf = dir * (pi2 / r_size);
    }

    P<DT, DT>::polar2Cart(dirf, gxf, gyf);
    return processf(gxf, gyf, mag, low, high, seeds, dmap, border);
  }

  /// @brief Get the name identifier for this NMS method.
  /// @return String composed of "PreciseNMS" + direction encoder type (e.g., "PreciseNMS8")
  static inline std::string name() { return std::string("PreciseNMS") + EM<DT>::type(); }

  /// @brief Internal processing function using normalized gradients.
  /// Performs the actual NMS logic after gradient normalization and conversion.
  /// @param gx Normalized gradient in x direction
  /// @param gy Normalized gradient in y direction
  /// @param mag Edge magnitude map
  /// @param low Lower threshold value
  /// @param high Upper threshold value
  /// @param seeds Output vector of edgel indices passing the threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Border width to exclude from processing
  /// @return Maximum magnitude value found
  static MT processf(const cv::Mat& gx,
                     const cv::Mat& gy,
                     const cv::Mat& mag,
                     MT low,
                     MT high,
                     IndexVector& seeds,
                     cv::Mat& dmap,
                     int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8S);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    int borderStart = std::max(Interpolate<DT, MT>::BorderStart + 1, border),
        borderEnd = std::max(Interpolate<DT, MT>::BorderEnd + 1, border);
    if (!detail::set_nms_border(dmap, borderStart, borderEnd)) return 0;

    if (low > high) std::swap(high, low);

    const MT* pmag = mag.ptr<MT>();
    const DT* pgx = gx.ptr<DT>();
    const DT* pgy = gy.ptr<DT>();
    char* pdmap = dmap.template ptr<char>();
    MT mag_max = 0;

    int last_row = mag.rows - borderEnd, idx, r_end;
    for (int r = borderStart; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - borderEnd);
      idx += borderStart;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > low) {
          DT xs = pgx[idx];
          DT ys = pgy[idx];

          int x = idx % mag.cols;
          int y = idx / mag.cols;

          if (static_cast<DT>(m) > Interpolate<DT, MT>::getNB(mag, static_cast<DT>(x) - xs, static_cast<DT>(y) - ys) &&
              static_cast<DT>(m) >= Interpolate<DT, MT>::getNB(mag, static_cast<DT>(x) + xs, static_cast<DT>(y) + ys)) {
            if (m > high) addSeed(seeds, idx);

            EM<DT>::map(pdmap[idx], xs, ys);
          }
        }
      }
    }
    return mag_max;
  }

  /// @brief Suppress non-maxima with normalized gradients and per-pixel thresholds.
  ///
  /// Unlike the overload with scalar thresholds, which skips the larger of the interpolator's border and border, this
  /// one skips the sum of the two, and it does not swap the thresholds.
  ///
  /// @param gx Normalized gradient in x direction, type DT
  /// @param gy Normalized gradient in y direction, type DT
  /// @param mag Edge magnitude map
  /// @param low Per-pixel lower threshold map
  /// @param high Per-pixel upper threshold map
  /// @param seeds Output vector of edgel indices above the upper threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Border width to exclude from processing
  /// @return Maximum magnitude value found
  static MT processf(const cv::Mat& gx,
                     const cv::Mat& gy,
                     const cv::Mat& mag,
                     const cv::Mat& low,
                     const cv::Mat& high,
                     IndexVector& seeds,
                     cv::Mat& dmap,
                     int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8S);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    int borderStart = Interpolate<DT, MT>::BorderStart + border, borderEnd = Interpolate<DT, MT>::BorderEnd + border;
    if (!detail::set_nms_border(dmap, borderStart, borderEnd)) return 0;

    const MT* pmag = mag.ptr<MT>();
    const MT* plow = low.ptr<MT>();
    const MT* phigh = high.ptr<MT>();
    const DT* pgx = gx.ptr<DT>();
    const DT* pgy = gy.ptr<DT>();
    char* pdmap = dmap.template ptr<char>();
    MT mag_max = 0;

    int last_row = mag.rows - borderEnd, idx, r_end;
    for (int r = borderStart; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - borderEnd);
      idx += borderStart;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > plow[idx]) {
          DT xs = pgx[idx];
          DT ys = pgy[idx];

          size_t x = static_cast<size_t>(idx) % static_cast<size_t>(mag.cols);
          size_t y = static_cast<size_t>(idx) / static_cast<size_t>(mag.cols);

          if (m > Interpolate<DT, MT>::getNB(mag, static_cast<DT>(x) - xs, static_cast<DT>(y) - ys) &&
              m >= Interpolate<DT, MT>::getNB(mag, static_cast<DT>(x) + xs, static_cast<DT>(y) + ys)) {
            if (m > phigh[idx]) addSeed(seeds, idx);

            EM<DT>::map(pdmap[idx], xs, ys);
          }
        }
      }
    }
    return mag_max;
  }
};

/// @brief Fast 8-direction non-maximum suppression.
/// Performs NMS using integer approximation of gradient orientations
/// quantized to 8 directions for high performance.
/// @tparam GT Gradient element type
/// @tparam MT Magnitude element type
/// @tparam DT Direction/floating-point type (default: float)
/// @note A border below 1 acts as 1. A border that covers the image leaves every pixel of the direction
/// map at -1, with no seeds and a maximum of 0.
template <class GT, class MT, class DT = float>
struct FastNMS8 {
  static constexpr int NUM_DIR = 8;  ///< @brief Number of directions in the direction map.
  /// @brief Suppress non-maxima, with the gradient given by its x and y components.
  ///
  /// The gradient of each pixel above the lower threshold picks the two neighbors it is compared with: in its row, in
  /// its column or on a diagonal. A maximum gets a direction from 0 to 7 in dmap, every other pixel -1, and a maximum
  /// above the upper threshold becomes a seed. Scalar thresholds are swapped if low is the larger one; per-pixel
  /// thresholds are used as they are.
  ///
  /// @param gx Gradient in x direction, continuous, type GT
  /// @param gy Gradient in y direction, continuous, type GT
  /// @param mag Magnitude map, continuous, type MT
  /// @param low Lower threshold, one value or a map of type MT
  /// @param high Upper threshold, one value or a map of type MT
  /// @param seeds Output indices of the maxima above the upper threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Width of the border that is skipped
  /// @return Largest magnitude inside the border, 0 if the border covers the image
  /// @{
  static MT process(const cv::Mat& gx,
                    const cv::Mat& gy,
                    const cv::Mat& mag,
                    MT low,
                    MT high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8S);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    if (!detail::set_nms_border(dmap, border, border)) return 0;

    if (low > high) std::swap(high, low);

    const MT* pmag = mag.ptr<MT>();
    const GT* pgx = gx.ptr<GT>();
    const GT* pgy = gy.ptr<GT>();
    char* pdmap = dmap.template ptr<char>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > low) {
          MT xs = static_cast<MT>(pgx[idx]);
          MT ys = static_cast<MT>(pgy[idx]);
          const detail::GradientSector sector = detail::gradient_sector(xs, ys);

          if (sector == detail::GradientSector::kHorizontal)  // |
          {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = (xs < 0) ? 6 : 2;
              if (m > high) addSeed(seeds, idx);
            }
          } else if (sector == detail::GradientSector::kVertical)  // -
          {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = (ys < 0) ? 0 : 4;
              if (m > high) addSeed(seeds, idx);
            }
          } else {  // \ or /
            // int s = (xs ^ ys) < 0 ? -1 : 1;
            int s = neg_sign(xs, ys) ? -1 : 1;
            if (detail::is_diagonal_maximum(m, pmag[idx - mag.cols - s], pmag[idx + mag.cols + s], pgx[idx],
                                            pgy[idx])) {
              pdmap[idx] = (s > 0 ? (xs < 0 ? 7 : 3) : (xs < 0 ? 5 : 1));
              if (m > high) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }

  static MT process(const cv::Mat& gx,
                    const cv::Mat& gy,
                    const cv::Mat& mag,
                    const cv::Mat& low,
                    const cv::Mat& high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8S);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    if (!detail::set_nms_border(dmap, border, border)) return 0;

    const MT* pmag = mag.ptr<MT>();
    const MT* plow = low.ptr<MT>();
    const MT* phigh = high.ptr<MT>();
    const GT* pgx = gx.ptr<GT>();
    const GT* pgy = gy.ptr<GT>();
    char* pdmap = dmap.template ptr<char>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > plow[idx]) {
          MT high_val = phigh[idx];
          MT xs = static_cast<MT>(pgx[idx]);
          MT ys = static_cast<MT>(pgy[idx]);
          const detail::GradientSector sector = detail::gradient_sector(xs, ys);

          if (sector == detail::GradientSector::kHorizontal)  // |
          {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = (xs < 0) ? 6 : 2;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else if (sector == detail::GradientSector::kVertical)  // -
          {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = (ys < 0) ? 0 : 4;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else {  // \ or /
            // int s = (xs ^ ys) < 0 ? -1 : 1;
            int s = neg_sign(xs, ys) ? -1 : 1;
            if (detail::is_diagonal_maximum(m, pmag[idx - mag.cols - s], pmag[idx + mag.cols + s], pgx[idx],
                                            pgy[idx])) {
              pdmap[idx] = (s > 0 ? (xs < 0 ? 7 : 3) : (xs < 0 ? 5 : 1));
              if (m > high_val) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }
  /// @}

  /// @brief Suppress non-maxima, with the gradient given by its direction angle.
  ///
  /// The angle picks the two neighbors a pixel is compared with, in steps of an eighth of the range. A negative r_low
  /// reads the angles as centered on 0, such as [-pi, pi]; otherwise they count from 0, such as [0, 2 pi] or
  /// [0, 360]. A pixel on a diagonal has to exceed both neighbors. A maximum gets a direction from 0 to 7 in dmap,
  /// every other pixel -1. Scalar thresholds are swapped if low is the larger one.
  ///
  /// @param dir Direction angle of the gradient per pixel, continuous, type DT
  /// @param mag Magnitude map, continuous, type MT
  /// @param low Lower threshold, one value or a map of type MT
  /// @param high Upper threshold, one value or a map of type MT
  /// @param r_low Lower end of the direction range
  /// @param r_high Upper end of the direction range
  /// @param seeds Output indices of the maxima above the upper threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Width of the border that is skipped
  /// @return Largest magnitude inside the border, 0 if the border covers the image
  /// @{
  static MT process(const cv::Mat& dir,
                    const cv::Mat& mag,
                    MT low,
                    MT high,
                    DT r_low,
                    DT r_high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8SC1);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    if (!detail::set_nms_border(dmap, border, border)) return 0;

    if (low > high) std::swap(high, low);

    if (r_low > r_high) std::swap(r_high, r_low);

    DT r_size = r_high - r_low;
    if (r_low < 0)
      return processRotHalf(dir, mag, low, high, r_size, dmap.template ptr<char>(), seeds, border);
    else
      return processRotFull(dir, mag, low, high, r_size, dmap.template ptr<char>(), seeds, border);
  }

  static MT process(const cv::Mat& dir,
                    const cv::Mat& mag,
                    const cv::Mat& low,
                    const cv::Mat& high,
                    DT r_low,
                    DT r_high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8SC1);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    if (!detail::set_nms_border(dmap, border, border)) return 0;

    if (r_low > r_high) std::swap(r_high, r_low);

    DT r_size = r_high - r_low;
    if (r_low < 0)
      return processRotHalf(dir, mag, low, high, r_size, dmap.template ptr<char>(), seeds, border);
    else
      return processRotFull(dir, mag, low, high, r_size, dmap.template ptr<char>(), seeds, border);
  }
  /// @}

  /// @brief Get the name of this implementation.
  ///
  /// @return "FastNMS8"
  static inline const char* name() { return "FastNMS8"; }

 private:
  /// @brief Process NMS with direction angles in full range [r_low, r_high].
  /// Quantizes direction angles into 8 discrete directions and performs fast NMS
  /// using discrete comparison operations instead of interpolation.
  /// @param dir Direction angle map
  /// @param mag Magnitude map
  /// @param low Lower magnitude threshold
  /// @param high Upper magnitude threshold
  /// @param r_size Size of the direction range
  /// @param pdmap Output direction map pointer
  /// @param seeds Output seed vector
  /// @param border Border width to exclude
  /// @return Maximum magnitude found in processed region
  static MT processRotFull(
      const cv::Mat& dir, const cv::Mat& mag, MT low, MT high, DT r_size, char* pdmap, IndexVector& seeds, int border) {
    const DT step = r_size / 8;
    const DT border1 = step / 2;
    const DT border2 = step / 2 + step;
    const DT border3 = step / 2 + 2 * step;
    const DT border4 = step / 2 + 3 * step;
    const DT r2 = r_size / 2;

    const MT* pmag = mag.ptr<MT>();
    const DT* pdir = dir.ptr<DT>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > low) {
          DT d = pdir[idx];
          if (d > r2) d = d - r_size;
          DT ad = std::abs(d);

          if (ad < border1) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high) addSeed(seeds, idx);
            }
          } else if (ad >= border4) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 6;
              if (m > high) addSeed(seeds, idx);
            }
          } else if (ad < border3 && ad >= border2) {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = (ad == d ? 4 : 0);
              if (m > high) addSeed(seeds, idx);
            }
          } else {
            int s = d > 0 ? (ad < border2 ? 1 : -1) : (ad < border2 ? -1 : 1);
            if (m > pmag[idx - mag.cols - s] && m > pmag[idx + mag.cols + s]) {
              pdmap[idx] = (d > 0 ? (ad < border2 ? 3 : 5) : (ad < border2 ? 1 : 7));
              if (m > high) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }

  static MT processRotFull(const cv::Mat& dir,
                           const cv::Mat& mag,
                           const cv::Mat& low,
                           const cv::Mat& high,
                           DT r_size,
                           char* pdmap,
                           IndexVector& seeds,
                           int border) {
    const DT step = r_size / 8;
    const DT border1 = step / 2;
    const DT border2 = step / 2 + step;
    const DT border3 = step / 2 + 2 * step;
    const DT border4 = step / 2 + 3 * step;
    const DT r2 = r_size / 2;

    const MT* pmag = mag.ptr<MT>();
    const MT* plow = low.ptr<MT>();
    const MT* phigh = high.ptr<MT>();
    const DT* pdir = dir.ptr<DT>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > plow[idx]) {
          MT high_val = phigh[idx];
          DT d = pdir[idx];
          if (d > r2) d = d - r_size;
          DT ad = std::abs(d);

          if (ad < border1) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else if (ad >= border4) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 6;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else if (ad < border3 && ad >= border2) {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = (ad == d ? 4 : 0);
              if (m > high_val) addSeed(seeds, idx);
            }
          } else {
            int s = d > 0 ? (ad < border2 ? 1 : -1) : (ad < border2 ? -1 : 1);
            if (m > pmag[idx - mag.cols - s] && m > pmag[idx + mag.cols + s]) {
              pdmap[idx] = (d > 0 ? (ad < border2 ? 3 : 5) : (ad < border2 ? 1 : 7));
              if (m > high_val) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }

  static MT processRotHalf(
      const cv::Mat& dir, const cv::Mat& mag, MT low, MT high, DT r_size, char* pdmap, IndexVector& seeds, int border) {
    const DT step = r_size / 8;
    const DT border1 = step / 2;
    const DT border2 = step / 2 + step;
    const DT border3 = step / 2 + 2 * step;
    const DT border4 = step / 2 + 3 * step;

    const MT* pmag = mag.ptr<MT>();
    const DT* pdir = dir.ptr<DT>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > low) {
          DT d = pdir[idx];
          DT ad = std::abs(d);

          if (ad < border1) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high) addSeed(seeds, idx);
            }
          } else if (ad >= border4) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 6;
              if (m > high) addSeed(seeds, idx);
            }
          } else if (ad < border3 && ad >= border2) {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = (ad == d ? 4 : 0);
              if (m > high) addSeed(seeds, idx);
            }
          } else {
            int s = d > 0 ? (ad < border2 ? 1 : -1) : (ad < border2 ? -1 : 1);
            if (m > pmag[idx - mag.cols - s] && m > pmag[idx + mag.cols + s]) {
              pdmap[idx] = (d > 0 ? (ad < border2 ? 3 : 5) : (ad < border2 ? 1 : 7));
              if (m > high) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }

  static MT processRotHalf(const cv::Mat& dir,
                           const cv::Mat& mag,
                           const cv::Mat& low,
                           const cv::Mat& high,
                           DT r_size,
                           char* pdmap,
                           IndexVector& seeds,
                           int border) {
    const DT step = r_size / 8;
    const DT border1 = step / 2;
    const DT border2 = step / 2 + step;
    const DT border3 = step / 2 + 2 * step;
    const DT border4 = step / 2 + 3 * step;

    const MT* pmag = mag.ptr<MT>();
    const MT* plow = low.ptr<MT>();
    const MT* phigh = high.ptr<MT>();
    const DT* pdir = dir.ptr<DT>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > plow[idx]) {
          MT high_val = phigh[idx];
          DT d = pdir[idx];
          DT ad = std::abs(d);

          if (ad < border1) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else if (ad >= border4) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 6;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else if (ad < border3 && ad >= border2) {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = (ad == d ? 4 : 0);
              if (m > high_val) addSeed(seeds, idx);
            }
          } else {
            int s = d > 0 ? (ad < border2 ? 1 : -1) : (ad < border2 ? -1 : 1);
            if (m > pmag[idx - mag.cols - s] && m > pmag[idx + mag.cols + s]) {
              pdmap[idx] = (d > 0 ? (ad < border2 ? 3 : 5) : (ad < border2 ? 1 : 7));
              if (m > high_val) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }
};

/// @brief Fast 4-direction non-maximum suppression.
/// Performs NMS using integer approximation of gradient orientations
/// quantized to 4 directions for high performance.
/// @tparam GT Gradient element type
/// @tparam MT Magnitude element type
/// @tparam DT Direction/floating-point type (default: float)
/// @note A border below 1 acts as 1. A border that covers the image leaves every pixel of the direction
/// map at -1, with no seeds and a maximum of 0.
template <class GT, class MT, class DT = float>
struct FastNMS4 {
  static constexpr int NUM_DIR = 4;  ///< @brief Number of directions in the direction map.
  /// @brief Suppress non-maxima, with the gradient given by its x and y components.
  ///
  /// The gradient of each pixel above the lower threshold picks the two neighbors it is compared with: in its row, in
  /// its column or on a diagonal. A maximum gets a direction from 0 to 3 in dmap, every other pixel -1, and a maximum
  /// above the upper threshold becomes a seed. Scalar thresholds are swapped if low is the larger one; per-pixel
  /// thresholds are used as they are.
  ///
  /// @param gx Gradient in x direction, continuous, type GT
  /// @param gy Gradient in y direction, continuous, type GT
  /// @param mag Magnitude map, continuous, type MT
  /// @param low Lower threshold, one value or a map of type MT
  /// @param high Upper threshold, one value or a map of type MT
  /// @param seeds Output indices of the maxima above the upper threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Width of the border that is skipped
  /// @return Largest magnitude inside the border, 0 if the border covers the image
  /// @{
  static MT process(const cv::Mat& gx,
                    const cv::Mat& gy,
                    const cv::Mat& mag,
                    MT low,
                    MT high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8SC1);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    if (!detail::set_nms_border(dmap, border, border)) return 0;

    if (low > high) std::swap(high, low);

    const MT* pmag = mag.ptr<MT>();
    const GT* pgx = gx.ptr<GT>();
    const GT* pgy = gy.ptr<GT>();
    char* pdmap = dmap.template ptr<char>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > low) {
          MT xs = static_cast<MT>(pgx[idx]);
          MT ys = static_cast<MT>(pgy[idx]);
          const detail::GradientSector sector = detail::gradient_sector(xs, ys);

          if (sector == detail::GradientSector::kHorizontal)  // |
          {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high) addSeed(seeds, idx);
            }
          } else if (sector == detail::GradientSector::kVertical)  // -
          {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = 0;
              if (m > high) addSeed(seeds, idx);
            }
          } else {  // \ or /
            // int s = (xs ^ ys) < 0 ? -1 : 1;
            int s = neg_sign(xs, ys) ? -1 : 1;
            if (detail::is_diagonal_maximum(m, pmag[idx - mag.cols - s], pmag[idx + mag.cols + s], pgx[idx],
                                            pgy[idx])) {
              pdmap[idx] = static_cast<char>(s > 0 ? 3 : 1);
              if (m > high) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }

  static MT process(const cv::Mat& gx,
                    const cv::Mat& gy,
                    const cv::Mat& mag,
                    const cv::Mat& low,
                    const cv::Mat& high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8SC1);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    if (!detail::set_nms_border(dmap, border, border)) return 0;

    const MT* pmag = mag.ptr<MT>();
    const MT* plow = low.ptr<MT>();
    const MT* phigh = high.ptr<MT>();
    const GT* pgx = gx.ptr<GT>();
    const GT* pgy = gy.ptr<GT>();
    char* pdmap = dmap.template ptr<char>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > plow[idx]) {
          MT high_val = phigh[idx];
          MT xs = static_cast<MT>(pgx[idx]);
          MT ys = static_cast<MT>(pgy[idx]);
          const detail::GradientSector sector = detail::gradient_sector(xs, ys);

          if (sector == detail::GradientSector::kHorizontal)  // |
          {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else if (sector == detail::GradientSector::kVertical)  // -
          {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = 0;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else {  // \ or /
            // int s = (xs ^ ys) < 0 ? -1 : 1;
            int s = neg_sign(xs, ys) ? -1 : 1;
            if (detail::is_diagonal_maximum(m, pmag[idx - mag.cols - s], pmag[idx + mag.cols + s], pgx[idx],
                                            pgy[idx])) {
              pdmap[idx] = static_cast<char>(s > 0 ? 3 : 1);
              if (m > high_val) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }
  /// @}

  /// @brief Suppress non-maxima, with the gradient given by its direction angle.
  ///
  /// The angle picks the two neighbors a pixel is compared with, in steps of an eighth of the range. A negative r_low
  /// reads the angles as centered on 0, such as [-pi, pi]; otherwise they count from 0, such as [0, 2 pi] or
  /// [0, 360]. A pixel on a diagonal has to exceed both neighbors. A maximum gets a direction from 0 to 3 in dmap,
  /// every other pixel -1. Scalar thresholds are swapped if low is the larger one.
  ///
  /// @param dir Direction angle of the gradient per pixel, continuous, type DT
  /// @param mag Magnitude map, continuous, type MT
  /// @param low Lower threshold, one value or a map of type MT
  /// @param high Upper threshold, one value or a map of type MT
  /// @param r_low Lower end of the direction range
  /// @param r_high Upper end of the direction range
  /// @param seeds Output indices of the maxima above the upper threshold
  /// @param dmap Output direction map (CV_8S)
  /// @param border Width of the border that is skipped
  /// @return Largest magnitude inside the border, 0 if the border covers the image
  /// @{
  static MT process(const cv::Mat& dir,
                    const cv::Mat& mag,
                    MT low,
                    MT high,
                    DT r_low,
                    DT r_high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8SC1);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    if (!detail::set_nms_border(dmap, border, border)) return 0;

    if (low > high) std::swap(high, low);

    if (r_low > r_high) std::swap(r_high, r_low);

    DT r_size = r_high - r_low;
    if (r_low < 0)
      return processRotHalf(dir, mag, low, high, r_size, dmap.template ptr<char>(), seeds, border);
    else
      return processRotFull(dir, mag, low, high, r_size, dmap.template ptr<char>(), seeds, border);
  }

  static MT process(const cv::Mat& dir,
                    const cv::Mat& mag,
                    const cv::Mat& low,
                    const cv::Mat& high,
                    DT r_low,
                    DT r_high,
                    IndexVector& seeds,
                    cv::Mat& dmap,
                    int border = 1) {
    seeds.clear();
    seeds.reserve(static_cast<IndexVector::size_type>(mag.total() / 3));
    dmap.create(mag.rows, mag.cols, CV_8SC1);
    border = detail::bounded_nms_border(border, mag.rows, mag.cols);
    if (!detail::set_nms_border(dmap, border, border)) return 0;

    if (r_low > r_high) std::swap(r_high, r_low);

    DT r_size = r_high - r_low;
    if (r_low < 0)
      return processRotHalf(dir, mag, low, high, r_size, dmap.template ptr<char>(), seeds, border);
    else
      return processRotFull(dir, mag, low, high, r_size, dmap.template ptr<char>(), seeds, border);
  }
  /// @}

  /// @brief Get the name of this implementation.
  ///
  /// @return "FastNMS4"
  static inline const char* name() { return "FastNMS4"; }

 private:
  static MT processRotFull(
      const cv::Mat& dir, const cv::Mat& mag, MT low, MT high, DT r_size, char* pdmap, IndexVector& seeds, int border) {
    const DT step = r_size / 8;
    const DT border1 = step / 2;
    const DT border2 = step / 2 + step;
    const DT border3 = step / 2 + 2 * step;
    const DT border4 = step / 2 + 3 * step;
    const DT r2 = r_size / 2;

    const MT* pmag = mag.ptr<MT>();
    const DT* pdir = dir.ptr<DT>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > low) {
          DT d = pdir[idx];
          if (d > r2) d = d - r_size;
          DT ad = std::abs(d);

          if (ad < border1 || ad >= border4) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high) addSeed(seeds, idx);
            }
          } else if (ad < border3 && ad >= border2) {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = 0;
              if (m > high) addSeed(seeds, idx);
            }
          } else {
            int s = d > 0 ? (ad < border2 ? 1 : -1) : (ad < border2 ? -1 : 1);
            if (m > pmag[idx - mag.cols - s] && m > pmag[idx + mag.cols + s]) {
              pdmap[idx] = (d > 0 ? (ad < border2 ? 3 : 1) : (ad < border2 ? 1 : 3));
              if (m > high) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }

  static MT processRotFull(const cv::Mat& dir,
                           const cv::Mat& mag,
                           const cv::Mat& low,
                           const cv::Mat& high,
                           DT r_size,
                           char* pdmap,
                           IndexVector& seeds,
                           int border) {
    const DT step = r_size / 8;
    const DT border1 = step / 2;
    const DT border2 = step / 2 + step;
    const DT border3 = step / 2 + 2 * step;
    const DT border4 = step / 2 + 3 * step;
    const DT r2 = r_size / 2;

    const MT* pmag = mag.ptr<MT>();
    const MT* plow = low.ptr<MT>();
    const MT* phigh = high.ptr<MT>();
    const DT* pdir = dir.ptr<DT>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > plow[idx]) {
          MT high_val = phigh[idx];
          DT d = pdir[idx];
          if (d > r2) d = d - r_size;
          DT ad = std::abs(d);

          if (ad < border1 || ad >= border4) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else if (ad < border3 && ad >= border2) {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = 0;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else {
            int s = d > 0 ? (ad < border2 ? 1 : -1) : (ad < border2 ? -1 : 1);
            if (m > pmag[idx - mag.cols - s] && m > pmag[idx + mag.cols + s]) {
              pdmap[idx] = (d > 0 ? (ad < border2 ? 3 : 1) : (ad < border2 ? 1 : 3));
              if (m > high_val) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }

  static MT processRotHalf(
      const cv::Mat& dir, const cv::Mat& mag, MT low, MT high, DT r_size, char* pdmap, IndexVector& seeds, int border) {
    const DT step = r_size / 8;
    const DT border1 = step / 2;
    const DT border2 = step / 2 + step;
    const DT border3 = step / 2 + 2 * step;
    const DT border4 = step / 2 + 3 * step;

    const MT* pmag = mag.ptr<MT>();
    const DT* pdir = dir.ptr<DT>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > low) {
          DT d = pdir[idx];
          DT ad = std::abs(d);

          if (ad < border1 || ad >= border4) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high) addSeed(seeds, idx);
            }
          } else if (ad < border3 && ad >= border2) {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = 0;
              if (m > high) addSeed(seeds, idx);
            }
          } else {
            int s = d > 0 ? (ad < border2 ? 1 : -1) : (ad < border2 ? -1 : 1);
            if (m > pmag[idx - mag.cols - s] && m > pmag[idx + mag.cols + s]) {
              pdmap[idx] = (d > 0 ? (ad < border2 ? 3 : 1) : (ad < border2 ? 1 : 3));
              if (m > high) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }

  static MT processRotHalf(const cv::Mat& dir,
                           const cv::Mat& mag,
                           const cv::Mat& low,
                           const cv::Mat& high,
                           DT r_size,
                           char* pdmap,
                           IndexVector& seeds,
                           int border) {
    const DT step = r_size / 8;
    const DT border1 = step / 2;
    const DT border2 = step / 2 + step;
    const DT border3 = step / 2 + 2 * step;
    const DT border4 = step / 2 + 3 * step;

    const MT* pmag = mag.ptr<MT>();
    const MT* plow = low.ptr<MT>();
    const MT* phigh = high.ptr<MT>();
    const DT* pdir = dir.ptr<DT>();
    MT mag_max = 0;

    int last_row = mag.rows - border, idx, r_end;
    for (int r = border; r != last_row; ++r) {
      idx = r * mag.cols;
      r_end = idx + (mag.cols - border);
      idx += border;

      for (; idx < r_end; ++idx) {
        MT m = pmag[idx];
        mag_max = std::max(m, mag_max);
        pdmap[idx] = -1;

        if (m > plow[idx]) {
          MT high_val = phigh[idx];
          DT d = pdir[idx];
          DT ad = std::abs(d);

          if (ad < border1 || ad >= border4) {
            if (m > pmag[idx - 1] && m >= pmag[idx + 1]) {
              pdmap[idx] = 2;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else if (ad < border3 && ad >= border2) {
            if (m > pmag[idx - mag.cols] && m >= pmag[idx + mag.cols]) {
              pdmap[idx] = 0;
              if (m > high_val) addSeed(seeds, idx);
            }
          } else {
            int s = d > 0 ? (ad < border2 ? 1 : -1) : (ad < border2 ? -1 : 1);
            if (m > pmag[idx - mag.cols - s] && m > pmag[idx + mag.cols + s]) {
              pdmap[idx] = (d > 0 ? (ad < border2 ? 3 : 1) : (ad < border2 ? 1 : 3));
              if (m > high_val) addSeed(seeds, idx);
            }
          }
        }
      }
    }
    return mag_max;
  }
};

/// @brief High-level non-maximum suppression edge detector with hysteresis.
/// Wraps an NMS implementation (PreciseNMS, FastNMS8, FastNMS4) with threshold
/// management, direction map storage, and hysteresis support.
/// @tparam GT Gradient element type
/// @tparam MT Magnitude element type
/// @tparam DT Direction/floating-point type (default: float)
/// @tparam NMS NMS implementation (default: FastNMS8)
template <class GT, class MT, class DT = float, class NMS = FastNMS8<GT, MT, DT>>
class NonMaximaSuppression : public ValueManager {
  cv::Mat dmap_;       // direction map, storing direction 0-X for each value that is above lower
                       // threshold, else -1 (border values are set all to -1); be 4, 8
  IndexVector seeds_;  // indexes of values above higher threshold (border values not included)

  double th_low_, th_high_;
  MT mag_max_;
  int border_;

 public:
  /// @brief Gradient element type.
  typedef GT grad_type;
  /// @brief Magnitude element type.
  typedef MT mag_type;
  /// @brief Direction angle type.
  typedef DT dir_type;
  /// @brief NUM_DIR of the NMS implementation.
  static constexpr int NUM_DIR = NMS::NUM_DIR;

  /// @brief Construct the detector and register its parameters.
  ///
  /// @param low Lower threshold, a fraction of the magnitude range of the source passed to process()
  /// @param high Upper threshold, on the same scale
  /// @param border Width of the border that is skipped
  NonMaximaSuppression(double low = 0.004, double high = 0.012, int border = 1)
      : dmap_(), seeds_(), th_low_(low), th_high_(high), mag_max_(0), border_(border) {
    this->add("nms_th_low",
              std::bind(&NonMaximaSuppression<GT, MT, DT, NMS>::valueThresholdLow, this, std::placeholders::_1),
              "Lower threshold.");
    this->add("nms_th_high",
              std::bind(&NonMaximaSuppression<GT, MT, DT, NMS>::valueThresholdHigh, this, std::placeholders::_1),
              "Upper threshold.");
    this->add("nms_border", std::bind(&NonMaximaSuppression<GT, MT, DT, NMS>::valueBorder, this, std::placeholders::_1),
              "Border that is skipped for NMS.");
  }

  /// @brief Get or set the lower threshold via value interface.
  ///
  /// @param t Value object with the new threshold; Value::NAV() only reads
  /// @return The lower threshold, after the change if one was made
  Value valueThresholdLow(const Value& t = Value::NAV()) {
    if (t.type()) thresholdLow(t.getDouble());
    return th_low_;
  }

  /// @brief Get the lower threshold.
  ///
  /// @return Fraction of the magnitude range
  double thresholdLow() const { return th_low_; }

  /// @brief Set the lower threshold.
  ///
  /// @param t Fraction of the magnitude range
  void thresholdLow(double t) { th_low_ = t; }

  /// @brief Get or set the upper threshold via value interface.
  ///
  /// @param t Value object with the new threshold; Value::NAV() only reads
  /// @return The upper threshold, after the change if one was made
  Value valueThresholdHigh(const Value& t = Value::NAV()) {
    if (t.type()) thresholdHigh(t.getDouble());
    return th_high_;
  }

  /// @brief Get the upper threshold.
  ///
  /// @return Fraction of the magnitude range
  double thresholdHigh() const { return th_high_; }

  /// @brief Set the upper threshold.
  ///
  /// @param t Fraction of the magnitude range
  void thresholdHigh(double t) { th_high_ = t; }

  /// @brief Set both thresholds.
  ///
  /// @param low Lower threshold, a fraction of the magnitude range
  /// @param high Upper threshold, on the same scale
  void threshold(double low, double high) {
    th_low_ = low;
    th_high_ = high;
  }

  /// @brief Get or set the border width via value interface.
  ///
  /// @param b Value object with the new width; Value::NAV() only reads
  /// @return The border width, after the change if one was made
  Value valueBorder(const Value& b = Value::NAV()) {
    if (b.type()) border(b.getInt());
    return border_;
  }

  /// @brief Get the border width.
  ///
  /// @return Width of the border that is skipped
  int border() const { return border_; }

  /// @brief Set the border width.
  ///
  /// @param b Width of the border that is skipped; the NMS implementation raises it to its minimum
  void border(int b) { border_ = b; }

  /// @brief Get the largest magnitude of the last run.
  ///
  /// @return Largest magnitude inside the border
  MT magMax() const { return mag_max_; }


  /// @brief Get the direction map of the last run.
  ///
  /// @return Direction map (CV_8S), -1 where there is no edge
  inline const cv::Mat& directionMap() const { return dmap_; }

  /// @brief Get the seeds of the last run.
  ///
  /// @return Linear indices of the maxima above the upper threshold
  inline const IndexVector& seeds() const { return seeds_; }

  /// @brief Compute a gradient from an image and suppress its non-maxima.
  ///
  /// @tparam GRAD Gradient filter, default constructed
  /// @param img Input image
  /// @param force_dir Whether to use the direction map instead of the x and y components
  /// @return Largest magnitude inside the border
  /// @note Instantiating this overload does not compile: it passes four arguments to a process() that does not
  /// exist.
  template <class GRAD>
  inline MT process(const cv::Mat& img, bool force_dir) {
    GRAD grad;
    grad.process(img);
    return process(grad, th_low_, th_high_, force_dir);
  }

  /// @brief Suppress the non-maxima of a computed gradient, choosing how its direction is read.
  ///
  /// @tparam GRAD Gradient type with magnitude, component and direction accessors
  /// @param grad Processed gradient
  /// @param force_dir Whether to use the direction map instead of the x and y components
  /// @return Largest magnitude inside the border
  template <class GRAD>
  inline MT process(GRAD& grad, bool force_dir) {
    MT low = grad.magnitudeThreshold(th_low_);
    MT high = grad.magnitudeThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    if (force_dir) {
      typename GRAD::DirectionRange dr = grad.directionRange();
      return process(grad.direction(), grad.magnitude(), low, high, dr.lower, dr.upper);
    }
    return process(grad.gx(), grad.gy(), grad.magnitude(), low, high);
  }

  /// @brief Compute a gradient from an image and suppress its non-maxima.
  ///
  /// @tparam GRAD Gradient filter, default constructed
  /// @param img Input image
  /// @return Largest magnitude inside the border
  template <class GRAD>
  inline MT process(const cv::Mat& img) {
    GRAD grad;
    grad.process(img);
    return process(grad, th_low_, th_high_);
  }

  /// @brief Suppress the non-maxima of a computed gradient, using its x and y components.
  ///
  /// @tparam GRAD Gradient type
  /// @param grad Processed gradient
  /// @return Largest magnitude inside the border
  template <class GRAD>
  inline MT process(GRAD& grad) {
    MT low = grad.magnitudeThreshold(th_low_);
    MT high = grad.magnitudeThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    return process(grad.gx(), grad.gy(), grad.magnitude(), low, high);
  }

  /// @brief Suppress the non-maxima of a computed gradient with thresholds for this call only.
  ///
  /// @tparam GRAD Gradient type
  /// @param grad Processed gradient
  /// @param th_low Lower threshold, a fraction of the magnitude range
  /// @param th_high Upper threshold, on the same scale
  /// @return Largest magnitude inside the border
  template <class GRAD>
  inline MT process(GRAD& grad, double th_low, double th_high) {
    MT low = grad.magnitudeThreshold(th_low);
    MT high = grad.magnitudeThreshold(th_high);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    return process(grad.gx(), grad.gy(), grad.magnitude(), low, high);
  }

  /// @brief Suppress the non-maxima of a quadrature filter's even response, along the gradient of its odd responses.
  ///
  /// @tparam QUAD Quadrature filter type
  /// @param grad Processed quadrature filter
  /// @param th_low Lower threshold, a fraction of the even response range
  /// @param th_high Upper threshold, on the same scale
  /// @return Largest even response inside the border
  template <class QUAD>
  inline MT processQ(QUAD& grad, double th_low, double th_high) {
    MT low = grad.evenThreshold(th_low);
    MT high = grad.evenThreshold(th_high);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    return process(grad.oddx(), grad.oddy(), grad.even(), low, high);
  }

  /// @brief Suppress the non-maxima of a filter's local energy, along the gradient of its odd responses.
  ///
  /// @tparam ENERGY Filter type with energy and odd response accessors
  /// @param grad Processed filter
  /// @return Largest energy inside the border
  template <class ENERGY>
  inline MT processE(ENERGY& grad) {
    MT low = grad.energyThreshold(th_low_);
    MT high = grad.energyThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    return process(grad.oddx(), grad.oddy(), grad.energy(), low, high);
  }

  /// @brief Suppress the non-maxima of a phase congruency response, along the gradient of its odd responses.
  ///
  /// The stored thresholds are used as they are, converted to MT, not scaled by a response range.
  ///
  /// @tparam PC Phase congruency type
  /// @param grad Processed phase congruency
  /// @return Largest phase congruency value inside the border
  template <class PC>
  inline MT processPC(PC& grad) {
    MT low = th_low_;
    MT high = th_high_;

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    return process(grad.oddx(), grad.oddy(), grad.phaseCongruency(), low, high);
  }


  /// @brief Compute a gradient from an image and suppress its non-maxima.
  ///
  /// @tparam GRAD Gradient filter, default constructed
  /// @param img Input image
  /// @return Largest magnitude inside the border
  /// @note Unlike processD() with a computed gradient, this uses the x and y components, not the direction map.
  template <class GRAD>
  inline MT processD(const cv::Mat& img) {
    GRAD grad;
    grad.process(img);
    return process(grad, th_low_, th_high_);
  }

  /// @brief Suppress the non-maxima of a computed gradient, using its direction map.
  ///
  /// @tparam GRAD Gradient type with direction() and directionRange()
  /// @param grad Processed gradient
  /// @return Largest magnitude inside the border
  template <class GRAD>
  inline MT processD(GRAD& grad) {
    MT low = grad.magnitudeThreshold(th_low_);
    MT high = grad.magnitudeThreshold(th_high_);

    if (low < 0) low = 0;
    if (high < 0) high = 0;

    if (low > high) std::swap(low, high);

    typename GRAD::DirectionRange dr = grad.directionRange();
    return process(grad.direction(), grad.magnitude(), low, high, dr.lower, dr.upper);
  }

  /// @brief Suppress non-maxima, with the gradient given by its components and thresholds in magnitude units.
  ///
  /// Inputs that are not continuous are copied first.
  ///
  /// @param gx Gradient in x direction
  /// @param gy Gradient in y direction
  /// @param mag Magnitude map
  /// @param low Lower threshold
  /// @param high Upper threshold
  /// @return Largest magnitude inside the border
  inline MT process(const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& mag, MT low, MT high) {
    mag_max_ = NMS::process(gx.isContinuous() ? gx : gx.clone(), gy.isContinuous() ? gy : gy.clone(),
                            mag.isContinuous() ? mag : mag.clone(), low, high, seeds_, dmap_, border_);
    return mag_max_;
  }

  /// @brief Suppress non-maxima, with the gradient given by its direction and thresholds in magnitude units.
  ///
  /// Inputs that are not continuous are copied first.
  ///
  /// @param dir Direction angle per pixel
  /// @param mag Magnitude map
  /// @param low Lower threshold
  /// @param high Upper threshold
  /// @param r_low Lower end of the direction range
  /// @param r_high Upper end of the direction range
  /// @return Largest magnitude inside the border
  inline MT process(const cv::Mat& dir, const cv::Mat& mag, MT low, MT high, DT r_low, DT r_high) {
    mag_max_ = NMS::process(dir.isContinuous() ? dir : dir.clone(), mag.isContinuous() ? mag : mag.clone(), low, high,
                            r_low, r_high, seeds_, dmap_, border_);
    return mag_max_;
  }

  /// @brief Suppress non-maxima, with the gradient given by its components and a pair of thresholds per pixel.
  ///
  /// Inputs that are not continuous are copied first.
  ///
  /// @param gx Gradient in x direction
  /// @param gy Gradient in y direction
  /// @param mag Magnitude map
  /// @param low Lower threshold per pixel
  /// @param high Upper threshold per pixel
  /// @return Largest magnitude inside the border
  inline MT process(const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& mag, const cv::Mat& low, const cv::Mat& high) {
    mag_max_ = NMS::process(gx.isContinuous() ? gx : gx.clone(), gy.isContinuous() ? gy : gy.clone(),
                            mag.isContinuous() ? mag : mag.clone(), low.isContinuous() ? low : low.clone(),
                            high.isContinuous() ? high : high.clone(), seeds_, dmap_, border_);
    return mag_max_;
  }

  /// @brief Suppress non-maxima, with the gradient given by its direction and a pair of thresholds per pixel.
  ///
  /// Inputs that are not continuous are copied first.
  ///
  /// @param dir Direction angle per pixel
  /// @param mag Magnitude map
  /// @param low Lower threshold per pixel
  /// @param high Upper threshold per pixel
  /// @param r_low Lower end of the direction range
  /// @param r_high Upper end of the direction range
  /// @return Largest magnitude inside the border
  inline MT process(
      const cv::Mat& dir, const cv::Mat& mag, const cv::Mat& low, const cv::Mat& high, DT r_low, DT r_high) {
    mag_max_ = NMS::process(dir.isContinuous() ? dir : dir.clone(), mag.isContinuous() ? mag : mag.clone(),
                            low.isContinuous() ? low : low.clone(), high.isContinuous() ? high : high.clone(), r_low,
                            r_high, seeds_, dmap_, border_);
    return mag_max_;
  }

  /// @brief Compute hysteresis thresholding on edge map.
  /// @return Thresholded edge map
  cv::Mat hysteresis() const { return lsfm::hysteresis(dmap_, seeds_); }

  /// @brief Compute binary hysteresis thresholding on edge map.
  /// @param val Value to assign to edge pixels (default: 255)
  /// @return Binary edge map
  cv::Mat hysteresisBinary(uchar val = 255) const { return lsfm::hysteresis_binary(dmap_, seeds_, val); }

  /// @brief Get all edge pixels after hysteresis thresholding.
  /// @return Vector of edge pixel indices
  IndexVector hysteresis_edgels() const {
    IndexVector edgels = seeds_;
    lsfm::hysteresis_edgels(dmap_, edgels);
    return edgels;
  }

  /// @brief Get the name of this NMS operator.
  /// @return Name string
  inline std::string name() const { return NMS::name(); }
};
}  // namespace lsfm
