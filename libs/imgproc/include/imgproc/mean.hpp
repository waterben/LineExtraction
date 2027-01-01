//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file mean.hpp
/// @brief Compute mean value along a line segment with sub-pixel interpolation.

#pragma once

#include <geometry/line.hpp>
#include <imgproc/interpolate.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace lsfm {

namespace detail {

/// @brief Positions along one axis of an image that an interpolator can read.
/// @tparam FT Floating-point type of the positions.
/// @tparam IP Interpolator type.
template <class FT, class IP>
struct SampleRange {
  FT low;      ///< @brief Smallest position.
  FT edge;     ///< @brief Last position of the image a sample can stand for.
  FT high;     ///< @brief Largest position to read, at `edge` or just before it.
  bool valid;  ///< @brief False if the image is too small for the interpolator.

  /// @brief Find the positions.
  /// @param size Size of the image along the axis.
  explicit SampleRange(int size) : low(static_cast<FT>(IP::BorderStart)), edge(0), high(0), valid(false) {
    // the interpolator reads BorderStart pixels before and BorderEnd pixels after a position
    const int last = size - std::max(static_cast<int>(IP::BorderEnd), 1);
    edge = static_cast<FT>(last);
    // on the last position itself the pixel after it has no weight, but would still be read
    high = IP::BorderEnd > 0 ? std::nextafter(edge, low) : edge;
    valid = last >= IP::BorderStart + (IP::BorderEnd > 0 ? 1 : 0);
  }

  /// @brief Move a position to the nearest one the interpolator can read.
  /// @param pos Position, may be NaN.
  /// @return The position inside the range.
  FT clamp(FT pos) const { return std::min(std::max(low, pos), high); }
};

/// @brief Distance between the samples that divide a length evenly, with one at each end.
/// @tparam FT Floating-point type.
/// @param length Length to divide.
/// @param samples Number of samples, rounded down.
/// @return The distance; for less than two samples one above the length, which leaves the one in the middle.
template <class FT>
inline FT sampleDistance(FT length, FT samples) {
  const FT n = std::floor(samples);
  return n >= 2 ? length / (n - 1) : 2 * length;
}

}  // namespace detail

/// @brief Compute mean value along a line segment with sub-pixel interpolation.
///
/// This struct provides methods to sample pixel values along a line segment and
/// compute statistical measures (mean, variance). The sampling uses a configurable
/// interpolator for sub-pixel accuracy and walks along the line at specified
/// distance intervals. Only the part of the line inside the image has samples; they
/// lie in the middle of it, with the same distance left over at both ends.
/// @tparam FT Floating-point type for calculations (e.g., float, double).
/// @tparam MT Matrix element type for the input image.
/// @tparam IP Interpolator type (defaults to LinearInterpolator).
template <class FT, class MT, class IP = LinearInterpolator<FT, MT>>
struct Mean {
  /// @brief Floating-point type for calculations.
  typedef FT float_type;
  /// @brief Matrix element type.
  typedef MT mat_type;
  /// @brief Interpolation policy type.
  typedef IP interpolation_type;

  /// @brief Compute mean value along a line segment.
  ///
  /// Samples the image at regular intervals along the line segment and returns
  /// the arithmetic mean of all sampled values.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] dist Distance between sample points (default: 1 pixel). A distance that is not
  /// above 0 gives one sample, in the middle.
  /// @return Mean value of all samples along the line, 0 if no part of it lies where the
  /// interpolator can read the image.
  template <template <class> class PT>
  static inline FT process(const cv::Mat& mag, const LineSegment<FT, PT>& l, FT dist = 1) {
    FT ret = 0;
    const int n = forEachSample(mag, l, dist, [&ret](FT val) { ret += val; });
    return n != 0 ? ret / static_cast<FT>(n) : ret;
  }

  /// @brief Compute mean value and variance along a line segment.
  ///
  /// Samples the image at regular intervals along the line segment and computes
  /// both the arithmetic mean and variance of all sampled values.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[out] variance Computed variance of the sampled values, 0 without a sample.
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] dist Distance between sample points (default: 1 pixel).
  /// @return Mean value of all samples along the line, 0 without a sample.
  template <template <class> class PT>
  static inline FT process(FT& variance, const cv::Mat& mag, const LineSegment<FT, PT>& l, FT dist = 1) {
    FT ret = 0, ret2 = 0;
    variance = 0;
    const int n = forEachSample(mag, l, dist, [&ret, &ret2](FT val) {
      ret += val;
      ret2 += val * val;
    });
    if (n == 0) return ret;

    ret /= static_cast<FT>(n);
    // rounding can put the variance of equal values just below 0
    variance = std::max(ret2 / static_cast<FT>(n) - ret * ret, FT(0));
    return ret;
  }

  /// @brief Collect all sample values along a line segment.
  ///
  /// Samples the image at regular intervals along the line segment and stores
  /// all values in the provided container.
  /// @tparam V Container type for output values (e.g., std::vector<FT>).
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[out] ret Output container to store sampled values.
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] dist Distance between sample points (default: 1 pixel).
  template <class V, template <class> class PT>
  static inline void process(V& ret, const cv::Mat& mag, const LineSegment<FT, PT>& l, FT dist = 1) {
    ret.clear();
    forEachSample(mag, l, dist, [&ret](FT val) { ret.push_back(static_cast<typename V::value_type>(val)); });
  }

 private:
  /// @brief Hand every sample of a line inside the image to a function.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @tparam F Type of the function.
  /// @param mag Input image.
  /// @param l Line segment to sample along.
  /// @param dist Distance between sample points in pixels.
  /// @param f Function that takes the interpolated value.
  /// @return Number of samples.
  template <template <class> class PT, class F>
  static inline int forEachSample(const cv::Mat& mag, const LineSegment<FT, PT>& l, FT dist, F f) {
    CV_Assert(cv::DataType<MT>::type == mag.type());

    // a segment without a direction, such as trim2Box returns for one beside the box, has no samples
    if (l.empty()) return 0;

    const detail::SampleRange<FT, IP> cols(mag.cols), rows(mag.rows);
    if (!cols.valid || !rows.valid) return 0;

    // the points of the segment are start + t * (dx, dy) for t from 0 to its length
    const PT<FT> start = l.start() > l.end() ? l.endPoint() : l.startPoint();
    const FT x = getX(start), y = getY(start), dx = l.normalY(), dy = -l.normalX();
    FT from = 0, to = l.length();
    if (!std::isfinite(to)) return 0;
    // a line along the border can be rounded out of the image
    const FT eps = std::numeric_limits<FT>::epsilon() * 8;
    const FT tol = eps * static_cast<FT>(std::max(mag.cols, mag.rows));
    if (!detail::clipRange(x, dx, cols.low - tol, cols.edge + tol, from, to) ||
        !detail::clipRange(y, dy, rows.low - tol, rows.edge + tol, from, to))
      return 0;

    const FT length = to - from;
    // the last sample may lie at the very end, where rounding must not drop it
    const int n = dist > 0 ? static_cast<int>(length / dist * (1 + eps)) + 1 : 1;
    const FT rest = n > 1 ? length - static_cast<FT>(n - 1) * dist : length;
    const FT first = from + std::max(rest, FT(0)) / 2;
    for (int i = 0; i != n; ++i) {
      const FT t = i == 0 ? first : first + static_cast<FT>(i) * dist;
      f(static_cast<FT>(IP::getNB(mag, cols.clamp(x + dx * t), rows.clamp(y + dy * t))));
    }
    return n;
  }
};

/// @brief Compute mean value along a line segment using sample count.
///
/// This struct wraps Mean to provide sampling based on a specified number of
/// samples rather than a fixed distance. The samples divide the whole line evenly,
/// with one at each end; less than two give the one in the middle. A part of the line
/// outside the image has no samples, so such a line has fewer of them.
/// @tparam FT Floating-point type for calculations (e.g., float, double).
/// @tparam MT Matrix element type for the input image.
/// @tparam IP Interpolator type (defaults to LinearInterpolator).
template <class FT, class MT, class IP = LinearInterpolator<FT, MT>>
struct MeanSampled {
  /// @brief Floating-point type for calculations.
  typedef FT float_type;
  /// @brief Matrix element type.
  typedef MT mat_type;
  /// @brief Interpolation policy type.
  typedef IP interpolation_type;

  /// @brief Compute mean value along a line segment.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] samples Number of samples to take along the line (default: 20).
  /// @return Mean value of all samples along the line.
  template <template <class> class PT>
  static inline FT process(const cv::Mat& mag, const LineSegment<FT, PT>& l, FT samples = 20) {
    return Mean<FT, MT, IP>::process(mag, l, detail::sampleDistance(l.length(), samples));
  }

  /// @brief Compute mean value and variance along a line segment.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[out] variance Computed variance of the sampled values.
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] samples Number of samples to take along the line (default: 20).
  /// @return Mean value of all samples along the line.
  template <template <class> class PT>
  static inline FT process(FT& variance, const cv::Mat& mag, const LineSegment<FT, PT>& l, FT samples = 20) {
    return Mean<FT, MT, IP>::process(variance, mag, l, detail::sampleDistance(l.length(), samples));
  }

  /// @brief Collect all sample values along a line segment.
  /// @tparam V Container type for output values.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[out] ret Output container to store sampled values.
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] samples Number of samples to take along the line (default: 20).
  template <class V, template <class> class PT>
  static inline void process(V& ret, const cv::Mat& mag, const LineSegment<FT, PT>& l, FT samples = 20) {
    Mean<FT, MT, IP>::process(ret, mag, l, detail::sampleDistance(l.length(), samples));
  }
};

/// @brief Fast mean computation along a line segment using axis-aligned traversal.
///
/// This struct provides an optimized implementation of line sampling by walking
/// along the dominant axis (X or Y) rather than walking along the actual line
/// direction. This is faster because it avoids computing line distances for
/// each sample point.
/// @note This implementation may produce slightly different results than Mean
///
/// for diagonal lines due to the axis-aligned sampling strategy.
/// @tparam FT Floating-point type for calculations (e.g., float, double).
/// @tparam MT Matrix element type for the input image.
/// @tparam IP Interpolator type (defaults to LinearInterpolator).
template <class FT, class MT, class IP = LinearInterpolator<FT, MT>>
struct FastMean {
  /// @brief Floating-point type for calculations.
  typedef FT float_type;
  /// @brief Matrix element type.
  typedef MT mat_type;
  /// @brief Interpolation policy type.
  typedef IP interpolation_type;

  /// @brief Compute mean value along a line segment using fast axis-aligned traversal.
  ///
  /// Walks along the dominant axis direction and interpolates the perpendicular
  /// coordinate for each sample. This is faster than walking along the actual
  /// line direction.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] dist Distance between sample points in pixels (default: 1).
  /// @return Mean value of all samples along the line, 0 if no sample lies where the interpolator
  /// can read the image.
  template <template <class> class PT>
  static inline FT process(const cv::Mat& mag, const LineSegment<FT, PT>& l, FT dist = 1) {
    FT ret = 0;
    const int n = forEachSample(mag, l, dist, [&ret](FT val) { ret += val; });
    return n != 0 ? ret / static_cast<FT>(n) : ret;
  }

  /// @brief Compute mean and variance along a line using fast axis-aligned traversal.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[out] variance Computed variance of the sampled values, 0 without a sample.
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] dist Distance between sample points in pixels (default: 1).
  /// @return Mean value of all samples along the line, 0 without a sample.
  template <template <class> class PT>
  static inline FT process(FT& variance, const cv::Mat& mag, const LineSegment<FT, PT>& l, FT dist = 1) {
    FT ret = 0, ret2 = 0;
    variance = 0;
    const int n = forEachSample(mag, l, dist, [&ret, &ret2](FT val) {
      ret += val;
      ret2 += val * val;
    });
    if (n == 0) return ret;

    ret /= static_cast<FT>(n);
    // rounding can put the variance of equal values just below 0
    variance = std::max(ret2 / static_cast<FT>(n) - ret * ret, FT(0));
    return ret;
  }

  /// @brief Collect all sample values along a line using fast axis-aligned traversal.
  /// @tparam V Container type for output values (e.g., std::vector<FT>).
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[out] ret Output container to store sampled values.
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] dist Distance between sample points in pixels (default: 1).
  template <class V, template <class> class PT>
  static inline void process(V& ret, const cv::Mat& mag, const LineSegment<FT, PT>& l, FT dist = 1) {
    ret.clear();
    forEachSample(mag, l, dist, [&ret](FT val) { ret.push_back(static_cast<typename V::value_type>(val)); });
  }

 private:
  /// @brief Whole positions of a line along its main axis, with the position across it.
  struct Range {
    int beg;                             ///< @brief First position along the main axis.
    int end;                             ///< @brief Position after the last one.
    FT cross;                            ///< @brief Position across the main axis at the first position.
    FT slope;                            ///< @brief Change across the main axis for each step.
    detail::SampleRange<FT, IP> across;  ///< @brief Positions across the main axis the interpolator can read.

    /// @brief Position of a sample across the main axis.
    /// @param n Index of the sample.
    /// @return The position, which rounding cannot move out of the image.
    FT crossAt(int n) const { return across.clamp(cross + slope * static_cast<FT>(n)); }
  };

  /// @brief Find the samples of a line inside the image.
  /// @param from One end of the line along its main axis.
  /// @param to The other end.
  /// @param size Size of the image along the main axis.
  /// @param cross_size Size of the image across it.
  /// @param slope Change across the main axis for each pixel along it.
  /// @param offset Position across the main axis where the line meets 0.
  /// @param step Distance between two samples along the main axis.
  /// @return The samples, all of which the interpolator can read.
  static inline Range clip(FT from, FT to, int size, int cross_size, FT slope, FT offset, int step) {
    if (from > to) std::swap(from, to);
    const detail::SampleRange<FT, IP> across(cross_size);
    Range r{0, 0, 0, 0, across};
    // the image is too small, or an end of the line is not a number
    if (!across.valid || !std::isfinite(from) || !std::isfinite(to)) return r;

    const FT last = static_cast<FT>(size);
    r.beg = static_cast<int>(std::min(std::max(from + FT(0.5), FT(0)), last));
    r.end = static_cast<int>(std::min(std::max(to + FT(0.5), FT(0)), last));
    r.beg += ((r.end - r.beg) % step) / 2;
    r.slope = slope * static_cast<FT>(step);
    r.cross = offset + slope * static_cast<FT>(r.beg);

    const auto inside = [&across](FT pos) { return pos >= across.low && pos <= across.edge; };
    int n = (r.end - r.beg + step - 1) / step;
    while (n > 0 && !inside(r.cross + r.slope * static_cast<FT>(n - 1))) --n;
    int skip = 0;
    while (skip < n && !inside(r.cross + r.slope * static_cast<FT>(skip))) ++skip;
    r.beg += skip * step;
    r.end = r.beg + (n - skip) * step;
    r.cross += r.slope * static_cast<FT>(skip);
    return r;
  }

  /// @brief Hand every sample of a line inside the image to a function.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @tparam F Type of the function.
  /// @param mag Input image.
  /// @param l Line segment to sample along.
  /// @param dist Distance between sample points in pixels.
  /// @param f Function that takes the interpolated value.
  /// @return Number of samples.
  template <template <class> class PT, class F>
  static inline int forEachSample(const cv::Mat& mag, const LineSegment<FT, PT>& l, FT dist, F f) {
    CV_Assert(cv::DataType<MT>::type == mag.type());

    const int step = std::max(static_cast<int>(dist), 1);
    const int stride = static_cast<int>(mag.step[0] / sizeof(MT));
    const FT nx = l.normalX(), ny = l.normalY();
    const PT<FT> start = l.startPoint(), end = l.endPoint();
    // a segment without a direction has no samples
    if (nx == 0 && ny == 0) return 0;

    int n = 0;
    if (std::abs(nx) > std::abs(ny)) {
      // x = (d - ny * y) / nx
      const Range r = clip(getY(start), getY(end), mag.rows, mag.cols, -ny / nx, l.x(FT(0)), step);
      for (int y = r.beg; y < r.end; y += step, ++n) f(static_cast<FT>(IP::getXNB(mag.ptr<MT>(y), r.crossAt(n))));
    } else {
      const Range r = clip(getX(start), getX(end), mag.cols, mag.rows, -nx / ny, l.y(FT(0)), step);
      for (int x = r.beg; x < r.end; x += step, ++n)
        f(static_cast<FT>(IP::getYNB(mag.ptr<MT>(0, x), stride, r.crossAt(n))));
    }
    return n;
  }
};

/// @brief Fast mean computation along a line segment using sample count.
///
/// This struct wraps FastMean to provide sampling based on a specified number
/// of samples rather than a fixed distance. FastMean samples at whole pixels, so
/// the number is met only roughly, and a line has at most one sample for each pixel.
/// @tparam FT Floating-point type for calculations (e.g., float, double).
/// @tparam MT Matrix element type for the input image.
/// @tparam IP Interpolator type (defaults to LinearInterpolator).
template <class FT, class MT, class IP = LinearInterpolator<FT, MT>>
struct FastMeanSampled {
  /// @brief Floating-point type for calculations.
  typedef FT float_type;
  /// @brief Matrix element type.
  typedef MT mat_type;
  /// @brief Interpolation policy type.
  typedef IP interpolation_type;

  /// @brief Compute mean value along a line segment.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] samples Number of samples to take along the line (default: 20).
  /// @return Mean value of all samples along the line.
  template <template <class> class PT>
  static inline FT process(const cv::Mat& mag, const LineSegment<FT, PT>& l, FT samples = 20) {
    return FastMean<FT, MT, IP>::process(mag, l, distance(l, samples));
  }

  /// @brief Compute mean value and variance along a line segment.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[out] variance Computed variance of the sampled values.
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] samples Number of samples to take along the line (default: 20).
  /// @return Mean value of all samples along the line.
  template <template <class> class PT>
  static inline FT process(FT& variance, const cv::Mat& mag, const LineSegment<FT, PT>& l, FT samples = 20) {
    return FastMean<FT, MT, IP>::process(variance, mag, l, distance(l, samples));
  }

  /// @brief Collect all sample values along a line segment.
  /// @tparam V Container type for output values.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param[out] ret Output container to store sampled values.
  /// @param[in] mag Input image (magnitude or intensity).
  /// @param[in] l Line segment to sample along.
  /// @param[in] samples Number of samples to take along the line (default: 20).
  template <class V, template <class> class PT>
  static inline void process(V& ret, const cv::Mat& mag, const LineSegment<FT, PT>& l, FT samples = 20) {
    FastMean<FT, MT, IP>::process(ret, mag, l, distance(l, samples));
  }

 private:
  /// @brief Distance of the samples along the main axis of a line.
  /// @tparam PT Point template type (e.g., Vec2).
  /// @param l Line segment to sample along.
  /// @param samples Number of samples to take along the line.
  /// @return Distance in pixels.
  template <template <class> class PT>
  static inline FT distance(const LineSegment<FT, PT>& l, FT samples) {
    return detail::sampleDistance(l.length() * std::max(std::abs(l.normalX()), std::abs(l.normalY())), samples);
  }
};

/// @brief Helper struct for obtaining function pointers to mean computation functions.
///
/// This helper provides type aliases for function pointers to the templated mean
/// functions, enabling their use in optimization routines that require function
/// pointers as parameters.
/// @tparam FT Floating-point type for calculations.
/// @tparam PT Point template type (e.g., Vec2).
template <class FT, template <class> class PT>
struct MeanHelper {
  /// @brief Function pointer type for mean computation.
  typedef FT (*func_type)(const cv::Mat&, const LineSegment<FT, PT>&, FT param);

  /// @brief Function pointer type for mean computation with variance output.
  typedef FT (*func_type_variance)(FT&, const cv::Mat&, const LineSegment<FT, PT>&, FT param);
};

}  // namespace lsfm
