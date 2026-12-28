//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_nfa.hpp
/// @brief Significance of line segments as -log10 of their number of false alarms (NFA).

#pragma once

#include <edge/nfa.hpp>
#include <geometry/line.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace lsfm {

namespace detail {

/// @brief Copy a single-channel image of a supported type into a double image.
///
/// @param image The image to check and copy.
/// @param name What the image is called in an error.
/// @return The values as CV_64F.
/// @throws std::invalid_argument If the image is empty, of another type or holds a value that is not finite.
inline cv::Mat nfa_image(const cv::Mat& image, const char* name) {
  if (image.empty()) throw std::invalid_argument(std::string(name) + " is empty");
  const int depth = image.depth();
  if (image.dims != 2 || image.channels() != 1 ||
      (depth != CV_8U && depth != CV_16S && depth != CV_32S && depth != CV_32F && depth != CV_64F)) {
    throw std::invalid_argument(std::string(name) + " must have one channel of 8U, 16S, 32S, 32F or 64F values");
  }
  cv::Mat values;
  image.convertTo(values, CV_64F);
  if (!cv::checkRange(values)) throw std::invalid_argument(std::string(name) + " holds a value that is not finite");
  return values;
}

/// @brief The pixels of a segment: between its end points, rounded and clamped to the image.
///
/// @tparam FT Floating-point type of the line.
/// @tparam PT Point template of the line.
/// @param line The segment.
/// @param image The image the pixels are in.
/// @return An iterator over the pixels.
/// @throws std::invalid_argument If an end point is not finite.
template <class FT, template <class> class PT>
cv::LineIterator nfa_pixels(const LineSegment<FT, PT>& line, const cv::Mat& image) {
  const auto pixel = [&image](const PT<FT>& point) {
    const double x = static_cast<double>(getX(point));
    const double y = static_cast<double>(getY(point));
    if (!std::isfinite(x) || !std::isfinite(y)) throw std::invalid_argument("a line has an end that is not finite");
    // Clamp before the cast: a far-off coordinate does not fit into an int.
    return cv::Point(static_cast<int>(std::clamp(std::round(x), 0.0, image.cols - 1.0)),
                     static_cast<int>(std::clamp(std::round(y), 0.0, image.rows - 1.0)));
  };
  return cv::LineIterator(image, pixel(line.startPoint()), pixel(line.endPoint()));
}

}  // namespace detail

/// @brief Significance of each line segment by its contrast (Desolneux, Moisan and Morel).
///
/// The pixels of a line lie between its end points, rounded and clamped to the image. With u the smallest magnitude
/// along the l pixels of a line, H(u) the share of pixels of at least u among the non-zero pixels of the image (1 for
/// u <= 0) and Nl the sum of n * (n - 1) / 2 over the pixel counts n of all given lines, the value is
/// -log10(Nl * H(u)^l). The logarithm is taken term by term, so long lines and many lines give finite values.
///
/// A value depends on all the lines given, through Nl.
///
/// @tparam FT Floating-point type of the lines.
/// @tparam PT Point template of the lines.
/// @param lines Line segments, in image coordinates.
/// @param magnitude Gradient magnitude, one channel of 8U, 16S, 32S, 32F or 64F values.
/// @return One value per line, higher is more significant; -1 for a line of fewer than two pixels and for an image
///         without a non-zero pixel.
/// @throws std::invalid_argument If the image is empty, has another type or a value that is not finite, or a line has
///         an end that is not finite.
template <class FT, template <class> class PT>
[[nodiscard]] std::vector<double> line_nfa_contrast(const std::vector<LineSegment<FT, PT>>& lines,
                                                    const cv::Mat& magnitude) {
  const cv::Mat mag = detail::nfa_image(magnitude, "magnitude");

  // The smallest magnitude and the number of pixels of every line.
  std::vector<double> minima(lines.size(), 0);
  std::vector<int> lengths(lines.size(), 0);
  double alignments = 0;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    cv::LineIterator it = detail::nfa_pixels(lines[i], mag);
    lengths[i] = it.count;
    alignments += 0.5 * it.count * (it.count - 1.0);
    double smallest = mag.at<double>(it.pos());
    for (int k = 1; k < it.count; ++k) {
      ++it;
      smallest = std::min(smallest, mag.at<double>(it.pos()));
    }
    minima[i] = smallest;
  }

  // Sorted once, so that H(u) is a binary search rather than a scan of the image for every line.
  std::vector<double> sorted;
  sorted.reserve(mag.total());
  std::copy_if(mag.begin<double>(), mag.end<double>(), std::back_inserter(sorted), [](double v) { return v > 0; });
  std::sort(sorted.begin(), sorted.end());

  const double log_nl = std::log10(std::max(alignments, 1.0));
  std::vector<double> values(lines.size(), -1);
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (lengths[i] < 2 || sorted.empty()) continue;
    const auto first = std::lower_bound(sorted.begin(), sorted.end(), minima[i]);
    const double share = static_cast<double>(sorted.end() - first) / static_cast<double>(sorted.size());
    values[i] = -(log_nl + lengths[i] * std::log10(share));
  }
  return values;
}

/// @brief Significance of each line segment by the orientation of the gradient along it (Grompone von Gioi et al.).
///
/// The pixels of a line lie between its end points, rounded and clamped to the image. A pixel is aligned if the angle
/// of its gradient differs by less than tau from the line's gradientAnglef(), so the side of the line's normal counts.
/// A pixel without a gradient (gx and gy are 0) has no orientation and is not aligned. With k aligned pixels among n,
/// the value is -log10(NT * B(n, k, p)), B being the binomial tail and log10(NT) = 2 * (log10(width) +
/// log10(height)).
///
/// @tparam FT Floating-point type of the lines.
/// @tparam PT Point template of the lines.
/// @param lines Line segments, in image coordinates.
/// @param gx Gradient in x, one channel of 8U, 16S, 32S, 32F or 64F values.
/// @param gy Gradient in y, of the size of gx.
/// @param tau Angle tolerance in degrees, above 0.
/// @param p Probability that a pixel is aligned by chance, between 0 and 1; tau / 180 matches the tolerance.
/// @return One value per line, higher is more significant; -1 for a line of fewer than two pixels.
/// @throws std::invalid_argument If an image is empty, has another type or a value that is not finite, the sizes
///         differ, tau or p is out of range, or a line has an end that is not finite.
template <class FT, template <class> class PT>
[[nodiscard]] std::vector<double> line_nfa_orientation(const std::vector<LineSegment<FT, PT>>& lines,
                                                       const cv::Mat& gx,
                                                       const cv::Mat& gy,
                                                       double tau = 22.5,
                                                       double p = 0.125) {
  if (!(std::isfinite(tau) && tau > 0)) throw std::invalid_argument("tau must be a finite angle above 0");
  if (!(p > 0 && p < 1)) throw std::invalid_argument("p must be between 0 and 1");
  const cv::Mat dx = detail::nfa_image(gx, "gx");
  const cv::Mat dy = detail::nfa_image(gy, "gy");
  if (dx.size() != dy.size()) throw std::invalid_argument("gx and gy differ in size");

  const double log_nt = 2.0 * (std::log10(static_cast<double>(dx.cols)) + std::log10(static_cast<double>(dx.rows)));

  std::vector<double> values(lines.size(), -1);
  for (std::size_t i = 0; i < lines.size(); ++i) {
    cv::LineIterator it = detail::nfa_pixels(lines[i], dx);
    const int n = it.count;
    if (n < 2) continue;

    const double line_angle = static_cast<double>(lines[i].gradientAnglef());
    int k = 0;
    for (int s = 0; s < n; ++s, ++it) {
      const cv::Point pos = it.pos();
      const double vx = dx.at<double>(pos);
      const double vy = dy.at<double>(pos);
      if (vx == 0 && vy == 0) continue;
      const double angle = cv::fastAtan2(static_cast<float>(vy), static_cast<float>(vx));
      double diff = std::fmod(std::abs(line_angle - angle), 360.0);
      if (diff > 180.0) diff = 360.0 - diff;
      if (diff < tau) ++k;
    }
    values[i] = NfaBinom<short, double, cv::Point>::log_nfaNT(n, k, p, log_nt);
  }
  return values;
}

}  // namespace lsfm
