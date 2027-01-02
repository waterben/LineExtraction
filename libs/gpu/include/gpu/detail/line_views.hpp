//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_views.hpp
/// @brief The lines and images the line descriptors, filters and matchers are timed on, in the calibration and in the
/// benchmark of the matchers.

#pragma once

#include <geometry/line.hpp>
#include <gpu/line_matcher.hpp>
#include <opencv2/core.hpp>

#include <vector>

namespace lsfm {
namespace detail {

/// @brief Two views of a scene and the lines in each, line for line the same ones.
struct LineViews {
  LineImages images[2]{};                 ///< @brief `CV_16S` gradients and the `CV_8U` image of each view
  std::vector<LineSegment2f> lines[2]{};  ///< @brief The lines of each view
  /// @brief The movement of the image from the second view to the first one, in pixels. It points to the right, so the
  /// first view is the left one of a stereo pair and the new frame of a video.
  Vec2f movement{0.0F, 0.0F};
};

/// @brief Lines of 20 to 180 pixels in every direction, centered in an image.
/// @param count The number of lines.
/// @param size The size of the image in pixels.
/// @param rng The generator to draw them with.
/// @return The lines, whose ends may lie outside the image.
[[nodiscard]] std::vector<LineSegment2f> random_lines(int count, const cv::Size& size, cv::RNG& rng);

/// @brief Two views of smoothed noise, 8 pixels apart, and random lines.
///
/// Every line has a partner in the other view, as most lines of a camera have. The CPU path of a matcher describes only
/// lines with a candidate, so lines that are drawn apart for each view would make it seem faster than it is.
/// @param count The number of lines of each view.
/// @param size The size of a view in pixels.
/// @return The views, the same in every call.
[[nodiscard]] LineViews line_views(int count, const cv::Size& size);

}  // namespace detail
}  // namespace lsfm
