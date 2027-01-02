//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file stroke_image.hpp
/// @brief The drawn image the line chain detector is timed on, in the calibration and in its benchmark.

#pragma once

#include <opencv2/core.hpp>

namespace lsfm {
namespace detail {

/// @brief The pixels of a stroke image per line stroke drawn into it.
constexpr int kPixelsPerStroke = 4000;

/// @brief Strokes of random gray on gray ground under weak noise, as many per pixel at every size, for a detector whose
/// time depends on the edges. Strong noise would give nearly every pixel an edge and hardly a line, and without any,
/// unlike in the image of a camera, the CPU path takes less than a third of the time.
/// @param size The size of the image in pixels.
/// @return The image, of type `CV_8UC1` and the same in every call.
[[nodiscard]] cv::Mat stroke_image(const cv::Size& size);

}  // namespace detail
}  // namespace lsfm
