//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_pair_inputs.hpp
/// @brief The host side of the switched line filters: the check of the lines and what a device compares of them.
///
/// Internal to `lib_gpu`, and in an include directory so that its tests reach it without a device.

#pragma once

#include <geometry/line.hpp>
#include <gpu/detail/line_pairs.hpp>
#include <gpu/line_filter.hpp>

#include <vector>

namespace lsfm {
namespace detail {

/// @brief Refuse lines the stereo filter cannot take.
/// @param lines The lines of one image.
/// @param side The name of the image, which the message gives.
/// @throws std::invalid_argument When a line is not finite or reaches beyond 2^24 pixels from the origin.
void check_stereo_lines(const std::vector<LineSegment2f>& lines, const char* side);

/// @brief What the stereo test compares of the lines of one image, which `check_stereo_lines` accepts.
/// @param lines The lines.
/// @param spec The filter's settings.
/// @return A value per line.
[[nodiscard]] std::vector<StereoLine> stereo_lines(const std::vector<LineSegment2f>& lines,
                                                   const StereoFilterSpec& spec);

/// @brief Refuse lines and a movement the motion filter cannot take.
/// @param current The lines of the new frame.
/// @param previous The lines of the previous frame before the movement.
/// @param movement The movement in pixels.
/// @throws std::invalid_argument When the movement or a line is not finite, or a line reaches beyond 2^24 pixels from
/// the origin, one of the previous frame also after the movement.
void check_motion_lines(const std::vector<LineSegment2f>& current,
                        const std::vector<LineSegment2f>& previous,
                        const Vec2f& movement);

/// @brief What the motion test compares of the lines of the new frame, which `check_motion_lines` accepts.
/// @param current The lines.
/// @param spec The filter's settings.
/// @return A value per line, whose bins include the neighbors.
[[nodiscard]] std::vector<MotionLine> current_motion_lines(const std::vector<LineSegment2f>& current,
                                                           const MotionFilterSpec& spec);

/// @brief What the motion test compares of the moved lines of the previous frame, which `check_motion_lines` accepts.
/// @param previous The lines before the movement.
/// @param movement The movement in pixels.
/// @param spec The filter's settings.
/// @return A value per line.
[[nodiscard]] std::vector<MotionLine> previous_motion_lines(const std::vector<LineSegment2f>& previous,
                                                            const Vec2f& movement,
                                                            const MotionFilterSpec& spec);

}  // namespace detail
}  // namespace lsfm
