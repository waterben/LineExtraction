//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_reach.hpp
/// @brief The check of the lines a switched line descriptor or line filter takes.

#pragma once

#include <geometry/line.hpp>

#include <cstddef>
#include <string>

namespace lsfm {
namespace detail {

/// @brief Refuse a line whose sampled positions are not all defined: one that is not finite, or whose region reaches
/// beyond 2^24 pixels from the origin in x or in y. Up to there a `float` holds every whole number.
/// @param descriptor The class that got the line, and which of its lists, which starts the message.
/// @param line The line.
/// @param index Its place among the lines, which the message names.
/// @param margin How far the region reaches beyond half the line's length, in any direction, in pixels.
/// @throws std::invalid_argument When the line is refused.
void check_line_reach(const std::string& descriptor, const LineSegment2f& line, std::size_t index, double margin);

}  // namespace detail
}  // namespace lsfm
