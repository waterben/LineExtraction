//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file cpu_pairs.hpp
/// @brief The pairs of the line filters of `lib_lfd`, which the CPU paths of the switched filters and matchers use.

#pragma once

#include <geometry/line.hpp>
#include <gpu/line_filter.hpp>

#include <string>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief What a line filter of `lib_lfd` keeps.
struct CpuPairs {
  LinePairs pairs{};                 ///< @brief The pairs, first line by first line, each line's in no given order
  std::vector<int> first_counts{};   ///< @brief Per line of the first set, the number of its pairs
  std::vector<int> second_counts{};  ///< @brief The same for the second set
};

/// @brief The pairs of `StereoLineFilter::create` with match counts, the overload the stereo matcher calls.
/// @param left The lines of the left image.
/// @param right The lines of the right image.
/// @param spec The settings.
/// @return The pairs.
[[nodiscard]] CpuPairs stereo_pairs_on_cpu(const std::vector<LineSegment2f>& left,
                                           const std::vector<LineSegment2f>& right,
                                           const StereoFilterSpec& spec);

/// @brief The pairs of `MotionLineFilter::create`.
/// @param current The lines of the new frame.
/// @param previous The lines of the previous frame.
/// @param movement The movement of the image from the previous frame to the new one, in pixels.
/// @param spec The settings.
/// @return The pairs.
[[nodiscard]] CpuPairs motion_pairs_on_cpu(const std::vector<LineSegment2f>& current,
                                           const std::vector<LineSegment2f>& previous,
                                           const Vec2f& movement,
                                           const MotionFilterSpec& spec);

/// @brief Refuse settings the stereo filter cannot take.
/// @param who The class that got them, which starts the message.
/// @param spec The settings.
/// @throws std::invalid_argument When a value is outside its range or not finite.
void check_spec(const std::string& who, const StereoFilterSpec& spec);

/// @brief Refuse settings the motion filter cannot take.
/// @param who The class that got them, which starts the message.
/// @param spec The settings.
/// @throws std::invalid_argument When a value is outside its range or not finite.
void check_spec(const std::string& who, const MotionFilterSpec& spec);

}  // namespace detail
}  // namespace lsfm
