//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file pair_kernel.hpp
/// @brief The CUDA side of the switched line filters, behind an interface that names no CUDA type.

#pragma once

#include <gpu/detail/line_pairs.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {

constexpr int kPairWordBits = 64;  ///< @brief The pairs a word holds a bit for each of

/// @brief The words of a line of the first set: a bit for each line of the second.
/// @param second_count The lines of the second set.
/// @return The number of words.
constexpr std::size_t words_per_line(std::size_t second_count) {
  return (second_count + kPairWordBits - 1) / kPairWordBits;
}

/// @brief Takes the words of the next lines of the first set, `words_per_line` for each. Bit b of a line's word w is
/// set where the line is kept with line 64 w + b of the second set. The words are gone when it returns.
using KeptWords = std::function<void(const std::uint64_t* words, std::size_t lines)>;

/// @brief Test every pair of two sets of lines on a device with `is_pair`.
///
/// @tparam Line `StereoLine` or `MotionLine`.
/// @tparam Limits `StereoLimits` or `MotionLimits`.
/// @param first The lines of the first set, at least one.
/// @param second The lines of the second set, at least one.
/// @param limits The limits.
/// @param memory Device memory of `device`, for the lines and the words.
/// @param device The CUDA device index; the current device is left as it was.
/// @param read Called with the words of all lines of the first set, in their order, in one or more parts.
/// @throws std::out_of_range When `device` names no CUDA device.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
template <class Line, class Limits>
void pairs_on_device(const std::vector<Line>& first,
                     const std::vector<Line>& second,
                     const Limits& limits,
                     std::pmr::memory_resource& memory,
                     int device,
                     const KeptWords& read);

}  // namespace detail
}  // namespace lsfm
