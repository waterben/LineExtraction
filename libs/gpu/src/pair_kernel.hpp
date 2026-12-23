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

#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief The pairs a device kept.
struct KeptPairs {
  std::vector<int> counts{};    ///< @brief Per line of the first set, how many lines of the second it is kept with
  std::vector<int> partners{};  ///< @brief The indices of those lines, first line by first line, ascending in each
};

/// @brief Test every pair of two sets of lines on a device with `is_pair`.
///
/// @tparam Line `StereoLine` or `MotionLine`.
/// @tparam Limits `StereoLimits` or `MotionLimits`.
/// @param first The lines of the first set, at least one.
/// @param second The lines of the second set, at least one.
/// @param limits The limits.
/// @param memory Device memory of `device`, for the lines, the counts and the pairs.
/// @param device The CUDA device index; the current device is left as it was.
/// @return The kept pairs.
/// @throws std::out_of_range When `device` names no CUDA device.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
template <class Line, class Limits>
KeptPairs pairs_on_device(const std::vector<Line>& first,
                          const std::vector<Line>& second,
                          const Limits& limits,
                          std::pmr::memory_resource& memory,
                          int device);

}  // namespace detail
}  // namespace lsfm
