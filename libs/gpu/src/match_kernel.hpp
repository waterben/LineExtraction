//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file match_kernel.hpp
/// @brief The CUDA side of the switched line matchers, behind an interface that names no CUDA type.

#pragma once

#include <gpu/detail/line_matches.hpp>
#include <gpu/detail/line_pairs.hpp>

#include <cstddef>
#include <functional>
#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief Writes the descriptors of a set of lines, `kLrDescriptorValues` values per line, to device memory.
///
/// It is called with the matcher's device as the current one, and may leave the writing to work queued on it.
using DescriptorWriter = std::function<void(std::pmr::memory_resource& memory, float* target)>;

/// @brief Find the nearest candidate of every line of two sets on a device.
///
/// The candidates of a line are the lines `is_pair` keeps it with, and the nearest is the one with the smallest
/// `candidate_key`. The pairs, the descriptors and the distances stay on the device.
///
/// @tparam Line `StereoLine` or `MotionLine`.
/// @tparam Limits `StereoLimits` or `MotionLimits`.
/// @param first The lines of the first set, at least one.
/// @param second The lines of the second set, at least one.
/// @param limits The limits of a pair.
/// @param write_first Writes the descriptors of the first set; not called where no pair is kept.
/// @param write_second The same for the second set.
/// @param memory Device memory of `device`.
/// @param device The CUDA device index; the current device is left as it was.
/// @return The nearest candidates.
/// @throws std::out_of_range When `device` names no CUDA device.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
template <class Line, class Limits>
NearestCandidates nearest_on_device(const std::vector<Line>& first,
                                    const std::vector<Line>& second,
                                    const Limits& limits,
                                    const DescriptorWriter& write_first,
                                    const DescriptorWriter& write_second,
                                    std::pmr::memory_resource& memory,
                                    int device);

/// @brief Copy descriptors from the host to the current device.
/// @param source The values.
/// @param count How many.
/// @param target The device memory.
/// @throws std::runtime_error When the copy fails.
void upload_descriptors(const float* source, std::size_t count, float* target);

}  // namespace detail
}  // namespace lsfm
