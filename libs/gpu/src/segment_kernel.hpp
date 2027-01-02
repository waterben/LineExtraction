//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file segment_kernel.hpp
/// @brief The CUDA side of splitting chains and fitting lines, behind an interface that names no CUDA type.

#pragma once

#include "stream_handle.hpp"
#include <gpu/detail/chain_types.hpp>

#include <memory_resource>

namespace lsfm {
namespace detail {

/// @brief Cut chains where they turn sharply as `cut_chains` does, on the current device and its default stream.
/// @param points The points of all chains, in device memory.
/// @param point_count Their number.
/// @param chains The chains, in device memory: by ascending begin, together covering every point once.
/// @param chain_count Their number.
/// @param memory Device memory for scratch.
/// @param pieces Receives the pieces, in the order and with the cover of the chains; room for `point_count`.
/// @return The number of pieces.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
[[nodiscard]] int cut_on_device(const ChainPoint* points,
                                int point_count,
                                const PointRange* chains,
                                int chain_count,
                                std::pmr::memory_resource& memory,
                                PointRange* pieces,
                                StreamHandle stream = nullptr);

/// @brief Split chains into straight ranges as `split_chains` does, on the current device and its default stream.
/// @param points The points of all chains, in device memory.
/// @param point_count Their number.
/// @param chains The chains or their pieces, in device memory: by ascending begin, together covering every point once.
/// @param chain_count Their number.
/// @param min_pixels The fewest pixels of a range, above 1.
/// @param error_distance The distance above which a range is split, 0 or more.
/// @param memory Device memory for scratch.
/// @param ranges Receives the ranges by ascending begin; room for `point_count`.
/// @return The number of ranges.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
[[nodiscard]] int split_on_device(const ChainPoint* points,
                                  int point_count,
                                  const PointRange* chains,
                                  int chain_count,
                                  int min_pixels,
                                  float error_distance,
                                  std::pmr::memory_resource& memory,
                                  PointRange* ranges,
                                  StreamHandle stream = nullptr);

/// @brief Fit a line to each range as `fit_ranges` does, on the current device and its default stream.
/// @param points The points, in device memory.
/// @param point_count Their number.
/// @param ranges The ranges, in device memory, none of them empty.
/// @param range_count Their number.
/// @param memory Device memory for scratch.
/// @param fitted Receives one fitted line per range.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
void fit_on_device(const ChainPoint* points,
                   int point_count,
                   const PointRange* ranges,
                   int range_count,
                   std::pmr::memory_resource& memory,
                   FittedRange* fitted,
                   StreamHandle stream = nullptr);

}  // namespace detail
}  // namespace lsfm
