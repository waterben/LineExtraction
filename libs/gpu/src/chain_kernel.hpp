//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file chain_kernel.hpp
/// @brief The CUDA side of the linking of edge pixels, behind an interface that names no CUDA type.

#pragma once

#include "device_image.hpp"
#include "stream_handle.hpp"
#include <gpu/detail/chain_types.hpp>

#include <memory_resource>

namespace lsfm {
namespace detail {

/// @brief How much the linking wrote.
struct ChainCounts {
  int points = 0;  ///< @brief The points of all kept chains
  int chains = 0;  ///< @brief The kept chains
};

/// @brief Link edge pixels into ordered chains as `link_chains` does, on the current device and its default stream.
/// @param direction_map The direction of an edge pixel as `FastNMS8` numbers it, and -1 elsewhere.
/// @param magnitude The squared magnitudes.
/// @param rows The rows of both images.
/// @param cols The columns of both images; at most 32767, like the rows.
/// @param min_pixels The fewest pixels of a kept chain, above 1.
/// @param max_gap The most missing pixels over which two chains are joined, 0 to 32767.
/// @param high A kept chain has a pixel above this.
/// @param memory Device memory for scratch.
/// @param points Receives the points; room for `rows * cols`.
/// @param chains Receives the chains; room for `rows * cols / 2`.
/// @return How many of each were written.
/// @throws std::runtime_error When a CUDA call fails.
/// @throws std::bad_alloc When `memory` cannot serve a request.
[[nodiscard]] ChainCounts link_on_device(DeviceImage<const signed char> direction_map,
                                         DeviceImage<const int> magnitude,
                                         int rows,
                                         int cols,
                                         int min_pixels,
                                         int max_gap,
                                         int high,
                                         std::pmr::memory_resource& memory,
                                         ChainPoint* points,
                                         PointRange* chains,
                                         StreamHandle stream = nullptr);

}  // namespace detail
}  // namespace lsfm
