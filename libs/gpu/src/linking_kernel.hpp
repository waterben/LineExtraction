//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file linking_kernel.hpp
/// @brief The CUDA side of the hysteresis, behind an interface that names no CUDA type.

#pragma once

#include "device_image.hpp"

#include <cstdint>

namespace lsfm {
namespace detail {

/// @brief Which of `lib_edge`'s two hysteresis maps to make.
enum class LinkedMap : std::uint8_t {
  kDirections,  ///< @brief `hysteresis`: `CV_8S`, the direction of a linked pixel and -1 elsewhere
  kBinary       ///< @brief `hysteresis_binary`: `CV_8U`, 1 for a linked pixel and 0 elsewhere
};

/// @brief Keep the edge pixels that are connected to a seed, on the current device and its default stream.
///
/// A pixel is connected through its eight neighbors. The result is that of `hysteresis` or of `hysteresis_binary`,
/// which keep the same pixels: every seed, whatever its direction, and the edge pixels connected to one.
/// @param direction_map The direction of an edge pixel, and -1 or -2 elsewhere; its outer frame is -1.
/// @param seeds Nonzero for a seed.
/// @param rows The rows of every image.
/// @param cols The columns of every image; `rows * cols` fits an `int`.
/// @param map Which map to make.
/// @param labels Scratch memory for `rows * cols` values.
/// @param linked Receives the map, whose pixels are one byte in both cases.
/// @throws std::runtime_error When a CUDA call fails.
void link_edges(DeviceImage<const signed char> direction_map,
                DeviceImage<const unsigned char> seeds,
                int rows,
                int cols,
                LinkedMap map,
                int* labels,
                DeviceImage<signed char> linked);

}  // namespace detail
}  // namespace lsfm
