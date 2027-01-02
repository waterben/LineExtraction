//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file nms_kernel.hpp
/// @brief The CUDA side of the non-maximum suppression, behind an interface that names no CUDA type.

#pragma once

#include "device_image.hpp"
#include "stream_handle.hpp"

namespace lsfm {
namespace detail {

/// @brief What the non-maximum suppression is asked for.
struct Suppression {
  int low = 0;         ///< @brief A pixel is kept where its magnitude is above this
  int high = 0;        ///< @brief A kept pixel is a seed where its magnitude is above this
  int border = 1;      ///< @brief The width of the frame that is never kept, at least 1
  int directions = 8;  ///< @brief How many directions the direction map tells apart: 8 or 4
};

/// @brief Suppress what is not a maximum across the edge and mark the seeds, on the current device and its default
/// stream.
///
/// The result is that of `FastNMS8<short, int, FT>` and `FastNMS4<short, int, FT>` on the squared magnitude. All
/// images have the same size, larger than twice the border.
/// @param gx The x derivative.
/// @param gy The y derivative.
/// @param rows The rows of every image.
/// @param cols The columns of every image.
/// @param suppression The thresholds, the border and the directions.
/// @param magnitude The squared magnitude of the two, at most `INT_MAX`.
/// @param direction_map Receives the direction of a kept pixel and -1 elsewhere.
/// @param seeds Receives 255 for a seed and 0 elsewhere.
/// @throws std::runtime_error When a CUDA call fails.
void suppress_on_device(DeviceImage<const short> gx,
                        DeviceImage<const short> gy,
                        int rows,
                        int cols,
                        const Suppression& suppression,
                        DeviceImage<const int> magnitude,
                        DeviceImage<signed char> direction_map,
                        DeviceImage<unsigned char> seeds,
                        StreamHandle stream = nullptr);

}  // namespace detail
}  // namespace lsfm
